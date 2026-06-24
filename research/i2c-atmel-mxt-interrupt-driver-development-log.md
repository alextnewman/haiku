# Atmel maXTouch Touchpad — Interrupt-Driven Driver Development Log

## Table of Contents

1. [Problem Statement](#1-problem-statement)
2. [Hardware Topology](#2-hardware-topology)
3. [Architecture: Three-Layer Event Model](#3-architecture-three-layer-event-model)
4. [Buffer Synchronization: From Double Buffer to SPSC Ring](#4-buffer-synchronization-from-double-buffer-to-spsc-ring)
5. [The Open-Cookie Bug](#5-the-open-cookie-bug)
6. [Implementation Details](#6-implementation-details)
7. [Synchronization Primitives](#7-synchronization-primitives)
8. [Testing Notes](#8-testing-notes)
9. [Known Limitations](#9-known-limitations)
10. [Event Processing Refinement](#10-event-processing-refinement)
11. [V2 Vision: Virtualized Touch Engine](#11-v2-vision-virtualized-touch-engine)
12. [References](#12-references)

---

## 1. Problem Statement

The baseline polling driver (commit `8109b7a`) worked but burned CPU: the input server's RT thread polled T44 every 1ms in a tight loop, even during idle. The device on WINKY (Samsung Chromebook 2, BayTrail) supports level-triggered IRQ via ACPI `_CRS`. The goal was an interrupt-driven architecture that is **acquiescent under zero activity** and **responsive under load**.

Requirements:
- **P0**: Buffer safely accessible by reader and writer concurrently
- **P1**: Writer fills the buffer continuously between reads (no dropped events)
- **P2**: Writer continues processing ISRs while the reader drains (opportunistic concurrency)
- **Idle coalescing**: Both threads sleep when nothing to do — input server blocks on read, worker blocks on ISR

---

## 2. Hardware Topology

```
+------------------+     IRQ (level-triggered, active-low)     +----------+
|  Atmel maXTouch  | ----------------------------------------> |  IO-APIC |
|  (I2C 0x4B)      |                                          +-----+----+
|                  |              I2C bus                            |
+------------------+ <---------------------------------------------+
        ^                                                   |
        | I2C read/write                                    | IRQ handler
        |                                                    |
+-------+--------+                                  +--------v--------+
|  DesignWare    |                                  |  BayTrail CPU   |
|  I2C controller|                                  |  (Atom Z3735)   |
+----------------+                                  +-----------------+
```

The maXTouch asserts the IRQ line while messages are queued in its internal circular buffer. Reading T44 (message count) returns 0 when the queue is empty, at which point the device deasserts the line. This level-triggered semantics means: **drain until T44==0, then sleep**.

---

## 3. Architecture: Three-Layer Event Model

```mermaid
sequenceDiagram
    participant D as maXTouch device
    participant I as ISR (_MxtInterruptInt)
    participant W as Worker thread
    participant R as MxtRingBuffer
    participant S as Input server (reader)

    D->>I: IRQ line asserts
    Note over I: no I2C access,<br/>just pulse CV
    I->>W: fEventCV.NotifyOne()

    W->>W: fEventCV.Wait() returns
    loop drain until T44==0
        W->>D: I2C read T44+messages
        D-->>W: touch data
        W->>W: aggregate contacts
        W->>R: Write(state)
        R->>R: fDataCV.NotifyOne()
    end
    Note over W: back to fEventCV.Wait()

    S->>R: ReadOrWait()
    alt ring has data
        R-->>S: aggregated state (B_OK)
    else ring empty
        R->>R: fDataCV.Wait() (endless, cancelable)
        Note over R: wakes on NotifyOne<br/>from Write()
        R-->>S: aggregated state (B_OK)
    end
```

**Key design decisions:**

- **ISR does nothing but pulse**: No I2C bus access in interrupt context. The DesignWare I2C controller is shared; holding it during ISR would deadlock other I2C devices.
- **Worker is the I2C pump**: Wakes on ISR pulse, drains all pending T44 cycles, writes aggregated states to the ring. Goes back to sleep when queue empties.
- **Reader is a dumb blocker**: Input server calls `MS_READ_TOUCHPAD`, which blocks on the ring buffer CV until data arrives. No polling, no busy-waiting.

---

## 4. Buffer Synchronization: From Double Buffer to SPSC Ring

### 4.1 Double Buffer (abandoned)

The initial approach used two ring buffers with a ping-pong swap protocol:

```
Worker writes to ring A → TrySwap() → Reader drains ring A
Worker writes to ring B → TrySwap() → Reader drains ring B
```

**Problems found:**
- `TrySwap()` unconditionally signaled the reader even when the ring was empty, causing phantom events
- Metadata race: reader held a raw pointer into a ring while the worker reset `writePos`/`count` on the same ring after swap
- Two semaphores, two rings, index-flip logic — hard to reason about, hard to verify

### 4.2 SPSC Ring Buffer (final)

Replaced with a single ring buffer using `MutexLocker` for data protection and an independent `ConditionVariable` for notification:

```cpp
class MxtRingBuffer {
    mxt_touch_state fSamples[16];
    int32           fReadPos, fWritePos;
    mutex           fMutex;          // protects sample copy
    ConditionVariable fDataCV;       // notification only (own internal lock)
};
```

**Write()** — MutexLocker protects buffer + positions. NotifyOne on every write.

**Read()** — MutexLocker protects drain. Non-blocking: returns `B_TIMED_OUT` if empty.

**ReadOrWait()** — No mutex of its own. Calls `Read()`; if empty, calls `fDataCV.Wait()` (endless, cancelable, uses CV's own internal lock); retries `Read()`.

```mermaid
graph LR
    subgraph Writer "Worker thread"
        A[Drain I2C] --> B[Aggregate contacts]
        B --> C[Write state]
        C --> D[NotifyOne CV]
    end

    subgraph Reader "Input server thread"
        E[ReadOrWait] --> F{Read}
        F -->|data| G[Drain + average]
        F -->|empty| H[CV.Wait endless]
        H --> F
        G --> I[Return touchpad_movement]
    end

    D -. "pulse" -. H
```

**Why this works:**
- MutexLocker protects all shared-state mutation (sample copy, position advance)
- CV uses its own internal spinlock — independent of the data mutex
- NotifyOne fires on every write; reader misses one pulse, catches the next
- ReadOrWait loop: try read → if empty, wait → retry. The wait is endless and cancelable (thread interruption).

---

## 5. The Open-Cookie Bug

### 5.1 Symptom

The driver completed one successful read of 15 accumulated events, then the reader blocked forever on the second `MS_READ_TOUCHPAD`. Worker continued processing interrupts normally. Ring buffer traces showed `Write` notifying the CV, but `ReadOrWait` never woke.

### 5.2 Root Cause

The device `open()` hook copied the entire `MxtDevice`:

```cpp
// BROKEN — creates a second ring buffer with its own CV
MxtDevice* devCookie = new MxtDevice(*device);
```

This produced **two** `MxtRingBuffer` instances:
- Original device's ring → worker writes here, notifies original CV
- Copy's ring → reader opens on this, waits on copy's CV (never notified)

The first read drained 15 events that happened to be in the copy's ring from the copy constructor. The second read blocked on an empty ring whose CV received zero notifications.

### 5.3 Fix

Adopted the `cros_ec_keyboard` pattern: lightweight `open_cookie` holding a pointer to the shared device:

```cpp
struct mxt_open_cookie {
    MxtDevice* fDevice;
};

// open() creates the cookie, not a copy
mxt_open_cookie* c = new mxt_open_cookie();
c->fDevice = device;
device->Open(flags);  // increment shared open count
*_cookie = c;
```

All opens share one `MxtDevice`, one ring buffer, one CV. Worker and reader operate on the same data structure.

---

## 6. Implementation Details

### 6.1 Driver Module Structure

Two modules: `driver_v1` (I2C bus manager interface) and `device_v1` (published device node). Dependencies on `B_DEVICE_MANAGER` and `B_ACPI`.

### 6.2 Device Initialization Sequence

1. Walk ACPI `_CRS` → discover IRQ number, trigger/polarity flags
2. Read info block (family ID, variant, version)
3. Parse object table (T5/T6/T7/T9/T18/T44/T100 addresses)
4. Drain stale boot messages
5. Read touch resolution from T9/T100 range registers
6. Soft reset via T6 command
7. Drain post-reset messages
8. Write essential config (T7 power, T9 control, T18 interrupt behavior)
9. Configure IO-APIC for IRQ GSI
10. Install interrupt handler
11. Spawn worker thread

### 6.3 Message Queue Drain

Per OBP spec §9.4, T44 sits immediately before T5. A single I2C burst from T44 returns the count byte plus the first message. Remaining messages are read via auto-incrementing pointer reads.

Each drain cycle aggregates all contacts into one `mxt_touch_state` (centroid X/Y, average pressure, max finger count, any button). Orientation transform applied per spec §11.1.

### 6.4 Worker Thread Lifecycle

```
spawn → fEventCV.Wait() → ISR wakes → drain loop → fEventCV.Wait() → ...
                                                              ↑              |
                                                              +--------------+
```

The inner drain loop breaks on `B_BAD_DATA` (T44 count == 0, queue empty) or I2C error. Each drain cycle's aggregated state is written to the ring buffer with **stanza-aware protocol**: contact data always streamed, one zero-contact event on touch→no-touch transition (gesture-end signal for input server), redundant zeros suppressed during idle. No artificial snooze between cycles — I2C transactions run at controller speed.

---

## 7. Synchronization Primitives

| Primitive | Header | Purpose |
|-----------|--------|---------|
| `ConditionVariable fEventCV` | `<condition_variable.h>` | ISR → worker notification. `NotifyOne()` from ISR context, `Wait()` in worker thread. |
| `mutex fMutex` | `<lock.h>` | Protects ring buffer sample array and positions. |
| `MutexLocker` | `<util/AutoLock.h>` | RAII wrapper for mutex. Lock/unlock on scope entry/exit. |
| `ConditionVariable fDataCV` | `<condition_variable.h>` | Worker → reader notification. Independent internal spinlock. |

**Critical rule**: `fDataCV.Wait()` is called **without** passing `fMutex`. The CV manages its own waiter list with an internal spinlock. The mutex only protects the shared buffer during copy operations.

---

## 8. Testing Notes

### 8.1 Build verification

```bash
cd generated.x86_64
HAIKU_REVISION=59733 jam -q -c -j8 @nightly-anyboot
```

Driver compiles as `objects/haiku/x86_64/release/add-ons/kernel/drivers/input/i2c_atmel_mxt/i2c_atmel_mxt`. Full image produces a bootable ISO.

### 8.2 Functional testing on WINKY

- Touchpad responds to single-finger movement
- Clickpad button detected via T19 GPIO messages
- Driver is acquiescent under idle (no I2C traffic, worker sleeps on CV)
- Multiple rapid touches produce smooth cursor movement (ring buffer absorbs bursts)

### 8.3 Debug trace evolution

Diagnostic `TRACE` calls were added during development to the ISR, worker drain loop, ring buffer Write/Read/ReadOrWait, and reader Control path. All stripped from hot paths in final code; only `ERROR`-level traces remain for I2C failures.

---

## 9. Known Limitations

- **Single device**: No support for multiple maXTouch controllers
- **T100 partial**: T100 auxiliary data (area, amplitude) parsed but not fully utilized
- **No absolute mode**: Driver reports relative-like centroid; multi-finger gestures reduced to single-point + finger count
- **Firmware config dependency**: Relies on ChromeOS UEFI firmware to program device registers; skips config download

---

## 10. Event Processing Refinement

After the initial interrupt-driven driver was working (enumeration, cursor movement, clickpad button), several event processing issues were discovered on WINKY during real-world testing.

### 10.1 Double-Averaging Problem

**Symptom:** Slow, laggy, "ghosty" cursor movement — cursor trailed behind the finger and jerked under acceleration.

**Root cause:** The ring buffer `Read()` drained ALL accumulated samples and averaged their X/Y positions temporally. This created **ghost positions** — artificial points the finger never actually occupied. The input server then computed deltas from these ghost points, producing jerky movement.

The input server already applies its own smoothing pipeline:
- Small-movement dampening (halves sub-threshold deltas)
- Delta accumulation with fractional remainder tracking (low-pass filter)
- Two-layer acceleration curve with `translation=12.0` divisor

The driver's temporal averaging compounded with the server's smoothing, creating excessive lag. The `i2c_elan` driver (the other I2C touchpad in Haiku) streams events directly with **zero** temporal averaging.

**Fix:** Changed `Read()` to return a single sample — no averaging. The ring buffer is an **event pipe**, not an accumulator.

### 10.2 Ring Buffer as Event Stream

The input server calls `MS_READ_TOUCHPAD` via ioctl exactly **once per 8ms poll cycle** (125 Hz). Each call gets one `touchpad_movement`. The ring buffer bridges the rate mismatch: the device generates events at ~100-200 Hz (T7 power config), the input server consumes at 125 Hz.

**Hybrid read strategy:**
- **Single sample in ring** (slow movement, 1:1 flow): return oldest — FIFO preserves smooth trajectory
- **Multiple samples** (fast swipe, backlog): return latest — cursor stays responsive, no spatial jump

The input server's delta accumulation and fractional remainder tracking handle the gap between samples.

### 10.3 Orientation Transform Bug

**Symptom:** Left/right movement mirrored on the touchpad.

**Root cause:** An extra X-flip was introduced during screen-space conversion. The device reports X=0 at screen left (correct), only Y needs flipping (device Y=0 is at the hinge/screen bottom).

**Fix:** Removed unconditional X-flip; only Y flipped after orientation transform.

### 10.4 Stanza-Aware Event Protocol

**Symptom A (no zero events):** Cursor jumped to top-left corner on next touch after finger lift. The input server's `TouchpadMovement` state machine (`fMovementStarted`, `fPreviousX/Y`) was never reset — stale position caused huge delta on next touch.

**Symptom B (too many zeros):** Spurious double-clicks. Flooding the ring with zero-contact events confused the tap gesture logic — each zero triggered `_NoTouchToMovement`, then next touch re-fired tap detection.

**Fix:** Track **touch stanzas** (contact phases) in the worker thread:

```
touch → touch → touch → lift(write ONE zero) → [block, CPU idle] → next touch
```

- Contact data always streamed to ring
- Touch → no-touch transition: write one zero-contact event (gesture-end signal)
- Already outside stanza: skip redundant zeros (no flood)
- Idle: worker blocks on CV, reader blocks on ring CV (CPU-efficient)

This gives the input server its gesture-end reset signal without flooding the tap logic.

### 10.5 Worker Thread Refinements

- **Removed `snooze(1000)`** between drain cycles — unnecessary 1ms delay. The device either has data or doesn't; I2C transactions run at controller speed.
- **T9 Ctrl=0x83** matches Windows reference driver (crostouchpad4-atmel). ActiveTouches=1; multi-finger detection comes from multiple T9 messages per drain cycle, not the ActiveTouches field.

---

## 11. V2 Vision: Virtualized Touch Engine

The current driver (V1) projects raw drain-cycle aggregates through a ring buffer event pipe to the input server. It works but requires the input server to interpret absolute positions, compute deltas, apply smoothing, and handle gesture state — all based on events that are already centroid-averaged within each drain cycle.

### 11.1 Motivation

The SDHCI/MMC bus driver (`src/add-ons/kernel/bus_managers/sdhci/`) uses a **VirtualControllerState** cache: the worker thread maintains a coherent, virtualized view of the controller's state, and the rest of the system interacts with that abstraction rather than raw hardware registers. This pattern decouples messy hardware timing from clean software interfaces.

The same approach applies here: the maXTouch generates a rich stream of per-contact messages at ~200 Hz, but the input server expects a simpler 125 Hz touchpad event stream with well-formed gesture boundaries. A **touch engine** in the worker thread would bridge this gap.

### 11.2 Architecture

```
maXTouch device (~200 Hz per-contact messages)
    ↓
Worker thread: Touch Engine (stateful)
    ├── Contact table (ID → x, y, pressure, type)
    ├── Gesture state machine (move, tap, lift, scroll)
    ├── Rate limiter (125 Hz output)
    └── Well-formed event generator
        ↓
Ring buffer (event pipe)
    ↓
Input server (naive consumer, one event per 8ms poll)
```

### 11.3 Touch Engine Responsibilities

**Contact tracking:** Parse each T9/T100 message into a contact table keyed by report ID. Track individual finger positions, detect new/lost contacts. This is data the input server never sees but that enables proper gesture classification.

**Gesture classification:** Distinguish tap vs. move vs. lift in-kernel, where we have full contact data. Currently the input server infers gestures from sparse `touchpad_movement` events — it has to guess from zPressure thresholds and finger width heuristics. The engine would know for sure.

**Scroll detection:** Two-finger scroll and edge scroll detected in-kernel based on raw contact data, not centroid position. Currently the input server's `TouchpadMovement::_CheckScrollingToMovement` uses position-based heuristics (edge zones, finger count from bitmask). The engine could detect scroll gestures from actual two-finger trajectories and emit clean wheel events.

**Rate limiting:** Output events at 125 Hz to match the input server's poll rate. When the device generates faster, the engine picks the best representative event for each output slot — latest position for responsiveness, with proper gesture boundaries preserved.

**Well-formed output:** Each event is a complete, self-contained `touchpad_movement` that requires zero interpretation from the input server. Gesture boundaries explicit (touch start, movement, lift). Position always valid (no ghost averages). Finger count accurate (from contact table, not ring sample count).

### 11.4 Read Interface

The ring buffer's `Read()` becomes trivial: return one well-crafted event, advance pointer. The engine ensures every event in the ring is correct — no hybrid read logic needed. The input server sees a clean, consistent stream.

```cpp
// V2 Read() — simple FIFO, engine guarantees correctness
status_t MxtRingBuffer::Read(mxt_touch_state& state)
{
    MutexLocker lock(&fMutex);
    if (fReadPos == fWritePos)
        return B_TIMED_OUT;
    state = fSamples[fReadPos];
    fReadPos = (fReadPos + 1) % MXT_RING_CAPACITY;
    return B_OK;
}
```

### 11.5 When to Build

The V1 driver is **workable** for single-finger movement and clickpad operation. Two-finger gestures (right-click, scroll) are unreliable due to centroid-based reporting and the input server's heuristic gesture detection. The V2 engine would make these reliable by design.

Priority: after current platform bring-up tasks are complete. The V1 architecture (ISR pulse → worker drain → ring buffer → blocking reader) remains sound; the engine is an enhancement within the worker thread, not an architectural change.

---

## 12. References

- [Atmel maXTouch OBP Specification](atmel-maxtouch-trackpad-spec.md) — device protocol reference
- [ChromeOS EC Keyboard Driver Log](cros-ec-keyboard-driver-development-log.md) — open_cookie pattern, IRQ discovery
- [Haiku Synchronization Primitives](The Haiku Book_ Synchronization primitives.html) — ConditionVariable, mutex semantics
- [SDHCI Worker Architecture](sdhci-worker-architecture.md) — VirtualControllerState pattern, worker-driven design
- `src/add-ons/kernel/drivers/input/cros_ec_keyboard/` — ring buffer + CV pattern, ACPI _CRS walk
- `src/add-ons/kernel/drivers/input/i2c_elan/` — touchpad device module structure (no temporal averaging)
- `src/add-ons/input_server/devices/mouse/movement_maker.cpp` — input server smoothing pipeline
- `src/add-ons/input_server/devices/mouse/MouseInputDevice.cpp` — 125 Hz poll rate, touchpad control thread
