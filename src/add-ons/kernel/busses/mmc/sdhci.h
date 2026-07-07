/*
 * Copyright 2018-2025 Haiku, Inc. All rights reserved.
 * Distributed under the terms of the MIT License.
 *
 * Authors:
 *		B Krishnan Iyer, krishnaniyer97@gmail.com
 *		Adrien Destugues, pulkomandy@pulkomandy.tk
 *		Ron Ben Aroya, sed4906birdie@gmail.com
 */
#ifndef _SDHCI_H
#define _SDHCI_H


#include <condition_variable.h>
#include <semaphore.h>
#include <device_manager.h>

#include <KernelExport.h>

#include "mmc.h"


// ============================================================================
// SDHCI controller quirks bitmask — set by platform layer (ACPI/PCI) based on
// HID/UID/capability detection. These flags describe what the controller IS,
// not what to do with each command. Command-level constraints are computed
// from this mask at runtime via GetCommandConstraints().
// ============================================================================

#define SDHCI_QUIRK_BROKEN_PRESET_VALUES	(1 << 0)
		// BayTrail: preset value registers at 0x60+ are non-functional.
		// The driver must not enable preset mode (HOST_CONTROL_2 bit 15).

#define SDHCI_QUIRK_POWER_ON_DELAY_MS	(1 << 1)
		// BayTrail: after writing Power Control to turn on the card,
		// wait ~10ms before the controller accepts commands reliably.

#define SDHCI_QUIRK_STOP_TRANSMISSION_BUSY (1 << 2)
		// BayTrail: STOP_TRANSMISSION (CMD12) requires treating it as
		// having a busy response even though the SD spec doesn't specify
		// one for this command.

#define SDHCI_QUIRK_TIMEOUT_CLOCK_FROM_SD_CLK (1 << 3)
		// BayTrail: timeout clock is derived from the SD clock, not an
		// independent fixed clock. The default timeout calculation in
		// TimeoutControl::SetDivider assumes an independent timeout clock.

#define SDHCI_QUIRK_CARD_ON_NEEDS_BUS_ON (1 << 4)
		// BayTrail: full software reset turns off bus power. Must re-enable
		// after reset if a card is present (Section 12.4 of BYT spec).

#define SDHCI_QUIRK_EMMC_HW_RESET		(1 << 5)
		// eMMC controller: has a dedicated hardware reset line driven via
		// Power Control register bit 4. Must be toggled before CMD0 for
		// a clean card state (Section 12.2 of spec).

#define SDHCI_QUIRK_NEEDS_IOSF_MBI_OCP_FIXUP	(1 << 6)
		// BayTrail: needs IOSF-MBI OCP timeout fixup at probe time.
		// Without this, the controller's over-current protection fires
		// prematurely and kills commands taking longer than a few microseconds.


// ============================================================================
// Controller personality interface — abstracts lifecycle quirks and per-command
// behavior for controllers that deviate from the SDHCI standard.
// The quirks bitmask drives command-level constraints; the personality handles
// init-time patches, reply type overrides, OCR validation, and timeout config.
// ============================================================================

struct CommandConstraints {
	uint8  maxRetries;
	int    timeoutMs;        // per-attempt poll budget (0 = engine default ~2s)
	bool   validateOCR;      // filter spurious OCR responses internally
	bool   needsBusResetOnError; // reset bus before retrying on error

	CommandConstraints()
		:
		maxRetries(0),
		timeoutMs(0),
		validateOCR(false),
		needsBusResetOnError(false)
	{
	}
};


class SdhciBus;  // forward declaration

	class BayTrailPersonality;

class ControllerPersonality {
public:
	virtual ~ControllerPersonality() = default;

	// ── Command-level policy ─────────────────────────────────────────────

	// Validate an OCR response. Returns true if the response is sane.
	// The engine uses this to filter transient BYT errata (garbage values
	// from uninitialized registers) before exposing results to callers.
	virtual bool ValidateOcr(uint32 ocr, card_type cardType) const = 0;

	// Determine reply type for a command. Some controllers need different
	// reply types than the spec suggests (e.g., BYT CMD12 as R1b).
	// Returns 0 to use engine default from spec table.
	virtual uint8 ReplyTypeFor(uint8 command, card_type cardType) const;

	// ── Controller lifecycle quirks ──────────────────────────────────────

	// Apply controller-specific register patches after software reset.
	// Called during SdhciBus constructor before any commands are sent.
	virtual void PostResetInit(SdhciBus* bus) const = 0;

	// Return timeout clock in kHz (0 = auto-detect from Capabilities reg).
	// BayTrail eMMC overrides to 1000 kHz (Section 12.7 of BYT spec).
	virtual uint32 GetTimeoutClockKHz() const { return 0; }

	// Returns true if timeout clock derives from SD clock domain.
	// If true, engine recalculates timeout divider on every SetClock().
	virtual bool TimeoutClockUsesSDClock() const { return false; }

	// Called when card is removed — personality can do cleanup or state notes.
	virtual void OnCardRemoved() const {}

	// Called when card is inserted — personality can set initial state.
	virtual void OnCardInserted() const {}
};


// ============================================================================
// Command constraints dispatch — derives per-command behavior from the quirks
// bitmask. This is a policy function, not a data structure. Different
// controllers may return different policies for the same command code.
// The engine calls this during convergence to get retry budget and validation
// hints for each specific command.
// ============================================================================

inline CommandConstraints
GetCommandConstraints(uint8 command, uint32 quirks)
{
	CommandConstraints c;

	switch (command) {
		case GO_IDLE_STATE:
			break;  // no response, no retries needed

		case MMC_SEND_OP_COND:
		case SD_SEND_OP_COND:
			if (quirks & SDHCI_QUIRK_POWER_ON_DELAY_MS) {
				c.maxRetries = 20;
				c.validateOCR = true;
			}
			break;

		case SD_APP_CMD:
			// ACMD55 frequently times out on BYT — allow a few retries.
			if (quirks & SDHCI_QUIRK_POWER_ON_DELAY_MS) {
				c.maxRetries = 3;
				c.timeoutMs = 200;
			}
			break;

		case SD_STOP_TRANSMISSION:
			if (quirks & SDHCI_QUIRK_STOP_TRANSMISSION_BUSY)
				c.needsBusResetOnError = true;
			break;

		case SELECT_DESELECT_CARD:
		case SD_ERASE:
			if (quirks & SDHCI_QUIRK_CARD_ON_NEEDS_BUS_ON)
				c.needsBusResetOnError = true;
			// BYT: CMD7 (R1b) can timeout due to unreliable busy detection.
			// Allow retries so a spurious timeout doesn't kill the whole init.
			if (quirks & SDHCI_QUIRK_TIMEOUT_CLOCK_FROM_SD_CLK) {
				c.maxRetries = 3;
				c.timeoutMs = 2000;
			}
			break;

		// CMD6/MMC_SWITCH (eMMC) uses R1b — same unreliable busy detection
		// issue as CMD7 on BYT. Without retries, a single spurious timeout
		// kills the speed/width upgrade and leaves the eMMC at 400kHz/1-bit.
		// Note: SD_SET_BUS_WIDTH (ACMD6) shares enum value 6 but uses R1 for
		// SD cards; the retry constraint is harmless for non-R1b commands.
		case MMC_SWITCH:
			if (quirks & SDHCI_QUIRK_TIMEOUT_CLOCK_FROM_SD_CLK) {
				c.maxRetries = 3;
				c.timeoutMs = 2000;
				c.needsBusResetOnError = true;
			}
			break;

		// Data commands — BYT controllers are notorious for data timeouts
		// caused by the timeout clock deriving from the SD clock domain.
		// When the card enters busy mode or stalls, the timeout counter
		// effectively freezes, making hardware timeouts unreliable.
		// Poll-based detection + bus-reset retry handles this cleanly.
		case SD_READ_SINGLE_BLOCK:
		case SD_WRITE_SINGLE_BLOCK:
		case SD_READ_MULTIPLE_BLOCKS:
		case SD_WRITE_MULTIPLE_BLOCKS:
			if (quirks & SDHCI_QUIRK_TIMEOUT_CLOCK_FROM_SD_CLK) {
				c.maxRetries = 3;
				c.timeoutMs = 5000;
				c.needsBusResetOnError = true;
			}
			break;

		default:
			break;
	}

	return c;
}


// ============================================================================
// Virtual controller state cache — maintained by the worker thread (sole HW
// accessor). Callers check this cached view to avoid reading hardware directly
// for common checks. Updated after each command completion and optionally
// after ISR wakeups (though ISR does NO hardware access per our design).
// ============================================================================

struct VirtualControllerState {
	// Cached present-state fields — updated by worker after each command.
	bool				commandInhibit;
	bool				dataInhibit;
	bool				cardInserted;
	bool				regulatorStable;

	// Invariant state — set once at init, sticky.
	card_type			cardType;
	uint8				baseClockMHz;
	bool				presetModeEnabled;
	bool				highSpeedEnabled;
	int					dataWidthBits;       // 1, 4, or 8
	uint32				currentClockKHz;

	VirtualControllerState()
		:
		commandInhibit(true),
		dataInhibit(true),
		cardInserted(false),
		regulatorStable(false),
		cardType(CARD_TYPE_UNKNOWN),
		baseClockMHz(0),
		presetModeEnabled(false),
		highSpeedEnabled(false),
		dataWidthBits(1),
		currentClockKHz(400)
	{
	}

	// Sync mutable fields from real hardware registers. Called by the worker
	// after each command attempt completes (success or failure). The ISR does
	// NOT touch this — it's updated exclusively in the worker loop.
	void
	SyncFromHardware(struct registers* regs);
};


// ============================================================================
// TransactionLog — monotonic epoch counter, lives inside SdhciBus.
// Provides atomic get/increment for unique ticket IDs.
// ============================================================================

class TransactionLog {
public:
				TransactionLog() : fEpoch(0) {}

			uint32			GetNext()
			{
				return __sync_fetch_and_add(&fEpoch, 1);
			}

private:
			volatile uint32	fEpoch;
};


// ============================================================================
// ADMA2 descriptor — 32-bit scatter/gather entry.
// Per SDHCI spec v3.00 Section 4.4.1: 8 bytes per descriptor, table aligned to
// 64-byte boundary. Each entry describes one contiguous physical memory segment.
// ============================================================================

struct Adma2Descriptor {
	uint16_t	length;		// Bytes in this segment (max 0x3FFF = 16383)
	uint8_t		attributes;	// 0x06 = valid data; 0x0C = valid + end-of-table
	uint8_t		reserved;	// Must be zero
	uint32_t	address;		// 32-bit physical address (little-endian)
} __attribute__((packed));

// ADMA2 attribute values
enum Adma2Attributes {
	ADMA2_VALID			= 0x06,
	ADMA2_VALID_END		= 0x0C,
};

// ============================================================================
// Transaction — ref-counted ticket object.
//
// Lifecycle:
//   Created via New() with refcount=1 (retained by caller).
//   Caller CAS-swaps into mailbox, worker CAS-exchanges it out.
//   Worker manually retains before processing, releases after done.
//   Caller reads result from ticket, then releases.
//   When refcount reaches 0, the object self-destructs.
//
//   On timeout, caller checks if mailbox still points to its ticket
//   (proves worker hasn't claimed), CAS-resets it to nullptr, then releases.
// ============================================================================

struct Transaction {
	enum State : int8 { kIdle = 0, kDone = 1 };

	// Immutable fields — set in constructor via New()
	uint8		command;
	uint32		argument;
	uint16		replyType;
	uint16		transferMode;
	uint32*		response;	// output — worker writes here (nullable)
	bool		dataPresent;	// if true, DMA fields below are valid

	// Data phase fields — set in constructor via New()
	addr_t		dmaAddress;			// SDMA: 32-bit physical address
	uint16		blockSize;
	uint32		blockCount;
	uint32		epoch;			// unique ticket ID

	// ADMA2 fields — set by caller for ADMA2 transfers.
	// When adma2Table is non-null, the worker uses ADMA2 instead of SDMA.
	mmc_adma2_descriptor*	adma2Table;	// NULL = use SDMA
	uint32		adma2EntryCount;		// entries in descriptor table

	// Mutable fields — atomic getter/setter
	State		state;			// worker sets to kDone on completion
	status_t	result;			// worker sets on completion

	// Reference counting — atomic, manual
	volatile int32	fRefCount;

	// Retain/release semantics. Refcount starts at 1 (retained by creator).
	// When it reaches 0, the object self-destructs.
	void			Retain() { __sync_fetch_and_add(&fRefCount, 1); }
	void			Release();

	// Factory — immutable fields set in constructor. Refcount = 1.
	static Transaction* New(uint8 command, uint32 argument,
		uint16 replyType, uint16 transferMode, uint32* response,
		bool dataPresent, addr_t dmaAddress, uint16 blockSize,
		uint32 blockCount, uint32 epoch);

private:
				Transaction(uint8 command, uint32 argument,
					uint16 replyType, uint16 transferMode,
					uint32* response, bool dataPresent,
					addr_t dmaAddress, uint16 blockSize,
					uint32 blockCount, uint32 epoch);
};


// ============================================================================
// TicketHolder — RAII wrapper for the caller side.
// Auto-releases the transaction when it goes out of scope.
// ============================================================================

class TicketHolder {
public:
				explicit TicketHolder(Transaction* ticket) : fTicket(ticket) {}
				~TicketHolder();

			Transaction*	Get() const { return fTicket; }

private:
			Transaction*	fTicket;
};


// ============================================================================
// SdhciBus — the SDHCI controller driver core.
//
// Architecture:
//   ISR (HandleInterrupt) → acknowledge + WakeWorker() only. No hardware
//   reads, no state updates, no work. Purely a "check again" signal.
//
//   Worker (_WorkerLoop) → sole HW accessor. Runs convergence loop with
//   per-command retry budget, OCR validation filter, and card presence
//   polling. Updates VirtualControllerState cache after each attempt.
//
//   Ref-counted ticket mailbox: caller creates a Transaction via New()
//   (refcount=1), CAS-swaps it into fPendingTransaction, then blocks on
//   fCallerSem. Worker CAS-exchanges the ticket out, retains it, processes
//   it, writes result, signals the caller, and releases its reference. The
//   ticket self-destructs when both references are released. No "mailbox
//   busy" — the CAS always succeeds because the worker always leaves
//   fPendingTransaction = nullptr when idle. Timeouts are harmless: the
//   caller checks if the mailbox still points to its ticket (proves worker
//   hasn't claimed), and if so resets it to idle via CAS; otherwise the
//   worker owns the ticket and will finish processing it harmlessly.
// ============================================================================

class SdhciBus {
	public:
								SdhciBus(struct registers* registers, uint8 irq,
									uint32 quirks = 0);
								~SdhciBus();

			void				EnableInterrupts(uint32 mask);
			void				DisableInterrupts();

			// Queue a command for the worker thread to execute. The RAII
			// RecursiveLocker inside serializes callers against each other.
			// Blocks on fCallerSem until the worker completes it.
			status_t			ExecuteCommand(uint8 command, uint32 argument,
									uint32* response);

			// Queue an IO transfer for the worker thread. Transfers data in
			// 512-byte blocks using SDMA (single physical address). Each block
			// queued to the worker and waited upon before proceeding.
			status_t			DoIO(uint8 command, IOOperation* operation,
									bool offsetAsSectors);

			// Queue an IO transfer using ADMA2 scatter/gather DMA. The caller
			// builds an Adma2Descriptor table from the IOOperation's DMABuffer
			// segments; the worker writes the table's physical address to the
			// ADMA system address register instead of the SDMA register.
			// admaTable is allocated by the caller and freed after completion.
			status_t			DoIOADMA2(uint8 command, uint32 argument,
									uint16 transferMode,
									mmc_adma2_descriptor* admaTable,
									uint32 admaEntryCount);

			int32				HandleInterrupt();
			status_t			InitCheck();
			void				Reset();
			void				SetClock(int kilohertz, bool allowAuto = true);
			void				SetScanSemaphore(sem_id sem);
			void				SetBusWidth(int width);
			void				SetCardType(card_type type);
			void				TerminateBus();

			// Restore controller state after TerminateBus(). Re-enables power
			// (if card present), applies BayTrail power-on delay, and
			// reconfigures the initialization clock. Used by MMCBus during
			// ACMD41 retry loops to recover from bus resets.
			void				RestoreAfterReset();

			// Toggle the eMMC hardware reset line (Power Control bit 4).
			// Per spec Section 12.2: assert >=9us, deassert, wait 500us.
			// No-op if SDHCI_QUIRK_EMMC_HW_RESET is not set on this controller.
			void				EmmcHardwareReset();

			// Read eMMC EXT_CSD (512-byte data read via CMD8).
			// execute_command has no data phase support; this sets up the transfer.
			status_t			ReadExtCsd(uint16_t rca, uint8_t* buffer);

			// IRQ handler calls this to wake the worker. It is purely a
			// notification — the ISR does NO hardware access.
			void				WakeWorker();

		friend class BayTrailPersonality;
	private:
			bool				PowerOn();
			bool				ForcePowerOn();
			void				PowerOff();
			bool				_SetBusVoltage();

		static	status_t			_WorkerThread(void*);

	private:
			// Execute a single attempt of the transaction (one poll loop).
			// The convergence wrapper (_ConvergeCommand) calls this in a loop
			// with backoff until success, validation passes, or retries exhaust.
			status_t			_ExecuteTransaction(Transaction* txn,
									uint8 replyType, int timeoutMs = 0);

			// Run the convergence retry loop: attempts + OCR validation filter.
			// The worker calls this after claiming work from the mailbox.
			status_t			_ConvergeCommand(Transaction* txn);

			void				_WorkerLoop();

	private:
				// Hardware register base pointer — accessed by personality layer.
		registers*		fRegisters;
			uint8				fIrq;
			sem_id				fScanSemaphore;
			status_t			fStatus;
			thread_id			fWorkerThread;
			card_type			fCardType;

			// Bus lock — serializes all callers against each other.
			recursive_lock		fBusLock;

			ConditionVariable		fWorkerWakeCV;
			// Atomic mailbox pointer: caller CAS-swaps its ticket into
			// fPendingTransaction (always succeeds — worker leaves it = nullptr
			// when idle). Worker CAS-swaps the ticket out, processes it, then
			// resets to nullptr. Volatile ensures ISR wakeups can observe the
			// current state without reading through fBusLock.
			volatile Transaction*	fPendingTransaction;

			// Counting semaphore — 1:1 signaling worker→caller on completion.
			// Fires immediately if worker already finished (count > 0). Caller
			// acquires it after the worker writes result to the ticket object.
			sem_id				fCallerSem;

			// Monotonic epoch counter for unique ticket IDs. Each Transaction
			// gets a unique ID from this counter, used for timeout safety: if
			// the mailbox still points to our ticket when we time out, we know
			// the worker hasn't claimed it yet and can safely reset the mailbox.
			TransactionLog		fTransactionLog;

			// Controller-specific quirks bitmask — set by ACPI/PCI platform
			// layer based on HID/UID/capability detection. Drives command
			// constraints via GetCommandConstraints() and personality hooks.
			uint32				fQuirks;

			// Personality pointer — non-null for controllers with quirks
			// that need lifecycle handling (PostResetInit, OCR validation,
			// timeout override, card presence notifications). Null means
			// "use built-in engine defaults" — zero cost for standard SDHCI.
			const ControllerPersonality* fPersonality;

			// Virtual controller state cache — maintained by worker thread.
			VirtualControllerState fVCState;
};


class SdhciDevice {
	public:
		device_node*	fNode;
		uint8_t			fRicohOriginalMode;
};


// ============================================================================
// Register accessor classes (unchanged from previous version)
// ============================================================================

class TransferMode {
	public:
		uint16_t Bits() { return fBits; }

		static const uint8_t kR1 = 0 << 6;
		static const uint8_t kR5 = 1 << 6;

		static const uint8_t kMulti = 1 << 5;
		static const uint8_t kSingle = 0 << 5;

		static const uint8_t kRead = 1 << 4;
		static const uint8_t kWrite = 0 << 4;

		static const uint8_t kAutoCmdDisabled = 0 << 2;
		static const uint8_t kAutoCmd12Enable = 1 << 2;
		static const uint8_t kAutoCmd23Enable = 2 << 2;
		static const uint8_t kAutoCmdAutoSelect
			= kAutoCmd23Enable | kAutoCmd12Enable;

		static const uint8_t kBlockCountEnable = 1 << 1;

		static const uint8_t kDmaEnable = 1;
		static const uint8_t kNoDmaOrNoData = 0;

	private:
		volatile uint16_t fBits;
} __attribute__((packed));


// ============================================================================
// Transfer mode computation — shared by ExecuteCommand and DoIO.
// Computes the TransferMode register value for any MMC command.
// Returns 0 if the command has no data phase.
// ============================================================================

inline uint16
ComputeTransferMode(uint8 command)
{
	uint16 mode = 0;

	switch (command) {
		case SD_READ_SINGLE_BLOCK:
			mode = TransferMode::kRead | TransferMode::kDmaEnable;
			break;
		case SD_READ_MULTIPLE_BLOCKS:
			mode = TransferMode::kRead | TransferMode::kMulti
				| TransferMode::kAutoCmd12Enable | TransferMode::kBlockCountEnable
				| TransferMode::kDmaEnable;
			break;
		case SD_WRITE_SINGLE_BLOCK:
			mode = TransferMode::kWrite | TransferMode::kDmaEnable;
			break;
		case SD_WRITE_MULTIPLE_BLOCKS:
			mode = TransferMode::kWrite | TransferMode::kMulti
				| TransferMode::kAutoCmd12Enable | TransferMode::kBlockCountEnable
				| TransferMode::kDmaEnable;
			break;
		default:
			// No data phase — caller must not set dataPresent.
			break;
	}

	return mode;
}


class Command {
	public:
		uint16_t Bits() { return fBits; }

		void SendCommand(uint8_t command, uint8_t type)
		{
			fBits = (command << 8) | type;
		}

		static const uint8_t kDataPresent = 0x20;
		static const uint8_t kCheckIndex = 0x10;
		static const uint8_t kCRCEnable = 0x8;
		static const uint8_t kSubCommand = 0x4;
		static const uint8_t kReplySizeMask = 0x3;
		static const uint8_t k32BitResponse = 0x2;
		static const uint8_t k128BitResponse = 0x1;
		static const uint8_t k32BitResponseCheckBusy = 0x3;

		// Standard response types from SD card specification
		static const uint8_t kNoReplyType = 0;
		static const uint8_t kR1Type = kCheckIndex | kCRCEnable
			| k32BitResponse;
		static const uint8_t kR1bType = (kCheckIndex | kCRCEnable
			| k32BitResponseCheckBusy) & (~ kDataPresent);
 		static const uint8_t kR2Type = kCRCEnable | k128BitResponse;
		static const uint8_t kR3Type = k32BitResponse;
		static const uint8_t kR6Type = kCheckIndex | k32BitResponse;
		static const uint8_t kR7Type = kCheckIndex | kCRCEnable
			| k32BitResponse;

	private:
		volatile uint16_t fBits;
} __attribute__((packed));


class PresentState {
	public:
		uint32_t Bits() { return fBits; }

		bool IsCardInserted() { return fBits & (1 << 16); }
		bool CommandInhibit() { return fBits & (1 << 0); }
		bool DataInhibit() { return fBits & (1 << 1); }
		bool RegulatorStable() { return fBits & (1 << 26); }

	private:
		volatile uint32_t fBits;
} __attribute__((packed));


class PowerControl {
	public:
		uint8_t Bits() { return fBits; }

		void SetVoltage(int voltage) {
			fBits |= voltage | kBusPowerOn;
		}
		void PowerOff() { fBits &= ~kBusPowerOn; }

		// eMMC hardware reset via vendor extension (BayTrail bit 4).
		// Assert the reset line.
		void AssertEmmcReset() { fBits |= kEmmcDeviceReset; }
		// Deassert the reset line.
		void DeassertEmmcReset() { fBits &= ~kEmmcDeviceReset; }

		static const uint8_t k3v3 = 7 << 1;
		static const uint8_t k3v0 = 6 << 1;
		static const uint8_t k1v8 = 5 << 1;
	private:
		volatile uint8_t fBits;

		static const uint8_t kBusPowerOn = 1;
		static const uint8_t kEmmcDeviceReset = 1 << 4;
} __attribute__((packed));


class ClockControl
{
	public:
		uint16_t Bits() { return fBits; }

		uint16_t SetDivider(uint16_t divider) {
			if (divider == 1)
				divider = 0;
			else
				divider /= 2;
			uint16_t bits = fBits & ~0xffc0;
			bits |= divider << 8;
			bits |= (divider >> 8) & 0xc0;
			fBits = bits;

			return divider == 0 ? 1 : divider * 2;
		}

		void EnableInternal() { fBits |= 1 << 0; }
		bool InternalStable() { return fBits & (1 << 1); }
		void EnableSD() { fBits |= 1 << 2; }
		void DisableSD() { fBits &= ~(1 << 2); }
		void EnablePLL() { fBits |= 1 << 3; }
	private:
		volatile  uint16_t fBits;
} __attribute__((packed));


class TimeoutControl {
	public:
		void SetDivider(uint32_t base_khz, uint32_t delay_ms) {
			uint32_t i;
			for (i = 13; i < 27; i++) {
				if ((base_khz * delay_ms) <= (1u << i))
					break;
			}

			fBits = i - 13;
		}

		void SetDividerRaw(uint8_t divider) {
			fBits = divider;
		}

	private:
		volatile  uint8_t fBits;
} __attribute__((packed));


class SoftwareReset {
	public:
		uint8_t Bits() { return fBits; }

		bool ResetAll() {
			fBits = 1;
			int i = 0;
			while ((fBits & 1) != 0 && i++ < 10)
				snooze(10000);
			return i < 10;
		}

		void ResetCommandAndDataLines() {
			fBits |= 6;
			while(fBits & 6);
		}

		void ResetCommandLine() {
			fBits |= 2;
			while(fBits & 2);
		}

		void ResetDataLine() {
			fBits |= 4;
			while(fBits & 4);
		}

	private:
		volatile uint8_t fBits;
} __attribute__((packed));


// ============================================================================
// Interrupt register masks (unchanged)
// ============================================================================

#define SDHCI_INT_CMD_CMP			0x00000001
#define SDHCI_INT_TRANS_CMP			0x00000002
#define SDHCI_INT_BLOCK_GAP			0x00000004
#define SDHCI_INT_DMA				0x00000008
#define SDHCI_INT_BUF_WRITE_READY	0x00000010
#define SDHCI_INT_BUF_READ_READY	0x00000020
#define SDHCI_INT_CARD_INS			0x00000040
#define SDHCI_INT_CARD_REM			0x00000080
#define SDHCI_INT_CARD_STATUS		0x00000100
#define SDHCI_INT_A					0x00000200
#define SDHCI_INT_B					0x00000400
#define SDHCI_INT_C					0x00000800
#define SDHCI_INT_RETUNING			0x00001000
#define SDHCI_INT_ERROR				0x00008000
#define SDHCI_INT_COMMAND_TIMEOUT	0x00010000
#define SDHCI_INT_COMMAND_CRC		0x00020000
#define SDHCI_INT_COMMAND_END_BIT	0x00040000
#define SDHCI_INT_COMMAND_INDEX 	0x00080000
#define SDHCI_INT_DATA_TIMEOUT	 	0x00100000
#define SDHCI_INT_DATA_CRC		 	0x00200000
#define SDHCI_INT_DATA_END		 	0x00400000
#define SDHCI_INT_BUS_POWER			0x00800000
#define SDHCI_INT_AUTO_CMD_ERROR	0x01000000
#define SDHCI_INT_ADMA_ERROR		0x02000000
#define SDHCI_INT_TUNING_ERROR		0x04000000
#define SDHCI_INT_VENDOR_ERRORS		0xF0000000

#define	 SDHCI_INT_CMD_ERROR_MASK	(SDHCI_INT_COMMAND_TIMEOUT \
		| SDHCI_INT_COMMAND_CRC | SDHCI_INT_COMMAND_END_BIT | SDHCI_INT_COMMAND_INDEX)

#define SDHCI_INT_CMD_MASK 			(SDHCI_INT_CMD_CMP | SDHCI_INT_CMD_ERROR_MASK)
#define SDHCI_INT_TRANSFER_MASK 	(SDHCI_INT_TRANS_CMP | SDHCI_INT_DATA_TIMEOUT)

#define SDHCI_INT_ERROR_MASK		(SDHCI_INT_VENDOR_ERRORS | SDHCI_INT_TUNING_ERROR \
	| SDHCI_INT_ADMA_ERROR | SDHCI_INT_AUTO_CMD_ERROR | SDHCI_INT_BUS_POWER | SDHCI_INT_DATA_END \
	| SDHCI_INT_DATA_CRC | SDHCI_INT_DATA_TIMEOUT | SDHCI_INT_CMD_ERROR_MASK)
#define SDHCI_INT_NORMAL_MASK 		(SDHCI_INT_CMD_CMP | SDHCI_INT_TRANS_CMP \
	| SDHCI_INT_BLOCK_GAP | SDHCI_INT_DMA | SDHCI_INT_BUF_WRITE_READY | SDHCI_INT_BUF_READ_READY \
	| SDHCI_INT_CARD_INS | SDHCI_INT_CARD_REM | SDHCI_INT_CARD_STATUS | SDHCI_INT_A | SDHCI_INT_B \
	| SDHCI_INT_C | SDHCI_INT_RETUNING)


// ============================================================================
// Capability and control register classes (unchanged)
// ============================================================================

class Capabilities
{
	public:
		uint8_t ClockMultiplier() { return (fBits >> 48) & 0xFF; }
		uint8_t RetuningModes() { return (fBits >> 46) & 3; }
		bool UseTuningForSDR50() { return (fBits >> 45) & 1; }
		uint8_t RetuningTimerCount() { return (fBits >> 40) & 7; }
		bool TypeDSupport() { return (fBits >> 38) & 1; }
		bool TypeCSupport() { return (fBits >> 37) & 1; }
		bool TypeASupport() { return (fBits >> 36) & 1; }
		bool DDR50Support() { return (fBits >> 34) & 1; }
		bool SDR104Support() { return (fBits >> 33) & 1; }
		bool SDR50Support() { return (fBits >> 32) & 1; }
		uint8_t SlotType() { return (fBits >> 30) & 3; }
		bool AsynchronousInterrupts() { return (fBits >> 29) & 1; }
		bool SystemBus64Bits() { return (fBits >> 28) & 1; }
		uint8_t SupportedVoltages() { return (fBits >> 24) & 7; }
		bool SuspendResume() { return (fBits >> 23) & 1; }
		bool SimpleDMA() { return (fBits >> 22) & 1; }
		bool HighSpeed() { return (fBits >> 21) & 1; }
		bool AdvancedDMA() { return (fBits >> 19) & 1; }
		bool Embedded8Bit() { return (fBits >> 18) & 1; }
		uint8_t MaxBlockLength() { return (fBits >> 16) & 3; }
		uint8_t BaseClockFrequency() { return (fBits >> 8) & 0xFF; }
		uint32_t TimeoutClockFrequency()
		{
			bool megahertz = (fBits >> 7) & 1;
			uint32_t frequency = (fBits >> 0) & 0x1F;
			if (megahertz)
				frequency *= 1000;
			return frequency;
		}

		static const uint8_t k3v3 = 1;
		static const uint8_t k3v0 = 2;
		static const uint8_t k1v8 = 4;

	private:
		uint64_t fBits;
} __attribute__((packed));


class HostControllerVersion {
	public:
		const uint8_t specVersion;
		const uint8_t vendorVersion;
} __attribute__((packed));


class HostControl {
	public:
		void SetDMAMode(uint8_t dmaMode)
		{
			value = (value & ~kDmaMask) | dmaMode;
		}

		void SetDataTransferWidth(uint8_t width)
		{
			value = (value & ~kDataTransferWidthMask) | width;
		}

		void SetHighSpeed(bool enable)
		{
			if (enable)
				value |= (1 << 2);
			else
				value &= ~(1 << 2);
		}

		uint8 Bits() { return value; }

		static const uint8_t kDmaMask = 3 << 3;
		static const uint8_t kSdma = 0 << 3;
		static const uint8_t kAdma32 = 2 << 3;
		static const uint8_t kAdma64 = 3 << 3;

		static const uint8_t kDataTransfer1Bit = 0;
		static const uint8_t kDataTransfer4Bit = 1 << 1;
		static const uint8_t kDataTransfer8Bit = 1 << 5;

		static const uint8_t kDataTransferWidthMask
			= kDataTransfer4Bit | kDataTransfer8Bit;
	private:
		volatile uint8_t value;
} __attribute__((packed));


class BlockSize {
	public:
		void ConfigureTransfer(uint16_t transferBlockSize,
			uint16_t dmaBoundary)
		{
			// Precedence: (dmaBoundary << 12) binds before | — explicit
			// parens for clarity so future readers don't "fix" this.
			value = transferBlockSize | (dmaBoundary << 12);
		}

		static const uint16_t kDmaBoundary4K = 0;
		static const uint16_t kDmaBoundary8K = 1;
		static const uint16_t kDmaBoundary16K = 2;
		static const uint16_t kDmaBoundary32K = 3;
		static const uint16_t kDmaBoundary64K = 4;
		static const uint16_t kDmaBoundary128K = 5;
		static const uint16_t kDmaBoundary256K = 6;
		static const uint16_t kDmaBoundary512K = 7;

	private:
		volatile uint16_t value;
} __attribute__((packed));


// ============================================================================
// Register map (unchanged)
// ============================================================================

struct registers {
	volatile uint32_t system_address;
	BlockSize block_size;
	volatile uint16_t block_count;
	volatile uint32_t argument;
	volatile uint16_t transfer_mode;
	Command command;

	volatile uint32_t response[4];
	volatile uint32_t buffer_data_port;

	PresentState		present_state;
	HostControl			host_control;
	PowerControl		power_control;
	volatile uint8_t	block_gap_control;
	volatile uint8_t	wakeup_control;
	ClockControl		clock_control;
	TimeoutControl		timeout_control;
	SoftwareReset		software_reset;

	volatile uint32_t interrupt_status;
	volatile uint32_t interrupt_status_enable;
	volatile uint32_t interrupt_signal_enable;
	volatile uint16_t auto_cmd12_error_status;

	volatile uint16_t host_control_2;

	Capabilities capabilities;
	volatile uint64_t max_current_capabilities;

	volatile uint16_t force_event_acmd_status;
	volatile uint16_t force_event_error_status;

	volatile uint8_t adma_error_status;
	volatile uint8_t padding[3];
	volatile uint64_t adma_system_address;

	volatile uint64_t preset_value[2];
	volatile uint32_t padding1 :32;
	volatile uint16_t uhs2_preset_value;
	volatile uint16_t padding2 :16;

	volatile uint64_t adma3_id_address;

	volatile uint16_t uhs2_block_size;
	volatile uint16_t padding3 :16;
	volatile uint32_t uhs2_block_count;
	volatile uint16_t uhs2_transfer_mode;
	volatile uint16_t uhs2_command;
	volatile uint8_t uhs2_msg_select;
	volatile uint32_t uhs2_msg;
	volatile uint16_t uhs2_device_interrupt_status;
	volatile uint8_t uhs2_device_select;
	volatile uint8_t uhs2_device_int_code;
	volatile uint16_t uhs2_software_reset;
	volatile uint16_t uhs2_timer_control;
	volatile uint32_t uhs2_error_interrupt_status;
	volatile uint32_t uhs2_error_interrupt_status_enable;
	volatile uint32_t uhs2_error_interrupt_signal_enable;
	volatile uint8_t padding5[16];

	volatile uint16_t uhs2_settings_pointer;
	volatile uint16_t uhs2_host_capabilities_pointer;
	volatile uint16_t uhs2_test_pointer;
	volatile uint16_t embedded_control_pointer;
	volatile uint16_t vendor_specific_pointer;
	volatile uint16_t reserved_specific_pointer;
	volatile uint16_t padding6[16];

	volatile uint16_t slot_interrupt_status;
	HostControllerVersion host_controller_version;
} __attribute__((packed));


typedef void* sdhci_mmc_bus;


struct sdhci_crs {
	uint8	irq;
	uint32	addr_bas;
	uint32	addr_len;
};


// ============================================================================
// Extern declarations
// ============================================================================

extern float supports_device_acpi(device_node* parent);
extern float supports_device_pci(device_node* parent);

extern status_t register_child_devices_acpi(void* cookie);
extern status_t register_child_devices_pci(void* cookie);

extern status_t init_device_pci(device_node* node, SdhciDevice* context);
extern void uninit_device_pci(SdhciDevice* context, device_node* pciParent);

extern status_t init_bus_acpi(device_node* node, void** bus_cookie);
extern status_t init_bus_pci(device_node* node, void** bus_cookie);

extern void uninit_bus(void* bus_cookie);
extern void bus_removed(void* bus_cookie);

status_t set_clock(void* controller, uint32 kilohertz);
status_t execute_command(void* controller, uint8 command,
	uint32 argument, uint32* response);
status_t do_io(void* controller, uint8 command,
	IOOperation* operation, bool offsetAsSectors);
void set_scan_semaphore(void* controller, sem_id sem);
void set_bus_width(void* controller, int width);
void set_card_type(void* controller, card_type type);
void terminate_bus(void* controller);
void restore_after_reset(void* controller);
void emmc_hardware_reset(void* controller);
status_t read_ext_csd(void* controller, uint16_t rca, uint8_t* buffer);
status_t do_io_adma2(void* controller, uint8_t command, uint32_t argument,
	uint16_t transfer_mode, mmc_adma2_descriptor* descriptor_table,
	uint32_t entry_count);

extern mmc_bus_interface gSDHCIACPIDeviceModule;
extern mmc_bus_interface gSDHCIPCIDeviceModule;

extern device_manager_info* gDeviceManager;

#endif /*_SDHCI_H*/
