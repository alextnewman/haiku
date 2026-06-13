/*
 * Copyright 2026, Haiku, Inc. All rights reserved.
 * Distributed under the terms of the MIT License.
 */

//! Scan-code decoder for translated set-1 format.
// Maps PS/2 set-1 scan codes to Haiku keycodes using the standard US
// keymap mapping (from US-International.keymap).


#include "Decoder.h"

#include <KernelExport.h>
#include <stdio.h>
#include <string.h>


//! Response-collision tracking: one bit per colliding code.
static uint8 sCollisionTracking[128];


//! Set-1 scan code to Haiku keycode mapping table.
// Indexed by set-1 make code (0x00–0x7F). Values are the Haiku keycodes
// as defined in the US-International.keymap source file.
static const uint32 kSet1ToHaikuKeycode[128] = {
	// 0x00–0x0F
	0x00,	// 0x00: unused
	0x01,	// 0x01: Esc
	0x02,	// 0x02: F1
	0x03,	// 0x03: F2
	0x04,	// 0x04: F3
	0x05,	// 0x05: F4
	0x06,	// 0x06: F5
	0x07,	// 0x07: F6
	0x08,	// 0x08: F7
	0x09,	// 0x09: F8
	0x0a,	// 0x0a: F9
	0x0b,	// 0x0b: F10
	0x0c,	// 0x0c: F11
	0x0d,	// 0x0d: F12
	0x0e,	// 0x0e: PrintScreen
	0x0f,	// 0x0f: ScrollLock

	// 0x10–0x1F
	0x10,	// 0x10: Pause (also E1 sequence)
	0x11,	// 0x11: ` (backtick)
	0x12,	// 0x12: 1
	0x13,	// 0x13: 2
	0x14,	// 0x14: 3
	0x15,	// 0x15: 4
	0x16,	// 0x16: 5
	0x17,	// 0x17: 6
	0x18,	// 0x18: 7
	0x19,	// 0x19: 8
	0x1a,	// 0x1a: 9
	0x1b,	// 0x1b: 0
	0x1c,	// 0x1c: -
	0x1d,	// 0x1d: =
	0x3c,	// 0x1e: Backspace
	0x1f,	// 0x1f: Insert

	// 0x20–0x2F
	0x20,	// 0x20: Home
	0x21,	// 0x21: Page Up
	0x26,	// 0x26: Tab
	0x27,	// 0x27: Q
	0x28,	// 0x28: W
	0x29,	// 0x29: E
	0x2a,	// 0x2a: R
	0x2b,	// 0x2b: T
	0x2c,	// 0x2c: Y
	0x2d,	// 0x2d: U
	0x2e,	// 0x2e: I
	0x2f,	// 0x2f: O
	0x30,	// 0x30: P
	0x31,	// 0x31: [
	0x32,	// 0x32: ]
	0x33,	// 0x33: backslash

	// 0x30–0x3F (continued from above, 0x30-0x3f)
	0x34,	// 0x34: Delete
	0x35,	// 0x35: End
	0x36,	// 0x36: Page Down
	0x3b,	// 0x3b: Caps Lock
	0x3c,	// 0x3c: A
	0x3d,	// 0x3d: S
	0x3e,	// 0x3e: D
	0x3f,	// 0x3f: F

	// 0x40–0x4F
	0x40,	// 0x40: G
	0x41,	// 0x41: H
	0x42,	// 0x42: J
	0x43,	// 0x43: K
	0x44,	// 0x44: L
	0x45,	// 0x45: ;
	0x46,	// 0x46: '
	0x47,	// 0x47: Enter
	0x48,	// 0x48: Keypad 4
	0x49,	// 0x49: Keypad 5
	0x4a,	// 0x4a: Keypad 6
	0x4b,	// 0x4b: L-Shift
	0x69,	// 0x69: \ (second backslash, right of L-Shift)
	0x4c,	// 0x4c: Z
	0x4d,	// 0x4d: X
	0x4e,	// 0x4e: C

	// 0x50–0x5F
	0x4f,	// 0x4f: V
	0x50,	// 0x50: B
	0x51,	// 0x51: N
	0x52,	// 0x52: M
	0x53,	// 0x53: ,
	0x54,	// 0x54: .
	0x55,	// 0x55: /
	0x56,	// 0x56: R-Shift
	0x57,	// 0x57: Up (arrow)
	0x58,	// 0x58: Keypad 1
	0x59,	// 0x59: Keypad 2
	0x5a,	// 0x5a: Keypad 3
	0x5b,	// 0x5b: Keypad Enter
	0x5c,	// 0x5c: L-Ctrl
	0x5d,	// 0x5d: L-Cmd
	0x5e,	// 0x5e: Space
	0x5f,	// 0x5f: R-Cmd / R-Alt

	// 0x60–0x7F
	0x60,	// 0x60: R-Ctrl
	0x61,	// 0x61: Left (arrow)
	0x62,	// 0x62: Down (arrow)
	0x63,	// 0x63: Right (arrow)
	0x64,	// 0x64: Keypad 0
	0x65,	// 0x65: Keypad .
	0x00,	// 0x66: LOption (not in set-1 main layout)
	0x67,	// 0x67: ROption (not in set-1 main layout)
	0x68,	// 0x68: Menu
	0x00,	// 0x69: \ (already mapped above)
	0x00,	// 0x6a: Keypad =
	0x00,	// 0x6b–0x7f: unused / Japanese keys
	0x00,	// 0x6b
	0x00,	// 0x6c
	0x00,	// 0x6d
	0x00,	// 0x6e
	0x00,	// 0x6f
	0x00,	// 0x70
	0x00,	// 0x71
	0x00,	// 0x72
	0x00,	// 0x73
	0x00,	// 0x74
	0x00,	// 0x75
	0x00,	// 0x76
	0x00,	// 0x77
	0x00,	// 0x78
	0x00,	// 0x79
	0x00,	// 0x7a
	0x00,	// 0x7b
	0x00,	// 0x7c
	0x00,	// 0x7d
	0x00,	// 0x7e
	0x00,	// 0x7f
};


//! Extended key (E0 prefix) to Haiku keycode mapping.
// Indexed by the E0-prefixed make code (0x00–0x7F).
static const uint32 kExtendedKeycodes[128] = {
	// E0 0x00–0x1C
	0x00,	// 0x00
	0x00,	// 0x01
	0x00,	// 0x02
	0x00,	// 0x03
	0x00,	// 0x04
	0x00,	// 0x05
	0x00,	// 0x06
	0x00,	// 0x07
	0x00,	// 0x08
	0x00,	// 0x09
	0x00,	// 0x0a
	0x00,	// 0x0b
	0x00,	// 0x0c
	0x00,	// 0x0d
	0x00,	// 0x0e
	0x00,	// 0x0f
	0x00,	// 0x10
	0x00,	// 0x11
	0x00,	// 0x12
	0x00,	// 0x13
	0x00,	// 0x14
	0x00,	// 0x15
	0x00,	// 0x16
	0x00,	// 0x17
	0x00,	// 0x18
	0x00,	// 0x19
	0x00,	// 0x1a
	0x00,	// 0x1b
	0x5b,	// 0x1c: Keypad Enter (E0)

	// E0 0x1D–0x3F
	0x60,	// 0x1d: R-Ctrl (E0)
	0x00,	// 0x1e
	0x00,	// 0x1f
	0x00,	// 0x20
	0x00,	// 0x21
	0x00,	// 0x22
	0x00,	// 0x23
	0x00,	// 0x24
	0x00,	// 0x25
	0x00,	// 0x26
	0x00,	// 0x27
	0x00,	// 0x28
	0x00,	// 0x29
	0x00,	// 0x2a
	0x00,	// 0x2b
	0x00,	// 0x2c
	0x00,	// 0x2d
	0x00,	// 0x2e
	0x00,	// 0x2f
	0x69,	// 0x33: \ (E0, same as non-extended)
	0x00,	// 0x34
	0x00,	// 0x35
	0x5f,	// 0x38: R-Alt (E0, maps to same as R-Cmd)
	0x00,	// 0x39
	0x00,	// 0x3a
	0x00,	// 0x3b
	0x00,	// 0x3c
	0x00,	// 0x3d

	// E0 0x47–0x5C (arrow keys and navigation)
	0x20,	// 0x47: Home (E0)
	0x57,	// 0x48: Up (E0)
	0x21,	// 0x49: Page Up (E0)
	0x00,	// 0x4a
	0x61,	// 0x4b: Left (E0)
	0x00,	// 0x4c
	0x63,	// 0x4d: Right (E0)
	0x00,	// 0x4e
	0x35,	// 0x4f: End (E0)
	0x62,	// 0x50: Down (E0)
	0x36,	// 0x51: Page Down (E0)
	0x1f,	// 0x52: Insert (E0)
	0x34,	// 0x53: Delete (E0)
	0x5d,	// 0x5b: Left Meta/Search (Chromebook search key, E0)
	0x67,	// 0x5c: Right Meta (E0)
};


void
decoder_reset(driver_cookie* cookie)
{
	cookie->fDecodeMode = kDecodeModeNormal;
	cookie->fReleasePending = false;
	memset(sCollisionTracking, 0, sizeof(sCollisionTracking));
}


static inline bool
_is_colliding_code(uint8 code)
{
	static const uint8 kCollidingCodes[] = { 0xAA, 0xFA, 0xFC, 0xFE, 0xFF };

	for (size_t i = 0; i < B_COUNT_OF(kCollidingCodes); i++) {
		if (code == kCollidingCodes[i])
			return true;
	}
	return false;
}


static inline bool
_is_release_collision_code(uint8 code)
{
	static const uint8 kReleaseCollisionCodes[] = { 0xAA, 0xF1, 0xF2 };

	for (size_t i = 0; i < B_COUNT_OF(kReleaseCollisionCodes); i++) {
		if (code == kReleaseCollisionCodes[i])
			return true;
	}
	return false;
}


status_t
decoder_process_byte(driver_cookie* cookie, uint8 byte, bool hasError)
{
	CALLED();

	// If decoder is disabled (e.g., during initialization or after reset),
	// drop all bytes except those needed for command transactions.
	if (!cookie->fDecoderEnabled)
		return B_OK;

	// Handle response-collision disambiguation: if the byte's low 7 bits
	// match a colliding code, update tracking based on whether it's a make
	// or break.
	if (_is_colliding_code(byte & 0x7F)) {
		if ((byte & 0x80) != 0) {
			// Break: clear the tracking bit
			sCollisionTracking[byte & 0x7F] = 0;
		} else {
			// Make: set the tracking bit
			sCollisionTracking[byte & 0x7F] = 1;
		}
	}

	raw_key_info keyInfo;
	keyInfo.timestamp = system_time();
	keyInfo.is_keydown = true;

	switch (cookie->fDecodeMode) {
		case kDecodeModeNormal:
		{
			uint8 code = byte;

			// Check for protocol bytes that might be confused with key codes.
			// Spontaneous reset: 0xAA outside of a reset transaction.
			if (code == kRespSelfTestPassed) {
				TRACE("spontaneous reset detected\n");
				cookie->fDecoderEnabled = false;
				return B_OK;
			}

			// Stray ACK/Resend: ignore outside command transactions.
			if (code == kRespAck || code == kRespResend) {
				TRACE("stray ACK/Resend ignored\n");
				return B_OK;
			}

			// Error byte: 0xFC or 0xFF.
			if (code == kRespError || code == 0xFF) {
				TRACE("error byte 0x%02x ignored\n", code);
				return B_OK;
			}

			// E0 prefix: start extended key sequence.
			if (code == 0xE0) {
				cookie->fDecodeMode = kDecodeModeExtended1;
				return B_OK;
			}

			// E1 prefix: long sequence (Pause/Break).
			if (code == 0xE1) {
				cookie->fDecodeMode = kDecodeModeExtended2;
				return B_OK;
			}

			// F0 prefix: break prefix for set 2/3. In translated mode,
			// this shouldn't normally appear, but tolerate it.
			if (code == 0xF0) {
				cookie->fReleasePending = true;
				return B_OK;
			}

			// Determine if this is a release (break) code.
			// In set-1, release = make | 0x80.
			bool isRelease = (code & 0x80) != 0;
			code &= 0x7F;

			// For release-collision codes, only treat as release if we've
			// seen a corresponding make recently.
			if (isRelease && _is_release_collision_code(code)) {
				if (sCollisionTracking[code] == 0) {
					// No make was seen; treat as protocol byte, not key.
					TRACE("release collision: treating 0x%02x as protocol\n",
						byte);
					return B_OK;
				}
			}

			// Look up the Haiku keycode from the set-1 scan code.
			uint32 keycode = 0;
			if (code < B_COUNT_OF(kSet1ToHaikuKeycode))
				keycode = kSet1ToHaikuKeycode[code];

			if (keycode == 0) {
				TRACE("unmapped scan code 0x%02x\n", byte);
				return B_OK;
			}

			keyInfo.keycode = keycode;
			keyInfo.is_keydown = !isRelease;

			// Queue the key event.
			int32 nextTail = (cookie->fKeyRingTail + 1) % cookie->fKeyRingSize;
			if (nextTail != cookie->fKeyRingHead) {
				cookie->fKeyRing[cookie->fKeyRingTail] = keyInfo;
				cookie->fKeyRingTail = nextTail;
				TRACE("key event: keycode=0x%02x down=%d\n", keycode,
					keyInfo.is_keydown);
			} else {
				TRACE("key ring full, dropping event\n");
			}

			// Signal waiting threads.
			cookie->fEventCV.NotifyOne();

			return B_OK;
		}

		case kDecodeModeExtended1:
		{
			// E0 prefix received; next byte is the extended key code.
			uint8 code = byte;
			bool isRelease = (code & 0x80) != 0;
			code &= 0x7F;

			// Look up extended keycode.
			uint32 keycode = 0;
			if (code < B_COUNT_OF(kExtendedKeycodes))
				keycode = kExtendedKeycodes[code];

			if (keycode == 0) {
				TRACE("unmapped extended scan code E0 0x%02x\n", byte);
				cookie->fDecodeMode = kDecodeModeNormal;
				return B_OK;
			}

			raw_key_info keyInfo;
			keyInfo.timestamp = system_time();
			keyInfo.keycode = keycode;
			keyInfo.is_keydown = !isRelease;

			int32 nextTail = (cookie->fKeyRingTail + 1) % cookie->fKeyRingSize;
			if (nextTail != cookie->fKeyRingHead) {
				cookie->fKeyRing[cookie->fKeyRingTail] = keyInfo;
				cookie->fKeyRingTail = nextTail;
				TRACE("extended key: keycode=0x%02x down=%d\n", keycode,
					keyInfo.is_keydown);
			}

			cookie->fEventCV.NotifyOne();
			cookie->fDecodeMode = kDecodeModeNormal;
			return B_OK;
		}

		case kDecodeModeExtended2:
		{
			// E1 prefix received; this is the Pause/Break long sequence.
			// E1 0x1D 0x45 ... — emit Pause on the sequence completion.
			if (byte == 0x1D) {
				// First byte of the sequence; expect 0x45 next.
				return B_OK;
			}

			if (byte == 0x45) {
				// Second byte: emit Pause (make).
				raw_key_info keyInfo;
				keyInfo.timestamp = system_time();
				keyInfo.keycode = 0x10;	// Pause/Break
				keyInfo.is_keydown = true;

				int32 nextTail = (cookie->fKeyRingTail + 1)
					% cookie->fKeyRingSize;
				if (nextTail != cookie->fKeyRingHead) {
					cookie->fKeyRing[cookie->fKeyRingTail] = keyInfo;
					cookie->fKeyRingTail = nextTail;
					TRACE("Pause/Break key event\n");
				}

				cookie->fEventCV.NotifyOne();
			}

			cookie->fDecodeMode = kDecodeModeNormal;
			return B_OK;
		}

		default:
			return B_ERROR;
	}
}


//! Dispatch a received byte to the appropriate handler.
void
cros_ec_isr_dispatch(driver_cookie* cookie, uint8 byte, bool hasError)
{
	CALLED();

	// Check if we're in a command transaction — route to command state machine.
	if (cookie->fCmdPhase != kCmdPhaseIdle) {
		TRACE("dispatching 0x%02x to command SM (phase=%d)\n", byte,
			cookie->fCmdPhase);
		// Command state machine handles this in Driver.cpp
		return;
	}

	// Normal mode: dispatch to decoder.
	if (!hasError)
		decoder_process_byte(cookie, byte, false);
	else
		TRACE("byte 0x%02x received with error flags\n", byte);
}

