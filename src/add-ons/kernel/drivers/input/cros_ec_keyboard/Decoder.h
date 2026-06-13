/*
 * Copyright 2026, Haiku, Inc. All rights reserved.
 * Distributed under the terms of the MIT License.
 */

//! Scan-code decoder for translated set-1 format.
// Handles make/break encoding, E0/E1 extended prefixes, and response-collision
// disambiguation per the WINKY keyboard controller spec (§11).


#ifndef CROS_EC_KEYBOARD_DECODER_H
#define CROS_EC_KEYBOARD_DECODER_H


#include "Driver.h"


//! Decode table size: 128 normal + 128 extended = 256 entries.
static const size_t kDecodeTableSize	= 256;

//! Normal key indices (0x00–0x7F).
static const int32 kNormalKeyShift		= 0;

//! Extended key indices (0x80–0xFF, high bit set).
static const int32 kExtendedKeyMask		= 0x80;


//! Response-collision codes that can be confused with protocol bytes.
// In translated set-1, certain make/break values coincide with device protocol
// bytes (ACK, Resend, self-test pass/fail). We track per-code whether a make
// was recently seen to disambiguate (§11.5).
static const uint8 kCollisionCodes[] = {
	0xAA,	// Self-test passed
	0xFA,	// Acknowledge
	0xFC,	// Error
	0xFE,	// Resend
	0xFF	// Overrun/error
};

//! Colliding codes where release form (code | 0x80) can match a protocol byte.
static const uint8 kReleaseCollisionCodes[] = {
	0xAA,	// Release of 0x2A → 0xAA (matches self-test pass)
	0xF1,	// Release of 0x71 → 0xF1 (language key, matches nothing but track it)
	0xF2	// Release of 0x72 → 0xF2 (language key, matches nothing but track it)
};


//! Initialize the decode table.
void decoder_init_table(uint32* table);


//! Reset decoder state.
void decoder_reset(driver_cookie* cookie);


//! Process a received byte and emit key events.
// Returns B_OK on success, B_ERROR on protocol error.
status_t decoder_process_byte(driver_cookie* cookie, uint8 byte, bool hasError);


#endif	// CROS_EC_KEYBOARD_DECODER_H

