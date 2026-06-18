/*
 * Copyright 2026, Haiku, Inc. All rights reserved.
 * Distributed under the terms of the MIT License.
 */

//! ChromeOS EC keyboard driver -- ACPI-bound interrupt helper for the 8042-class
//! interface emulated by the ChromeOS Embedded Controller (WINKY / Chromebook 2).
//
// The EC presents a standard i8042 controller at ports 0x60/0x64 with an
// attached PS/2 keyboard device.  Scan codes are delivered in translated set-1
// format, identical to what the legacy PS/2 bus manager expects.  The only
// Chromebook-specific quirk is that the keyboard interrupt is routed through a
// GPIO to a dedicated GSI (vector 53 on WINKY) instead of legacy IRQ 1.
//
// This driver binds to the ACPI keyboard device (HID GOOG000A), reads the GSI
// from _CRS, installs an ISR on that vector, and reuses the PS/2 set-1 decode
// path (ATKeycodeMap) to produce raw_key_info events.


#ifndef CROS_EC_KEYBOARD_DRIVER_H
#define CROS_EC_KEYBOARD_DRIVER_H


#include <ACPI.h>
#include <OS.h>
#include <arch/x86/arch_cpuasm.h>
#include <condition_variable.h>
#include <keyboard_mouse_driver.h>
#include <lock.h>


// Debug tracing (disabled by default, enable for bring-up).
//#define TRACE_CROS_EC_KBD
#ifdef TRACE_CROS_EC_KBD
#	define TRACE(x...)	dprintf("cros_ec_kbd: " x)
#else
#	define TRACE(x...)
#endif


//	#pragma mark -- constants


#define CROS_EC_KBD_DRIVER_NAME	"drivers/input/cros_ec_keyboard/driver_v1"
#define CROS_EC_KBD_DEVICE_NAME	"drivers/input/cros_ec_keyboard/device_v1"

//! ACPI Hardware ID for the ChromeOS EC keyboard device (PS2K in coreboot DSDT).
#define ACPI_HID_CROS_EC_KBD	"GOOG000A"

//! Compatible IDs (from _CID package in DSDT).
#define ACPI_CID_PNP0303		"PNP0303"
#define ACPI_CID_PNP030B		"PNP030B"


//! 8042 controller port addresses (standard, confirmed by _CRS).
static const uint16 kDataPort			= 0x60;
static const uint16 kCmdPort			= 0x64;

//! Controller status register bits (read 0x64).
enum {
	kStatusOutputBufferFull		= 0x01,
	kStatusInputBufferFull		= 0x02,
	kStatusAuxiliaryData		= 0x20,
};

//! Controller configuration byte bits.
enum {
	kConfigKeyboardIntEnable	= 0x01,
	kConfigKeyboardPortDisable	= 0x10,
	kConfigTranslationEnable	= 0x40,
};

//! Controller commands (write 0x64).
enum {
	kCtrlReadConfig			= 0x20,
	kCtrlWriteConfig			= 0x60,
	kCtrlSelfTest			= 0xAA,
};

//! Device opcodes (write 0x60).
enum {
	kDevSetIndicators		= 0xED,
	kDevGetSetScanCode		= 0xF0,
	kDevIdentify			= 0xF2,
	kDevSetAutoRepeat		= 0xF3,
	kDevEnableScanning		= 0xF4,
	kDevDisableScanning		= 0xF5,
	kDevReset				= 0xFF,
};

//! Device response bytes.
enum {
	kRespAck				= 0xFA,
	kRespResend			= 0xFE,
	kRespSelfTestPassed		= 0xAA,
};

//! E0 / E1 extended prefixes (from PS/2 ps2_defs.h).
static const uint8 kExtendedKey0		= 0xE0;
static const uint8 kExtendedKey1		= 0xE1;
static const uint8 kPauseKey			= 0x15;	// Pause/Break make code

//! Timing constants (from WINKY spec, generous for EC firmware).
static const bigtime_t kPollDelayUs		= 50;
static const bigtime_t kTimeoutCtrl		= 500000;	// 500 ms
static const bigtime_t kTimeoutDevAck	= 200000;	// 200 ms
static const bigtime_t kTimeoutDevResp	= 500000;	// 500 ms
static const bigtime_t kTimeoutResetAck	= 1000000;	// 1 s
static const bigtime_t kTimeoutResetBat	= 4000000;	// 4 s
static const uint32 kDrainLimit		= 16;
static const uint32 kSelfTestRetries	= 5;

//! Ring buffer size (power of 2).
static const int32 kKeyRingSize		= 64;


//	#pragma mark -- driver cookie


struct driver_cookie {
	device_node*				fNode;
	acpi_device_module_info*	fACPI;
	acpi_device					fDevice;

	uint8						fIRQ;
	uint32					fIRQFlags;

	// Controller state
	uint8						fConfigByte;

	// Decoder state (ISR-only, no locking needed).
	bool						fExtended0;
	bool						fExtended1;
	uint8						fPauseSeqIndex;

	// Key event ring buffer (protected by fLock).
	raw_key_info*				fKeyRing;
	int32						fKeyRingHead;
	int32						fKeyRingTail;

	mutex						fLock;
	ConditionVariable			fEventCV;

	// Keyboard state (for ioctl handlers).
	uint32					fRepeatRate;		// ms per repeat
	bigtime_t					fRepeatDelay;		// initial delay in µs

	bool						fScanningEnabled;
};


//	#pragma mark -- inline I/O primitives


static inline uint8
kbc_read_status(driver_cookie* d)
{
	return in8(kCmdPort);
}


static inline uint8
kbc_read_data(driver_cookie* d)
{
	return in8(kDataPort);
}


static inline void
kbc_write_command(driver_cookie* d, uint8 cmd)
{
	out8(cmd, kCmdPort);
}


static inline void
kbc_write_data(driver_cookie* d, uint8 data)
{
	out8(data, kDataPort);
}


//	#pragma mark -- function declarations


//! Controller: wait until IBF clear (writable).
static inline status_t kbc_wait_writable(driver_cookie* d);

//! Controller: wait until OBF set (readable).
static inline status_t kbc_wait_readable(driver_cookie* d);

//! Controller: drain output buffer.
static inline status_t kbc_drain(driver_cookie* d);

//! Synchronous controller command (write cmd to 0x64, optional params/response
//! via 0x60).
static inline status_t kbc_command(driver_cookie* d, uint8 cmd,
	const uint8* params, size_t paramCount, uint8* response,
	size_t responseCount);

//! Send a byte to the keyboard device with ACK/Resend retry.
static inline status_t kbc_dev_byte(driver_cookie* d, uint8 byte,
	bigtime_t ackTimeout);

//! Decode a scan code byte (set-1 translated, E0/E1 prefixes) and enqueue a
//! raw_key_info event. Reuses PS/2 ATKeycodeMap.
void cros_ec_decode_byte(driver_cookie* d, uint8 byte);


//	#pragma mark -- inline implementations


status_t
kbc_wait_writable(driver_cookie* d)
{
	bigtime_t start = system_time();
	while (system_time() - start < kTimeoutCtrl) {
		if ((kbc_read_status(d) & kStatusInputBufferFull) == 0)
			return B_OK;
		snooze(kPollDelayUs);
	}
	return B_TIMED_OUT;
}


status_t
kbc_wait_readable(driver_cookie* d)
{
	bigtime_t start = system_time();
	while (system_time() - start < kTimeoutCtrl) {
		if (kbc_read_status(d) & kStatusOutputBufferFull)
			return B_OK;
		snooze(kPollDelayUs);
	}
	return B_TIMED_OUT;
}


status_t
kbc_drain(driver_cookie* d)
{
	for (uint32 i = 0; i < kDrainLimit; i++) {
		if ((kbc_read_status(d) & kStatusOutputBufferFull) == 0)
			return B_OK;
		kbc_read_data(d);
		snooze(kPollDelayUs);
	}
	return B_IO_ERROR;
}


status_t
kbc_command(driver_cookie* d, uint8 cmd, const uint8* params,
	size_t paramCount, uint8* response, size_t responseCount)
{
	status_t status;

	status = kbc_wait_writable(d);
	if (status != B_OK)
		return status;
	kbc_write_command(d, cmd);

	for (size_t i = 0; i < paramCount; i++) {
		status = kbc_wait_writable(d);
		if (status != B_OK)
			return status;
		kbc_write_data(d, params[i]);
	}

	for (size_t i = 0; i < responseCount; i++) {
		status = kbc_wait_readable(d);
		if (status != B_OK)
			return status;
		response[i] = kbc_read_data(d);
	}

	return B_OK;
}


status_t
kbc_dev_byte(driver_cookie* d, uint8 byte, bigtime_t ackTimeout)
{
	for (uint32 attempt = 0; attempt < 2; attempt++) {
		status_t status = kbc_wait_writable(d);
		if (status != B_OK)
			return status;
		kbc_write_data(d, byte);

		// Wait for ACK / Resend from the device.
		bigtime_t start = system_time();
		while (system_time() - start < ackTimeout) {
			if (kbc_read_status(d) & kStatusOutputBufferFull) {
				uint8 resp = kbc_read_data(d);
				if (resp == kRespAck)
					return B_OK;
				if (resp == kRespResend)
					break;	// retry this byte
				return B_IO_ERROR;
			}
			snooze(kPollDelayUs);
		}
	}
	return B_TIMED_OUT;
}


#endif	// CROS_EC_KEYBOARD_DRIVER_H
