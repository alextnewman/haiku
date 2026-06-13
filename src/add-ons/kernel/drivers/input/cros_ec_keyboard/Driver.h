/*
 * Copyright 2026, Haiku, Inc. All rights reserved.
 * Distributed under the terms of the MIT License.
 */

//! Cros-EC keyboard controller driver for Chromebook 2 (WINKY).
// Implements the 8042-class interface emulated by the ChromeOS Embedded Controller.


#ifndef CROS_EC_KEYBOARD_DRIVER_H
#define CROS_EC_KEYBOARD_DRIVER_H


#include <ACPI.h>
#include <arch/x86/arch_cpuasm.h>
#include <condition_variable.h>
#include <keyboard_mouse_driver.h>
#include <lock.h>


// Debug tracing macros (patterned after hyperv_hid).
//#define TRACE_CROS_EC_KBD
#ifdef TRACE_CROS_EC_KBD
#	define TRACE(x...)	dprintf("cros_ec_keyboard: " x)
#else
#	define TRACE(x...)
#endif
#define TRACE_ALWAYS(x...)	dprintf("cros_ec_keyboard: " x)
#define ERROR(x...)			dprintf("cros_ec_keyboard: " x)
#define CALLED(x...)		TRACE("CALLED %s\n", __PRETTY_FUNCTION__)


#define CROS_EC_KBD_DRIVER_NAME "drivers/input/cros_ec_keyboard/driver_v1"
#define CROS_EC_KBD_DEVICE_NAME "drivers/input/cros_ec_keyboard/device_v1"

//! ChromeOS EC Command Device HID (from coreboot's cros_ec.asl).
#define ACPI_NAME_CROS_EC_KBD	"GOOG0004"
//! PS/2 Keyboard compatible IDs (fallback CIDs).
#define ACPI_NAME_PNP0303		"PNP0303"
#define ACPI_NAME_PNP030B		"PNP030B"


//! Timing constants from the WINKY keyboard controller spec.
static const uint32 kPollGranularity		= 50;
static const uint32 kTimeoutController		= 500000;
static const uint32 kDrainLimit				= 16;
static const uint32 kSelfTestRetries		= 5;
static const uint32 kConfigStableReads		= 10;
static const uint32 kDevAckTimeout			= 200000;
static const uint32 kDevRespTimeout			= 500000;
static const uint32 kDevResetAckTimeout		= 1000000;
static const uint32 kDevResetBatTimeout		= 4000000;


//! Controller status register bits (read from port 0x64).
enum {
	kStatusOutputBufferFull		= 0x01,
	kStatusInputBufferFull		= 0x02,
	kStatusSystemFlag			= 0x04,
	kStatusCommandData			= 0x08,
	kStatusNotInhibited			= 0x10,
	kStatusAuxiliaryData		= 0x20,
	kStatusTimeout				= 0x40,
	kStatusParity				= 0x80
};


//! Controller configuration byte bits.
enum {
	kConfigKeyboardIntEnable	= 0x01,
	kConfigAuxIntEnable			= 0x02,
	kConfigSystemFlag			= 0x04,
	kConfigIgnoreInhibit		= 0x08,
	kConfigKeyboardPortDisable	= 0x10,
	kConfigAuxPortDisable		= 0x20,
	kConfigTranslationEnable	= 0x40,
	kConfigReserved				= 0x80
};


//! Controller commands (write to port 0x64).
enum {
	kCmdReadConfig			= 0x20,
	kCmdWriteConfig			= 0x60,
	kCmdControllerSelfTest	= 0xAA,
	kCmdKeyboardInterfaceTest = 0xAB,
	kCmdDisableKeyboardPort	= 0xAD,
	kCmdEnableKeyboardPort	= 0xAE,
	kCmdDisableAuxPort		= 0xA7,
	kCmdEnableAuxPort		= 0xA8,
	kCmdAuxInterfaceTest	= 0xA9,
	kCmdWriteToAux			= 0xD4
};


//! Device commands (write to port 0x60 while keyboard port is selected).
enum {
	kCmdSetIndicators		= 0xED,
	kCmdGetSetScanCode		= 0xF0,
	kCmdIdentify			= 0xF2,
	kCmdSetAutoRepeat		= 0xF3,
	kCmdEnableScanning		= 0xF4,
	kCmdDisableScanning		= 0xF5,
	kCmdSetDefaults			= 0xF6,
	kCmdResend				= 0xFE,
	kCmdReset				= 0xFF
};


//! Device response bytes.
enum {
	kRespAck				= 0xFA,
	kRespResend				= 0xFE,
	kRespError				= 0xFC,
	kRespSelfTestPassed		= 0xAA,
	kRespSelfTestFailed		= 0xFC
};


//! Decoder state modes.
enum {
	kDecodeModeNormal,
	kDecodeModeExtended1,	// after E0 prefix
	kDecodeModeExtended2	// after E1 long sequence
};


//! Command state machine phases.
enum {
	kCmdPhaseIdle,
	kCmdPhaseWaitingAck,
	kCmdPhaseWaitingParams,
	kCmdPhaseWaitingResponse
};


//! Driver per-device cookie.
struct driver_cookie {
	device_node*					fNode;
	acpi_device_module_info*		fACPI;
	acpi_device						fDevice;

	// Port I/O addresses (resolved from ACPI _CRS).
	uint16							fDataPort;
	uint16							fCmdPort;

	// Controller state
	uint8							fConfigByte;
	bool							fTranslatedMode;

	// Decoder state
	bool							fDecoderEnabled;
	int32							fDecodeMode;
	bool							fReleasePending;

	// Command state machine
	int32							fCmdPhase;
	uint8							fCmdOpcode;
	uint8							fCmdParamIndex;
	uint8							fCmdParamCount;
	uint8							fCmdResponseIndex;
	uint8							fCmdResponseCount;
	uint8*							fCmdResponseBuffer;

	// Key event queue (ring buffer)
	int32							fKeyRingSize;
	raw_key_info*					fKeyRing;
	int32							fKeyRingHead;
	int32							fKeyRingTail;

	// Synchronization
	mutex							fLock;
	ConditionVariable				fEventCV;

	// Interrupt state
	uint8							fIRQNumber;
	int32							fIRQFlags;
	bool							fInterruptInstalled;

	// Device state
	bool							fScanningEnabled;
};


// Port I/O primitives (using in8/out8 from arch_cpuasm.h).
static inline uint8
cros_ec_read_status(driver_cookie* cookie)
{
	return in8(cookie->fCmdPort);
}


static inline uint8
cros_ec_read_data(driver_cookie* cookie)
{
	return in8(cookie->fDataPort);
}


static inline void
cros_ec_write_command(driver_cookie* cookie, uint8 command)
{
	out8(command, cookie->fCmdPort);
}


static inline void
cros_ec_write_data(driver_cookie* cookie, uint8 data)
{
	out8(data, cookie->fDataPort);
}


//! Wait until the controller is writable (IBF clear).
status_t cros_ec_wait_writable(driver_cookie* cookie, uint32 timeoutUs);


//! Wait until the controller has data ready (OBF set).
status_t cros_ec_wait_readable(driver_cookie* cookie, uint32 timeoutUs);


//! Drain all pending bytes from the output buffer.
status_t cros_ec_drain(driver_cookie* cookie);


//! Issue a synchronous controller command.
status_t cros_ec_controller_command(driver_cookie* cookie,
	uint8 opcode, const uint8* params, size_t paramCount,
	uint8* response, size_t responseCount);


//! Send a byte to the keyboard device and wait for ACK/Resend.
status_t cros_ec_send_device_byte(driver_cookie* cookie, uint8 byte,
	uint32 ackTimeout);


//! Send a complete device command with parameters and collect responses.
status_t cros_ec_device_command(driver_cookie* cookie,
	uint8 opcode, const uint8* params, size_t paramCount,
	uint8* response, size_t responseCount, uint32 ackTimeout,
	uint32 respTimeout);


//! ISR dispatch — routes a received byte to the command SM or decoder.
void cros_ec_isr_dispatch(driver_cookie* cookie, uint8 byte, bool hasError);


#endif	// CROS_EC_KEYBOARD_DRIVER_H

