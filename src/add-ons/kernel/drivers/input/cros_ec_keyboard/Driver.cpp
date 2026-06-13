/*
 * Copyright 2026, Haiku, Inc. All rights reserved.
 * Distributed under the terms of the MIT License.
 */

//! Cros-EC keyboard controller driver for Chromebook 2 (WINKY).
// Implements the 8042-class interface emulated by the ChromeOS Embedded
// Controller. See the WINKY keyboard controller spec for details.


#include "Driver.h"
#include "Decoder.h"

#include <ACPI.h>
#include <kernel/acpi.h>
#include <KernelExport.h>
#include <device_manager.h>
#include <new>
#include <stdio.h>
#include <string.h>

#include <arch/int.h>


#define CROS_EC_KBD_DRIVER_NAME "drivers/input/cros_ec_keyboard/driver_v1"
#define CROS_EC_KBD_DEVICE_NAME "drivers/input/cros_ec_keyboard/device_v1"

//! ChromeOS EC Command Device HID (from coreboot's cros_ec.asl).
#define ACPI_NAME_CROS_EC_KBD	"GOOG0004"
//! PS/2 Keyboard compatible IDs (fallback CIDs).
#define ACPI_NAME_PNP0303		"PNP0303"
#define ACPI_NAME_PNP030B		"PNP030B"

// ACPI constants not exposed by Haiku's kernel/acpi.h.
#define ACPI_ACTIVE_LOW			0x01
#define ACPI_ACTIVE_HIGH		0x00
#define ACPI_EDGE_SENSITIVE		0x01
#define ACPI_LEVEL_SENSITIVE	0x00

//! Context struct for ACPI _CRS resource walk.
struct acpi_crs {
	uint8 irqNumber;
	uint8 triggering;
	uint8 polarity;
	uint16 dataPort;	// Input buffer port (0x60 on standard PS/2)
	uint16 cmdPort;		// Status/command port (0x64 on standard PS/2)
};


static device_manager_info* sDeviceManager;
static acpi_module_info* sACPI;

//! Ring buffer size for key events (power of 2).
static const int32 kKeyRingSize = 64;


//! Wait until the controller is writable (IBF clear).
status_t
cros_ec_wait_writable(driver_cookie* cookie, uint32 timeoutUs)
{
	CALLED();

	bigtime_t start = system_time();
	while ((system_time() - start) * 1000 < timeoutUs) {
		if ((cros_ec_read_status(cookie) & kStatusInputBufferFull) == 0)
			return B_OK;
		snooze(kPollGranularity);
	}

	TRACE("wait_writable timed out\n");
	return B_TIMED_OUT;
}


//! Wait until the controller has data ready (OBF set).
status_t
cros_ec_wait_readable(driver_cookie* cookie, uint32 timeoutUs)
{
	CALLED();

	bigtime_t start = system_time();
	while ((system_time() - start) * 1000 < timeoutUs) {
		if (cros_ec_read_status(cookie) & kStatusOutputBufferFull)
			return B_OK;
		snooze(kPollGranularity);
	}

	TRACE("wait_readable timed out\n");
	return B_TIMED_OUT;
}


//! Drain all pending bytes from the output buffer.
status_t
cros_ec_drain(driver_cookie* cookie)
{
	CALLED();

	for (uint32 i = 0; i < kDrainLimit; i++) {
		if ((cros_ec_read_status(cookie) & kStatusOutputBufferFull) == 0)
			return B_OK;
		cros_ec_read_data(cookie);
		snooze(kPollGranularity);
	}

	TRACE("drain failed: buffer stuck full\n");
	return B_IO_ERROR;
}


//! Issue a synchronous controller command.
status_t
cros_ec_controller_command(driver_cookie* cookie, uint8 opcode,
	const uint8* params, size_t paramCount, uint8* response,
	size_t responseCount)
{
	CALLED();

	// Write command opcode.
	status_t status = cros_ec_wait_writable(cookie, kTimeoutController);
	if (status != B_OK)
		return status;
	cros_ec_write_command(cookie, opcode);

	// Write parameter bytes.
	for (size_t i = 0; i < paramCount; i++) {
		status = cros_ec_wait_writable(cookie, kTimeoutController);
		if (status != B_OK)
			return status;
		cros_ec_write_data(cookie, params[i]);
	}

	// Read response bytes.
	for (size_t i = 0; i < responseCount; i++) {
		status = cros_ec_wait_readable(cookie, kTimeoutController);
		if (status != B_OK)
			return status;
		response[i] = cros_ec_read_data(cookie);
	}

	return B_OK;
}


//! Send a byte to the keyboard device and wait for ACK/Resend.
status_t
cros_ec_send_device_byte(driver_cookie* cookie, uint8 byte, uint32 ackTimeout)
{
	CALLED();

	status_t status = cros_ec_wait_writable(cookie, kTimeoutController);
	if (status != B_OK)
		return status;
	cros_ec_write_data(cookie, byte);

	// Wait for ACK/Resend from the device.
	status = cros_ec_wait_readable(cookie, ackTimeout);
	if (status != B_OK)
		return status;

	uint8 response = cros_ec_read_data(cookie);
	if (response == kRespAck)
		return B_OK;
	if (response == kRespResend)
		return B_ERROR;	// Caller should retry

	TRACE("device returned 0x%02x instead of ACK\n", response);
	return B_IO_ERROR;
}


//! Send a complete device command with parameters and collect responses.
status_t
cros_ec_device_command(driver_cookie* cookie, uint8 opcode,
	const uint8* params, size_t paramCount, uint8* response,
	size_t responseCount, uint32 ackTimeout, uint32 respTimeout)
{
	CALLED();

	// Send opcode.
	status_t status = cros_ec_send_device_byte(cookie, opcode, ackTimeout);
	if (status != B_OK)
		return status;

	// Send parameter bytes.
	for (size_t i = 0; i < paramCount; i++) {
		status = cros_ec_send_device_byte(cookie, params[i], ackTimeout);
		if (status != B_OK)
			return status;
	}

	// Collect response bytes.
	for (size_t i = 0; i < responseCount; i++) {
		status = cros_ec_wait_readable(cookie, respTimeout);
		if (status != B_OK)
			return status;
		response[i] = cros_ec_read_data(cookie);
	}

	return B_OK;
}


//! ISR: service routine for the keyboard interrupt.
static int32
cros_ec_interrupt_handler(void* cookie)
{
	driver_cookie* drv = (driver_cookie*)cookie;

	bool serviced = false;

	// Drain all pending bytes while OBF is set (edge-triggered, §12.2).
	while (true) {
		uint8 status = cros_ec_read_status(drv);
		if ((status & kStatusOutputBufferFull) == 0)
			break;

		uint8 byte = cros_ec_read_data(drv);
		serviced = true;

		// Discard auxiliary data (no aux device on WINKY, §15.5).
		if (status & kStatusAuxiliaryData)
			continue;

		// Check for error flags.
		bool hasError = ((status & kStatusParity) != 0)
			|| ((status & kStatusTimeout) != 0);

		cros_ec_isr_dispatch(drv, byte, hasError);
	}

	return serviced ? B_HANDLED_INTERRUPT : B_UNHANDLED_INTERRUPT;
}


//! Controller self-test: issue 0xAA, expect 0x55.
static status_t
cros_ec_self_test(driver_cookie* cookie)
{
	CALLED();

	uint8 response;
	for (uint32 i = 0; i < kSelfTestRetries; i++) {
		status_t status = cros_ec_controller_command(cookie,
			kCmdControllerSelfTest, NULL, 0, &response, 1);
		if (status != B_OK) {
			snooze(50000);	// 50 ms
			continue;
		}
		if (response == 0x55)
			return B_OK;
		snooze(50000);
	}

	TRACE("controller self-test failed after %d retries\n", kSelfTestRetries);
	return B_IO_ERROR;	// Non-fatal: we continue anyway (§15.10)
}


//! Read configuration byte until two consecutive reads agree.
static status_t
cros_ec_read_config_byte(driver_cookie* cookie, uint8* config)
{
	CALLED();

	uint8 prev = 0;
	uint8 current;

	for (uint32 i = 0; i < kConfigStableReads; i++) {
		status_t status = cros_ec_controller_command(cookie,
			kCmdReadConfig, NULL, 0, &current, 1);
		if (status != B_OK)
			return status;

		if (current == prev) {
			*config = current;
			return B_OK;
		}
		prev = current;
		snooze(kPollGranularity);
	}

	TRACE("config byte never stabilized\n");
	return B_IO_ERROR;
}


//! Write configuration byte.
static status_t
cros_ec_write_config_byte(driver_cookie* cookie, uint8 config)
{
	CALLED();

	return cros_ec_controller_command(cookie, kCmdWriteConfig, &config, 1,
		NULL, 0);
}


//! Device reset: issue 0xFF, expect ACK then self-test result.
static status_t
cros_ec_device_reset(driver_cookie* cookie)
{
	CALLED();

	uint8 response;
	status_t status = cros_ec_device_command(cookie, kCmdReset, NULL, 0,
		&response, 1, kDevResetAckTimeout, kDevResetBatTimeout);
	if (status != B_OK)
		return status;

	TRACE("device reset: self-test result = 0x%02x\n", response);
	return (response == kRespSelfTestPassed) ? B_OK : B_IO_ERROR;
}


//! Device identify: issue 0xF2, expect 2 identity bytes.
static status_t
cros_ec_device_identify(driver_cookie* cookie)
{
	CALLED();

	uint8 response[2];
	status_t status = cros_ec_device_command(cookie, kCmdIdentify, NULL, 0,
		response, 2, kDevAckTimeout, kDevRespTimeout);
	if (status != B_OK)
		return status;

	TRACE("device identity: 0x%02x 0x%02x\n", response[0], response[1]);

	// Accept if first byte is 0xAB or 0xAC (§10).
	if (response[0] == 0xAB || response[0] == 0xAC)
		return B_OK;

	TRACE("device identity not standard keyboard\n");
	return B_ERROR;
}


//! ACPI _CRS resource walk callback.
static acpi_status
cros_ec_crs_callback(acpi_resource *res, void *context)
{
	acpi_crs *crs = (acpi_crs *)context;

	if (res->type == ACPI_RESOURCE_TYPE_EXTENDED_IRQ) {
		crs->irqNumber = res->data.extended_irq.interrupts[0];
		crs->triggering = res->data.extended_irq.triggering;
		crs->polarity = res->data.extended_irq.polarity;
	} else if (res->type == ACPI_RESOURCE_TYPE_ADDRESS16) {
		// Extract I/O port addresses from decoded address resources.
		// The coreboot DSDT defines two IO resources for the EC:
		//   IO (Decode16, EC_LPC_ADDR_ACPI_DATA, ...)  — data port
		//   IO (Decode16, EC_LPC_ADDR_ACPI_CMD, ...)   — command/status port
		if (res->data.address16.decode == 1) {
			uint16 start = res->data.address16.address.minimum;
			uint16 length = res->data.address16.address.address_length;
			if (length == 1) {
				if (crs->dataPort == 0) {
					// First IO resource is typically the data port (0x60).
					crs->dataPort = start;
				} else {
					// Second IO resource is the command/status port (0x64).
					crs->cmdPort = start;
				}
			}
		}
	}
	return B_OK;
}


//! Init driver: bring up the controller and device.
static status_t
cros_ec_init_driver(device_node* node, void** _driverCookie)
{
	CALLED();

	driver_cookie* cookie = new(std::nothrow) driver_cookie();
	if (cookie == NULL)
		return B_NO_MEMORY;

	*cookie = driver_cookie();
	cookie->fNode = node;

	// Get ACPI handle and device.
	uint64 handlePointer;
	if (sDeviceManager->get_attr_uint64(node, ACPI_DEVICE_HANDLE_ITEM,
			&handlePointer, false) != B_OK) {
		TRACE("no ACPI handle\n");
		delete cookie;
		return B_DEVICE_NOT_FOUND;
	}
	cookie->fDevice = (acpi_device)(void*)handlePointer;

	acpi_device_module_info* acpi;
	device_node* parent = sDeviceManager->get_parent_node(node);
	sDeviceManager->get_driver(parent, (driver_module_info**)&acpi, NULL);
	sDeviceManager->put_node(parent);
	cookie->fACPI = acpi;

	// Walk ACPI resources to get IRQ number.
	acpi_crs crs;
	memset(&crs, 0, sizeof(crs));

	status_t status = acpi->walk_resources(cookie->fDevice, (char *)"_CRS",
		cros_ec_crs_callback, &crs);

	if (status != B_OK || crs.irqNumber == 0) {
		TRACE("no IRQ resource found\n");
		delete cookie;
		return B_DEVICE_NOT_FOUND;
	}

	cookie->fIRQNumber = crs.irqNumber;
	cookie->fIRQFlags = 0;
	cookie->fDataPort = crs.dataPort;
	cookie->fCmdPort = crs.cmdPort;

	// Determine interrupt flags from ACPI resource.
	// Active-low + edge-triggered (§15.2).
	if (crs.polarity == ACPI_ACTIVE_LOW)
		cookie->fIRQFlags |= B_EDGE_TRIGGERED;
	if (crs.triggering == ACPI_EDGE_SENSITIVE)
		cookie->fIRQFlags |= B_EDGE_TRIGGERED;

	TRACE("IRQ %d, data_port=0x%04hx, cmd_port=0x%04hx, "
		"triggering=%d, polarity=%d\n", crs.irqNumber, crs.dataPort,
		crs.cmdPort, crs.triggering, crs.polarity);

	// Validate that we got port addresses from _CRS.
	if (cookie->fDataPort == 0 || cookie->fCmdPort == 0) {
		TRACE("missing I/O port resources in _CRS\n");
		delete[] cookie->fKeyRing;
		delete cookie;
		return B_DEVICE_NOT_FOUND;
	}

	// Allocate key event ring buffer.
	cookie->fKeyRing = new(std::nothrow) raw_key_info[kKeyRingSize];
	if (cookie->fKeyRing == NULL) {
		delete cookie;
		return B_NO_MEMORY;
	}
	cookie->fKeyRingSize = kKeyRingSize;
	cookie->fKeyRingHead = 0;
	cookie->fKeyRingTail = 0;

	// --- Controller bring-up (§7) ---

	// Step 1: Drain output buffer.
	status = cros_ec_drain(cookie);
	if (status != B_OK) {
		TRACE("controller drain failed\n");
		delete[] cookie->fKeyRing;
		delete cookie;
		return status;
	}

	// Step 2: Controller self-test (continue even on failure, §15.10).
	cros_ec_self_test(cookie);

	// Step 3: Read stable configuration byte.
	status = cros_ec_read_config_byte(cookie, &cookie->fConfigByte);
	if (status != B_OK) {
		TRACE("failed to read config byte\n");
		delete[] cookie->fKeyRing;
		delete cookie;
		return status;
	}

	TRACE("initial config byte = 0x%02x\n", cookie->fConfigByte);

	// Step 4: Quiesce keyboard (disable port, clear interrupt enable).
	uint8 config = cookie->fConfigByte;
	config |= kConfigKeyboardPortDisable;
	config &= ~kConfigKeyboardIntEnable;

	// Step 5: Resolve translation mode from bit 6.
	cookie->fTranslatedMode = (config & kConfigTranslationEnable) != 0;
	TRACE("translation mode: %s\n", cookie->fTranslatedMode ? "set-1" : "raw");

	// Step 6: Handle inhibit indication (ignore, §15.8).

	// Step 7: Write modified config byte.
	status = cros_ec_write_config_byte(cookie, config);
	if (status != B_OK) {
		TRACE("failed to write config byte\n");
		delete[] cookie->fKeyRing;
		delete cookie;
		return status;
	}

	// Step 8: Drain again.
	cros_ec_drain(cookie);

	// Step 9: (Optional) Keyboard interface test — skip for now.

	// Step 10: Enable keyboard port and interrupt.
	config = cookie->fConfigByte;
	config &= ~kConfigKeyboardPortDisable;
	config |= kConfigKeyboardIntEnable;

	status = cros_ec_write_config_byte(cookie, config);
	if (status != B_OK) {
		TRACE("failed to enable keyboard port\n");
		delete[] cookie->fKeyRing;
		delete cookie;
		return status;
	}

	// Step 11: Install interrupt handler.
	status = install_io_interrupt_handler(cookie->fIRQNumber,
		cros_ec_interrupt_handler, cookie, cookie->fIRQFlags);
	if (status != B_OK) {
		TRACE("failed to install interrupt handler: %s\n", strerror(status));
		delete[] cookie->fKeyRing;
		delete cookie;
		return status;
	}
	cookie->fInterruptInstalled = true;

	// --- Device bring-up (§10) ---

	// Step 1: Device reset.
	cros_ec_device_reset(cookie);

	// Step 2: Device identify (tolerate failure, §15.9).
	cros_ec_device_identify(cookie);

	// Step 3: Select scan-code set (set 2 at device, translated by controller).
	uint8 param = 2;
	cros_ec_send_device_byte(cookie, kCmdGetSetScanCode, kDevAckTimeout);
	cros_ec_send_device_byte(cookie, param, kDevAckTimeout);

	// Step 4: Indicators off.
	param = 0x00;
	cros_ec_send_device_byte(cookie, kCmdSetIndicators, kDevAckTimeout);
	cros_ec_send_device_byte(cookie, param, kDevAckTimeout);

	// Step 5: Fastest auto-repeat.
	param = 0x00;
	cros_ec_send_device_byte(cookie, kCmdSetAutoRepeat, kDevAckTimeout);
	cros_ec_send_device_byte(cookie, param, kDevAckTimeout);

	// Step 6: Decoder is already initialized (fDecoderEnabled = true by default).

	// Step 7: Enable scanning — ONLY after ISR + decoder are ready.
	cros_ec_send_device_byte(cookie, kCmdEnableScanning, kDevAckTimeout);
	cookie->fScanningEnabled = true;
	cookie->fDecoderEnabled = true;

	TRACE("cros_ec_keyboard initialized successfully\n");

	// Initialize synchronization primitives (only after everything else succeeded).
	mutex_init(&cookie->fLock, "cros-ec keyboard lock");
	cookie->fEventCV.Init(cookie, "cros_ec_keyboard_cv");

	*_driverCookie = cookie;
	return B_OK;
}


static void
cros_ec_uninit_driver(void* _driverCookie)
{
	CALLED();

	driver_cookie* cookie = (driver_cookie*)_driverCookie;

	// Disable scanning.
	if (cookie->fScanningEnabled) {
		cros_ec_send_device_byte(cookie, kCmdDisableScanning, kDevAckTimeout);
		cookie->fScanningEnabled = false;
	}

	// Remove interrupt handler.
	if (cookie->fInterruptInstalled) {
		remove_io_interrupt_handler(cookie->fIRQNumber,
			cros_ec_interrupt_handler, cookie);
		cookie->fInterruptInstalled = false;
	}

	// Destroy synchronization primitives.
	mutex_destroy(&cookie->fLock);

	// Free ring buffer and cookie.
	delete[] cookie->fKeyRing;
	delete cookie;
}


static status_t
cros_ec_register_child_devices(void* _driverCookie)
{
	CALLED();

	driver_cookie* cookie = (driver_cookie*)_driverCookie;

	return sDeviceManager->publish_device(cookie->fNode,
		"input/keyboard/cros_ec/0", CROS_EC_KBD_DEVICE_NAME);
}


static float
cros_ec_supports_device(device_node* parent)
{
	CALLED();

	const char* bus;
	if (sDeviceManager->get_attr_string(parent, B_DEVICE_BUS, &bus, false)
		!= B_OK)
		return 0.0f;

	if (strcmp(bus, "acpi") != 0)
		return 0.0f;

	uint32 deviceType;
	if (sDeviceManager->get_attr_uint32(parent, ACPI_DEVICE_TYPE_ITEM,
			&deviceType, false) != B_OK
		|| deviceType != ACPI_TYPE_DEVICE)
		return 0.0f;

	const char* hid;
	if (sDeviceManager->get_attr_string(parent, ACPI_DEVICE_HID_ITEM, &hid,
		false) == B_OK && hid != NULL) {
		if (strcmp(hid, ACPI_NAME_CROS_EC_KBD) == 0)
			return 0.6f;
	}

	const char* cid;
	if (sDeviceManager->get_attr_string(parent, ACPI_DEVICE_CID_ITEM, &cid,
		false) == B_OK && cid != NULL) {
		if (strcmp(cid, ACPI_NAME_PNP0303) == 0
			|| strcmp(cid, ACPI_NAME_PNP030B) == 0)
			return 0.6f;
	}

	return 0.0f;
}


static status_t
cros_ec_register_device(device_node* parent)
{
	CALLED();

	device_attr attrs[] = {
		{ B_DEVICE_PRETTY_NAME, B_STRING_TYPE,
			{ .string = "Cros-EC Keyboard Controller" }},
		{ NULL }
	};

	// Port I/O resources are claimed by the parent ACPI node via _CRS;
	// we just register as a child without re-claiming them.
	return sDeviceManager->register_node(parent, CROS_EC_KBD_DRIVER_NAME,
		attrs, NULL, NULL);
}


//	#pragma mark — driver module info


driver_module_info cros_ec_keyboard_driver_module = {
	{
		CROS_EC_KBD_DRIVER_NAME,
		0,
		NULL
	},

	cros_ec_supports_device,
	cros_ec_register_device,
	cros_ec_init_driver,
	cros_ec_uninit_driver,
	cros_ec_register_child_devices,
	NULL,	// rescan
	NULL,	// device_removed
	NULL,	// suspend
	NULL,	// resume
};


//! Per-open-handle cookie.
struct device_cookie {
	driver_cookie*	fDriverCookie;
	int32			fOpenCount;
};


//! Device module hooks.
static status_t
cros_ec_device_init_device(void* _driverCookie, void** _deviceCookie)
{
	CALLED();

	driver_cookie* driver = (driver_cookie*)_driverCookie;

	device_cookie* cookie = new(std::nothrow) device_cookie();
	if (cookie == NULL)
		return B_NO_MEMORY;

	cookie->fDriverCookie = driver;
	cookie->fOpenCount = 1;

	*_deviceCookie = cookie;
	return B_OK;
}


static void
cros_ec_device_uninit_device(void* _deviceCookie)
{
	CALLED();

	device_cookie* cookie = (device_cookie*)_deviceCookie;
	cookie->fOpenCount--;
}


static status_t
cros_ec_device_open(void* _driverCookie, const char* path, int openMode,
	void** _cookie)
{
	CALLED();

	driver_cookie* driver = (driver_cookie*)_driverCookie;
	(void)path;
	(void)openMode;

	device_cookie* cookie = new(std::nothrow) device_cookie();
	if (cookie == NULL)
		return B_NO_MEMORY;

	cookie->fDriverCookie = driver;
	cookie->fOpenCount = 1;

	*_cookie = cookie;
	return B_OK;
}


static status_t
cros_ec_device_close(void* _cookie)
{
	CALLED();

	device_cookie* cookie = (device_cookie*)_cookie;
	cookie->fOpenCount--;
	return B_OK;
}


static status_t
cros_ec_device_free(void* _cookie)
{
	CALLED();

	device_cookie* cookie = (device_cookie*)_cookie;
	delete cookie;
	return B_OK;
}


//! Read a key event from the ring buffer, blocking if empty.
static status_t
cros_ec_device_read(void* _cookie, off_t pos, void* buffer, size_t* _length)
{
	CALLED();

	device_cookie* cookie = (device_cookie*)_cookie;
	driver_cookie* drv = cookie->fDriverCookie;

	(void)pos;

	if (buffer == NULL || *_length < sizeof(raw_key_info))
		return B_BAD_VALUE;

	raw_key_info* keyInfo = (raw_key_info*)buffer;
	size_t length = *_length;

	// Calculate how many key events fit in the buffer.
	int32 eventCount = (int32)(length / sizeof(raw_key_info));
	if (eventCount <= 0)
		return B_BAD_VALUE;

	int32 readCount = 0;
	mutex_lock(&drv->fLock);

	while (readCount < eventCount) {
		// Wait for at least one event.
		while (drv->fKeyRingHead == drv->fKeyRingTail) {
			mutex_unlock(&drv->fLock);
			drv->fEventCV.Wait(&drv->fLock, kTimeoutController);
			mutex_lock(&drv->fLock);
		}

		// Copy events from ring buffer.
		while (readCount < eventCount
			&& drv->fKeyRingHead != drv->fKeyRingTail) {
			keyInfo[readCount] = drv->fKeyRing[drv->fKeyRingHead];
			drv->fKeyRingHead = (drv->fKeyRingHead + 1)
				% drv->fKeyRingSize;
			readCount++;
		}
	}

	mutex_unlock(&drv->fLock);

	*_length = readCount * sizeof(raw_key_info);
	return B_OK;
}


//! Control ioctl handler.
static status_t
cros_ec_device_control(void* _cookie, uint32 op, void* buffer, size_t length)
{
	CALLED();

	device_cookie* cookie = (device_cookie*)_cookie;
	driver_cookie* drv = cookie->fDriverCookie;

	switch (op) {
		case KB_READ:
		{
			if (buffer == NULL || length < sizeof(raw_key_info))
				return B_BAD_VALUE;

			raw_key_info keyInfo;
			status_t status;

			mutex_lock(&drv->fLock);

			// Wait for at least one event.
			while (drv->fKeyRingHead == drv->fKeyRingTail) {
				mutex_unlock(&drv->fLock);
				drv->fEventCV.Wait(&drv->fLock, kTimeoutController);
				mutex_lock(&drv->fLock);
			}

			// Copy one event.
			keyInfo = drv->fKeyRing[drv->fKeyRingHead];
			drv->fKeyRingHead = (drv->fKeyRingHead + 1)
				% drv->fKeyRingSize;

			mutex_unlock(&drv->fLock);

			if (buffer != NULL) {
				status = user_memcpy(buffer, &keyInfo, sizeof(raw_key_info));
				if (status != B_OK)
					return status;
			}
			return B_OK;
		}

		case KB_SET_LEDS:
		{
			if (length < sizeof(led_info))
				return B_BAD_VALUE;

			led_info leds;
			status_t status = user_memcpy(&leds, buffer, sizeof(led_info));
			if (status != B_OK)
				return status;

			TRACE("KB_SET_LEDS: scroll=%d num=%d caps=%d\n",
				leds.scroll_lock, leds.num_lock, leds.caps_lock);
			return B_OK;
		}

		case KB_SET_KEY_REPEATING:
		{
			TRACE("KB_SET_KEY_REPEATING: enabled\n");
			return B_OK;
		}

		case KB_SET_KEY_NONREPEATING:
		{
			TRACE("KB_SET_KEY_NONREPEATING: disabled\n");
			uint8 param = 0x00 | (3 << 5);
			cros_ec_send_device_byte(drv, kCmdSetAutoRepeat, kDevAckTimeout);
			cros_ec_send_device_byte(drv, param, kDevAckTimeout);
			return B_OK;
		}

		case KB_SET_KEY_REPEAT_RATE:
		{
			if (length < sizeof(uint32))
				return B_BAD_VALUE;

			uint32 rate;
			status_t status = user_memcpy(&rate, buffer, sizeof(uint32));
			if (status != B_OK)
				return status;

			uint8 rateIndex = 0;
			static const uint16 kRateTable[] = {
				33, 37, 42, 46, 50, 54, 58, 63, 67, 75,
				83, 92, 100, 109, 116, 125, 133, 149, 167,
				182, 200, 217, 232, 250, 270, 303, 333,
				370, 400, 435, 470, 500
			};

			for (int32 i = 0; i < 31; i++) {
				if (rate <= kRateTable[i]) {
					rateIndex = i;
					break;
				}
			}

			uint8 param = rateIndex;
			cros_ec_send_device_byte(drv, kCmdSetAutoRepeat, kDevAckTimeout);
			cros_ec_send_device_byte(drv, param, kDevAckTimeout);
			return B_OK;
		}

		case KB_SET_KEY_REPEAT_DELAY:
		{
			if (length < sizeof(uint32))
				return B_BAD_VALUE;

			uint32 delay;
			status_t status = user_memcpy(&delay, buffer, sizeof(uint32));
			if (status != B_OK)
				return status;

			uint8 delayIndex = 0;
			if (delay >= 1000)
				delayIndex = 3;
			else if (delay >= 750)
				delayIndex = 2;
			else if (delay >= 500)
				delayIndex = 1;

			uint8 param = delayIndex << 5;
			cros_ec_send_device_byte(drv, kCmdSetAutoRepeat, kDevAckTimeout);
			cros_ec_send_device_byte(drv, param, kDevAckTimeout);
			return B_OK;
		}

		default:
			return B_UNSUPPORTED;
	}
}


module_dependency module_dependencies[] = {
	{ B_DEVICE_MANAGER_MODULE_NAME, (module_info**)&sDeviceManager },
	{ B_ACPI_MODULE_NAME, (module_info**)&sACPI },
	{}
};


//! Device module info.
struct device_module_info cros_ec_keyboard_device_module = {
	{
		CROS_EC_KBD_DEVICE_NAME,
		0,
		NULL
	},

	cros_ec_device_init_device,
	cros_ec_device_uninit_device,
	NULL,

	cros_ec_device_open,
	cros_ec_device_close,
	cros_ec_device_free,
	cros_ec_device_read,
	NULL,	// write
	NULL,	// io
	cros_ec_device_control,
	NULL,	// select
	NULL,	// deselect
};


module_info* modules[] = {
	(module_info*)&cros_ec_keyboard_driver_module,
	(module_info*)&cros_ec_keyboard_device_module,
	NULL
};


//	#pragma mark — module init/fini


extern "C" status_t
std_ops(int32 op, ...)
{
	switch (op) {
		case B_MODULE_INIT:
			if (get_module(B_DEVICE_MANAGER_MODULE_NAME,
					(module_info**)&sDeviceManager) != B_OK)
				return B_ENTRY_NOT_FOUND;
			if (get_module(B_ACPI_MODULE_NAME,
					(module_info**)&sACPI) != B_OK) {
				put_module(B_DEVICE_MANAGER_MODULE_NAME);
				return B_ENTRY_NOT_FOUND;
			}
			TRACE("cros_ec_keyboard: dependencies resolved\n");
			return B_OK;

		case B_MODULE_UNINIT:
			put_module(B_ACPI_MODULE_NAME);
			put_module(B_DEVICE_MANAGER_MODULE_NAME);
			sDeviceManager = NULL;
			sACPI = NULL;
			TRACE("cros_ec_keyboard: uninit done\n");
			return B_OK;

		default:
			break;
	}

	return B_ERROR;
}

