/*
 * Copyright 2026, Haiku, Inc. All rights reserved.
 * Distributed under the terms of the MIT License.
 */

//! ChromeOS EC keyboard driver -- ACPI-bound interrupt helper for the 8042-class
//! interface emulated by the ChromeOS Embedded Controller (WINKY / Chromebook 2).


#include "Driver.h"

// Reuse the PS/2 set-1 keycode map (translated mode, identical protocol).
#include "ATKeymap.h"

// ACPICA full struct definitions (C++ naming: Type, Data, etc.).
#include "acpi.h"

#include <KernelExport.h>
#include <device_manager.h>
#include <new>
#include <stdio.h>
#include <string.h>

#include <arch/int.h>


//	#pragma mark -- globals


static device_manager_info* sDeviceManager;


//	#pragma mark -- _CRS resource walk


struct crs_context {
	uint8		irq;
	uint32		irqFlags;
	uint16		dataPort;
	uint16		cmdPort;
};


static acpi_status
_crs_callback(ACPI_RESOURCE* res, void* context)
{
	crs_context* crs = (crs_context*)context;

	if (res->Type == ACPI_RESOURCE_TYPE_EXTENDED_IRQ) {
		crs->irq = res->Data.ExtendedIrq.Interrupts[0];
		crs->irqFlags = 0;
		if (res->Data.ExtendedIrq.Triggering == 1)
			crs->irqFlags |= B_EDGE_TRIGGERED;
		else
			crs->irqFlags |= B_LEVEL_TRIGGERED;
	} else if (res->Type == ACPI_RESOURCE_TYPE_IRQ) {
		crs->irq = res->Data.Irq.Interrupts[0];
		crs->irqFlags = 0;
		if (res->Data.Irq.Triggering == 1)
			crs->irqFlags |= B_EDGE_TRIGGERED;
		else
			crs->irqFlags |= B_LEVEL_TRIGGERED;
	} else if (res->Type == ACPI_RESOURCE_TYPE_ADDRESS16
		|| res->Type == ACPI_RESOURCE_TYPE_ADDRESS32) {
		// Extract I/O port base addresses from decoded address resources.
		// Disambiguate by value: 0x60 = data, 0x64 = command/status.
		uint16 base;
		if (res->Type == ACPI_RESOURCE_TYPE_ADDRESS16)
			base = res->Data.Address16.Address.Minimum;
		else
			base = (uint16)res->Data.Address32.Address.Minimum;

		if (base == 0x60)
			crs->dataPort = base;
		else if (base == 0x64)
			crs->cmdPort = base;
	}

	return B_OK;
}


//	#pragma mark -- scan code decoder

//! Decode a set-1 translated scan code byte and enqueue a raw_key_info event.
//! Reuses the PS/2 ATKeycodeMap (identical protocol).
//!
//! Handles E0/E1 extended prefixes, make/break encoding, and the Pause/Break
//! long sequence.  Thread-safe: called exclusively from the ISR context; ring
//! buffer writes are not locked here (ISR has exclusive access until userland
//! reads).

void
cros_ec_decode_byte(driver_cookie* d, uint8 byte)
{
	// E0 prefix -- next byte is an extended key.
	if (byte == kExtendedKey0) {
		d->fExtended0 = true;
		return;
	}

	// E1 prefix -- Pause/Break long sequence.
	if (byte == kExtendedKey1) {
		d->fExtended1 = true;
		d->fPauseSeqIndex = 0;
		return;
	}

	bool isKeyDown = (byte & 0x80) == 0;
	uint8 code = byte & 0x7f;

	// Pause/Break sequence: E1 1D 45 ... E1 1D 45
	if (d->fExtended1) {
		static const uint8 kPauseSeq[] = { 0x1D, 0x45 };
		if (code == kPauseSeq[d->fPauseSeqIndex]) {
			d->fPauseSeqIndex++;
			if (d->fPauseSeqIndex == 2) {
				// Full sequence received -- emit Pause.
				d->fExtended1 = false;
				d->fPauseSeqIndex = 0;

				raw_key_info keyInfo;
				keyInfo.timestamp = system_time();
				keyInfo.keycode = kPauseKey;
				keyInfo.is_keydown = true;

				int32 next = (d->fKeyRingTail + 1) % kKeyRingSize;
				if (next != d->fKeyRingHead) {
					d->fKeyRing[d->fKeyRingTail] = keyInfo;
					d->fKeyRingTail = next;
					d->fEventCV.NotifyOne();
				}
			}
		} else {
			// Sequence broken -- reset.
			d->fExtended1 = false;
			d->fPauseSeqIndex = 0;
		}
		return;
	}

	// Extended key (E0 prefix consumed).
	if (d->fExtended0) {
		code |= 0x80;	// high bit selects extended entries in ATKeycodeMap
		d->fExtended0 = false;
	}

	// Ignore bytes that can't be indexed into the keymap.
	if (code == 0 || code > B_COUNT_OF(kATKeycodeMap))
		return;

	// Enqueue key event.
	raw_key_info keyInfo;
	keyInfo.timestamp = system_time();
	keyInfo.keycode = kATKeycodeMap[code - 1];
	keyInfo.is_keydown = isKeyDown;

	int32 next = (d->fKeyRingTail + 1) % kKeyRingSize;
	if (next != d->fKeyRingHead) {
		d->fKeyRing[d->fKeyRingTail] = keyInfo;
		d->fKeyRingTail = next;
		d->fEventCV.NotifyOne();
	}
}


//	#pragma mark -- ISR


static int32
cros_ec_interrupt(void* data)
{
	driver_cookie* d = (driver_cookie*)data;

	bool serviced = false;

	// Edge-triggered IRQ: drain all pending bytes while OBF is set.
	while (kbc_read_status(d) & kStatusOutputBufferFull) {
		uint8 status = kbc_read_status(d);
		if ((status & kStatusOutputBufferFull) == 0)
			break;

		uint8 byte = kbc_read_data(d);
		serviced = true;

		// Discard auxiliary data (no PS/2 mouse on WINKY).
		if (status & kStatusAuxiliaryData)
			continue;

		cros_ec_decode_byte(d, byte);
	}

	return serviced ? B_HANDLED_INTERRUPT : B_UNHANDLED_INTERRUPT;
}


//	#pragma mark -- driver module


static float
cros_ec_supports_device(device_node* parent)
{
	if (sDeviceManager == NULL || parent == NULL)
		return 0.0f;

	const char* bus;
	if (sDeviceManager->get_attr_string(parent, B_DEVICE_BUS, &bus, false)
		!= B_OK || strcmp(bus, "acpi") != 0) {
		return 0.0f;
	}

	uint32 deviceType;
	if (sDeviceManager->get_attr_uint32(parent, ACPI_DEVICE_TYPE_ITEM,
			&deviceType, false) != B_OK || deviceType != ACPI_TYPE_DEVICE) {
		return 0.0f;
	}

	// Primary match: HID GOOG000A (ChromeOS EC keyboard).
	const char* hid;
	if (sDeviceManager->get_attr_string(parent, ACPI_DEVICE_HID_ITEM, &hid,
			false) == B_OK && hid != NULL) {
		if (strcmp(hid, ACPI_HID_CROS_EC_KBD) == 0)
			return 0.8f;
	}

	// Fallback: compatible IDs PNP0303 / PNP030B.
	const char* cid;
	if (sDeviceManager->get_attr_string(parent, ACPI_DEVICE_CID_ITEM, &cid,
			false) == B_OK && cid != NULL) {
		if (strcmp(cid, ACPI_CID_PNP0303) == 0
			|| strcmp(cid, ACPI_CID_PNP030B) == 0) {
			return 0.5f;
		}
	}

	return 0.0f;
}


static status_t
cros_ec_register_device(device_node* parent)
{
	device_attr attrs[] = {
		{ B_DEVICE_PRETTY_NAME, B_STRING_TYPE,
			{ .string = "ChromeOS EC Keyboard" }},
		{ NULL }
	};

	return sDeviceManager->register_node(parent, CROS_EC_KBD_DRIVER_NAME,
		attrs, NULL, NULL);
}


static status_t
cros_ec_init_driver(device_node* node, void** _driverCookie)
{
	driver_cookie* d = new(std::nothrow) driver_cookie();
	if (d == NULL)
		return B_NO_MEMORY;

	d->fNode = node;
	d->fACPI = NULL;
	d->fDevice = NULL;
	d->fIRQ = 0;
	d->fIRQFlags = 0;
	d->fConfigByte = 0;
	d->fExtended0 = false;
	d->fExtended1 = false;
	d->fPauseSeqIndex = 0;
	d->fKeyRing = NULL;
	d->fKeyRingHead = 0;
	d->fKeyRingTail = 0;
	d->fRepeatRate = 33;		// fastest repeat (ms)
	d->fRepeatDelay = 250000;	// 250 ms initial delay
	d->fScanningEnabled = false;

	// Initialize synchronization primitives first (ISR may fire later).
	mutex_init(&d->fLock, "cros_ec_kbd");
	d->fEventCV.Init(d, "cros_ec_kbd_cv");

	// Allocate ring buffer.
	d->fKeyRing = new(std::nothrow) raw_key_info[kKeyRingSize];
	if (d->fKeyRing == NULL) {
		mutex_destroy(&d->fLock);
		delete d;
		return B_NO_MEMORY;
	}
	d->fKeyRingHead = 0;
	d->fKeyRingTail = 0;

	// Get ACPI handle from parent node's driver cookie.
	device_node* parent = sDeviceManager->get_parent_node(node);
	acpi_device_module_info* acpi;
	acpi_device acpiDevice;
	sDeviceManager->get_driver(parent, (driver_module_info**)&acpi,
		(void**)&acpiDevice);
	sDeviceManager->put_node(parent);

	if (acpi == NULL || acpiDevice == NULL) {
		delete[] d->fKeyRing;
		mutex_destroy(&d->fLock);
		delete d;
		return B_DEVICE_NOT_FOUND;
	}

	d->fACPI = acpi;
	d->fDevice = acpiDevice;

	// Walk _CRS for IRQ and I/O port resources.
	crs_context crs;
	memset(&crs, 0, sizeof(crs));

	status_t status = acpi->walk_resources(acpiDevice, (char*)"_CRS",
		_crs_callback, &crs);
	if (status != B_OK || crs.irq == 0) {
		delete[] d->fKeyRing;
		mutex_destroy(&d->fLock);
		delete d;
		return B_DEVICE_NOT_FOUND;
	}

	d->fIRQ = crs.irq;
	d->fIRQFlags = crs.irqFlags;

	TRACE("cros_ec_kbd: IRQ %d, flags 0x%x, data 0x%04x, cmd 0x%04x\n",
		crs.irq, crs.irqFlags, crs.dataPort, crs.cmdPort);

	// --- 8042 controller bring-up ---

	// Step 1: drain output buffer.
	status = kbc_drain(d);
	if (status != B_OK) {
		delete[] d->fKeyRing;
		mutex_destroy(&d->fLock);
		delete d;
		return status;
	}

	// Step 2: controller self-test (non-fatal, per spec §15.10).
	for (uint32 i = 0; i < kSelfTestRetries; i++) {
		uint8 resp;
		if (kbc_command(d, kCtrlSelfTest, NULL, 0, &resp, 1) == B_OK
			&& resp == 0x55) {
			break;
		}
		snooze(50000);
	}

	// Step 3: read stable configuration byte.
	status = kbc_command(d, kCtrlReadConfig, NULL, 0, &d->fConfigByte, 1);
	if (status != B_OK) {
		delete[] d->fKeyRing;
		mutex_destroy(&d->fLock);
		delete d;
		return status;
	}

	// Step 4: quiesce keyboard (disable port + interrupt).
	uint8 config = d->fConfigByte;
	config |= kConfigKeyboardPortDisable;
	config &= ~kConfigKeyboardIntEnable;
	config |= kConfigTranslationEnable;	// ensure set-1 translation

	status = kbc_command(d, kCtrlWriteConfig, &config, 1, NULL, 0);
	if (status != B_OK) {
		delete[] d->fKeyRing;
		mutex_destroy(&d->fLock);
		delete d;
		return status;
	}

	kbc_drain(d);

	// Step 5: enable keyboard port + interrupt.
	config = d->fConfigByte;
	config &= ~kConfigKeyboardPortDisable;
	config |= kConfigKeyboardIntEnable;
	config |= kConfigTranslationEnable;

	status = kbc_command(d, kCtrlWriteConfig, &config, 1, NULL, 0);
	if (status != B_OK) {
		delete[] d->fKeyRing;
		mutex_destroy(&d->fLock);
		delete d;
		return status;
	}

	// Step 6: install interrupt handler (before device bring-up).
	status = install_io_interrupt_handler(d->fIRQ, cros_ec_interrupt, d,
		d->fIRQFlags);
	if (status != B_OK) {
		delete[] d->fKeyRing;
		mutex_destroy(&d->fLock);
		delete d;
		return status;
	}

	// --- keyboard device bring-up ---

	// Device reset (0xFF -> ACK -> self-test result).
	kbc_dev_byte(d, kDevReset, kTimeoutResetAck);
	// Consume self-test response (non-fatal).
	bigtime_t start = system_time();
	while (system_time() - start < kTimeoutResetBat) {
		if (kbc_read_status(d) & kStatusOutputBufferFull) {
			kbc_read_data(d);
			break;
		}
		snooze(kPollDelayUs);
	}

	// Device identify (tolerate failure, §15.9).
	kbc_dev_byte(d, kDevIdentify, kTimeoutDevAck);
	// Consume two identity bytes.
	for (int i = 0; i < 2; i++) {
		start = system_time();
		while (system_time() - start < kTimeoutDevResp) {
			if (kbc_read_status(d) & kStatusOutputBufferFull) {
				kbc_read_data(d);
				break;
			}
			snooze(kPollDelayUs);
		}
	}

	// Select scan-code set 2 at device (controller translates to set 1).
	kbc_dev_byte(d, kDevGetSetScanCode, kTimeoutDevAck);
	kbc_dev_byte(d, 2, kTimeoutDevAck);

	// Indicators off.
	kbc_dev_byte(d, kDevSetIndicators, kTimeoutDevAck);
	kbc_dev_byte(d, 0x00, kTimeoutDevAck);

	// Fastest auto-repeat.
	kbc_dev_byte(d, kDevSetAutoRepeat, kTimeoutDevAck);
	kbc_dev_byte(d, 0x00, kTimeoutDevAck);

	// Enable scanning (last step -- bytes arrive immediately).
	kbc_dev_byte(d, kDevEnableScanning, kTimeoutDevAck);
	d->fScanningEnabled = true;

	TRACE("cros_ec_kbd: initialized on IRQ %d\n", d->fIRQ);

	*_driverCookie = d;
	return B_OK;
}


static void
cros_ec_uninit_driver(void* _cookie)
{
	driver_cookie* d = (driver_cookie*)_cookie;

	if (d->fScanningEnabled) {
		kbc_dev_byte(d, kDevDisableScanning, kTimeoutDevAck);
		d->fScanningEnabled = false;
	}

	remove_io_interrupt_handler(d->fIRQ, cros_ec_interrupt, d);
	mutex_destroy(&d->fLock);
	delete[] d->fKeyRing;
	delete d;
}


static status_t
cros_ec_register_child_devices(void* _cookie)
{
	driver_cookie* d = (driver_cookie*)_cookie;

	return sDeviceManager->publish_device(d->fNode,
		"input/keyboard/cros_ec/0", CROS_EC_KBD_DEVICE_NAME);
}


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


//	#pragma mark -- device module


struct open_cookie {
	driver_cookie*	fDriver;
};


static status_t
cros_ec_device_init_device(void* _driverCookie, void** _deviceCookie)
{
	// Device-level init; cookie is a no-op placeholder.
	*_deviceCookie = NULL;
	return B_OK;
}


static void
cros_ec_device_uninit_device(void* _deviceCookie)
{
	(void)_deviceCookie;
}


static status_t
cros_ec_device_open(void* _driverCookie, const char* path, int openMode,
	void** _cookie)
{
	driver_cookie* d = (driver_cookie*)_driverCookie;
	(void)path;
	(void)openMode;

	open_cookie* c = new(std::nothrow) open_cookie();
	if (c == NULL)
		return B_NO_MEMORY;

	c->fDriver = d;
	*_cookie = c;
	return B_OK;
}


static status_t
cros_ec_device_close(void* _cookie)
{
	(void)_cookie;
	return B_OK;
}


static status_t
cros_ec_device_free(void* _cookie)
{
	open_cookie* c = (open_cookie*)_cookie;
	delete c;
	return B_OK;
}


static status_t
cros_ec_device_read(void* _cookie, off_t pos, void* buffer, size_t* length)
{
	open_cookie* c = (open_cookie*)_cookie;
	if (c == NULL)
		return B_BAD_VALUE;

	driver_cookie* d = c->fDriver;
	if (d == NULL)
		return B_BAD_VALUE;

	(void)pos;

	if (buffer == NULL || *length < sizeof(raw_key_info))
		return B_BAD_VALUE;

	size_t maxEvents = *length / sizeof(raw_key_info);
	if (maxEvents == 0)
		return B_BAD_VALUE;

	raw_key_info* out = (raw_key_info*)buffer;
	int32 count = 0;

	mutex_lock(&d->fLock);

	while (count < (int32)maxEvents) {
		while (d->fKeyRingHead == d->fKeyRingTail) {
			d->fEventCV.Wait(&d->fLock, 0, 0);	// flags=0, timeout=0 (forever)
		}

		while (count < (int32)maxEvents
			&& d->fKeyRingHead != d->fKeyRingTail) {
			out[count++] = d->fKeyRing[d->fKeyRingHead];
			d->fKeyRingHead = (d->fKeyRingHead + 1) % kKeyRingSize;
		}
	}

	mutex_unlock(&d->fLock);

	*length = count * sizeof(raw_key_info);
	return B_OK;
}


static status_t
cros_ec_device_control(void* _cookie, uint32 op, void* buffer, size_t length)
{
	open_cookie* c = (open_cookie*)_cookie;
	if (c == NULL)
		return B_BAD_VALUE;

	driver_cookie* d = c->fDriver;
	if (d == NULL)
		return B_BAD_VALUE;

	switch (op) {
		case KB_READ: {
			if (buffer == NULL || length < sizeof(raw_key_info))
				return B_BAD_VALUE;

			raw_key_info keyInfo;
			mutex_lock(&d->fLock);

			while (d->fKeyRingHead == d->fKeyRingTail)
				d->fEventCV.Wait(&d->fLock, 0, 0);	// flags=0, timeout=0

			keyInfo = d->fKeyRing[d->fKeyRingHead];
			d->fKeyRingHead = (d->fKeyRingHead + 1) % kKeyRingSize;
			mutex_unlock(&d->fLock);

			return user_memcpy(buffer, &keyInfo, sizeof(raw_key_info));
		}

		case KB_SET_LEDS: {
			if (length < sizeof(led_info))
				return B_BAD_VALUE;

			led_info leds;
			status_t status = user_memcpy(&leds, buffer, sizeof(led_info));
			if (status != B_OK)
				return status;

			// Send indicator state to the device.
			uint8 param = 0;
			if (leds.scroll_lock)
				param |= 0x01;
			if (leds.num_lock)
				param |= 0x02;
			if (leds.caps_lock)
				param |= 0x04;

			kbc_dev_byte(d, kDevSetIndicators, kTimeoutDevAck);
			kbc_dev_byte(d, param, kTimeoutDevAck);
			return B_OK;
		}

		case KB_SET_KEY_REPEAT_RATE: {
			if (length < sizeof(uint32))
				return B_BAD_VALUE;

			uint32 rate;
			status_t status = user_memcpy(&rate, buffer, sizeof(uint32));
			if (status != B_OK)
				return status;

			d->fRepeatRate = rate;

			// Map rate (ms per repeat) to hardware index 0..31.
			static const uint16 kRateTable[] = {
				33, 37, 42, 46, 50, 54, 58, 63, 67, 75,
				83, 92, 100, 109, 116, 125, 133, 149, 167,
				182, 200, 217, 232, 250, 270, 303, 333,
				370, 400, 435, 470, 500
			};

			uint8 rateIndex = 31;
			for (int32 i = 0; i < 32; i++) {
				if (rate <= kRateTable[i]) {
					rateIndex = (uint8)i;
					break;
				}
			}

			uint8 delayIndex;
			if (d->fRepeatDelay >= 1000000)
				delayIndex = 3;
			else if (d->fRepeatDelay >= 750000)
				delayIndex = 2;
			else if (d->fRepeatDelay >= 500000)
				delayIndex = 1;
			else
				delayIndex = 0;

			uint8 param = rateIndex | (delayIndex << 5);
			kbc_dev_byte(d, kDevSetAutoRepeat, kTimeoutDevAck);
			kbc_dev_byte(d, param, kTimeoutDevAck);
			return B_OK;
		}

		case KB_SET_KEY_REPEAT_DELAY: {
			if (length < sizeof(bigtime_t))
				return B_BAD_VALUE;

			bigtime_t delay;
			status_t status = user_memcpy(&delay, buffer, sizeof(bigtime_t));
			if (status != B_OK)
				return status;

			d->fRepeatDelay = delay;
			// Re-apply the combined rate+delay to hardware.
			uint8 delayIndex;
			if (delay >= 1000000)
				delayIndex = 3;
			else if (delay >= 750000)
				delayIndex = 2;
			else if (delay >= 500000)
				delayIndex = 1;
			else
				delayIndex = 0;

			// Encode rate index from stored rate.
			static const uint16 kRateTable[] = {
				33, 37, 42, 46, 50, 54, 58, 63, 67, 75,
				83, 92, 100, 109, 116, 125, 133, 149, 167,
				182, 200, 217, 232, 250, 270, 303, 333,
				370, 400, 435, 470, 500
			};
			uint8 rateIndex = 31;
			for (int32 i = 0; i < 32; i++) {
				if (d->fRepeatRate <= kRateTable[i]) {
					rateIndex = (uint8)i;
					break;
				}
			}

			uint8 param = rateIndex | (delayIndex << 5);
			kbc_dev_byte(d, kDevSetAutoRepeat, kTimeoutDevAck);
			kbc_dev_byte(d, param, kTimeoutDevAck);
			return B_OK;
		}

		case KB_SET_KEY_REPEATING:
			return B_OK;	// hardware repeat always on

		case KB_SET_KEY_NONREPEATING:
			return B_OK;	// no-op, we use hardware repeat

		default:
			return B_UNSUPPORTED;
	}
}


device_module_info cros_ec_keyboard_device_module = {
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


//	#pragma mark -- module exports


module_dependency module_dependencies[] = {
	{ B_DEVICE_MANAGER_MODULE_NAME, (module_info**)&sDeviceManager },
	{}
};


module_info* modules[] = {
	(module_info*)&cros_ec_keyboard_driver_module,
	(module_info*)&cros_ec_keyboard_device_module,
	NULL
};


extern "C" status_t
std_ops(int32 op, ...)
{
	switch (op) {
		case B_MODULE_INIT:
			if (get_module(B_DEVICE_MANAGER_MODULE_NAME,
					(module_info**)&sDeviceManager) != B_OK)
				return B_ENTRY_NOT_FOUND;
			TRACE("cros_ec_kbd: module init\n");
			return B_OK;

		case B_MODULE_UNINIT:
			put_module(B_DEVICE_MANAGER_MODULE_NAME);
			sDeviceManager = NULL;
			TRACE("cros_ec_kbd: module uninit\n");
			return B_OK;

		default:
			break;
	}
	return B_ERROR;
}
