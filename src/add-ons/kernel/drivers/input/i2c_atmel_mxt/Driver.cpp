/*
 * Copyright 2026, Haiku, Inc. All rights reserved.
 * Distributed under the terms of the MIT License.
 */

//! Driver for Atmel maXTouch touch controllers.
// Based on Object-Based Protocol (OBP) specification for WINKY Chromebook 2


#include "Driver.h"
#include "MxtDevice.h"
#include "I2CHIDProtocol.h"

#include <ACPI.h>
#include <device_manager.h>
#include <i2c.h>

#include <lock.h>

#include <new>
#include <stdio.h>
#include <string.h>


#define I2C_ATMEL_MXT_DRIVER_NAME "drivers/input/i2c_atmel_mxt/driver_v1"
#define I2C_ATMEL_MXT_DEVICE_NAME "drivers/input/i2c_atmel_mxt/device_v1"

#define ACPI_NAME_ATMEL_MXT		"ATML0000"


static device_manager_info* sDeviceManager;
static acpi_module_info* sACPI;

DeviceList *gDeviceList = NULL;
static mutex sDriverLock;


// WINKY I2C slave address (ADDSEL pin pulled high)
#define MXT_I2C_SLAVE_ADDR	0x4B


// Device hooks (for published device node)
static status_t
i2c_atmel_mxt_init_device(void* driverCookie, void** cookie)
{
	*cookie = driverCookie;
	return B_OK;
}


static void
i2c_atmel_mxt_uninit_device(void* _cookie)
{
}


static status_t
i2c_atmel_mxt_open(void* initCookie, const char* path, int flags,
	void** _cookie)
{
	TRACE_ALWAYS("OPEN: path=%s, cookie=%p\n", path, initCookie);

	MxtDevice* device = (MxtDevice*)initCookie;
	if (!device || device->InitCheck() != B_OK)
		return B_ERROR;

	MxtDevice* devCookie = new(std::nothrow) MxtDevice(*device);
	if (devCookie == NULL)
		return B_NO_MEMORY;

	status_t result = devCookie->Open(flags);
	if (result != B_OK) {
		delete devCookie;
		return result;
	}

	*_cookie = devCookie;
	return B_OK;
}


static status_t
i2c_atmel_mxt_read(void* _cookie, off_t position, void* buffer,
	size_t* numBytes)
{
	TRACE_ALWAYS("unhandled read on i2c_atmel_mxt\n");
	*numBytes = 0;
	return B_ERROR;
}


static status_t
i2c_atmel_mxt_write(void* _cookie, off_t position, const void* buffer,
	size_t* numBytes)
{
	TRACE_ALWAYS("unhandled write on i2c_atmel_mxt\n");
	*numBytes = 0;
	return B_ERROR;
}


static status_t
i2c_atmel_mxt_control(void* _cookie, uint32 op, void* buffer, size_t length)
{
	MxtDevice* device = (MxtDevice*)_cookie;
	if (!device)
		return B_ERROR;

	TRACE("control(%p, %" B_PRIu32 ", %p, %" B_PRIuSIZE ")\n", _cookie, op,
		buffer, length);
	return device->Control(op, buffer, length);
}


static status_t
i2c_atmel_mxt_close(void* _cookie)
{
	MxtDevice* device = (MxtDevice*)_cookie;
	if (device)
		device->Close();
	return B_OK;
}


static status_t
i2c_atmel_mxt_free(void* _cookie)
{
	MxtDevice* device = (MxtDevice*)_cookie;
	TRACE("free(%p)\n", device);

	bool deleted = false;
	mutex_lock(&sDriverLock);

	if (device->IsOpen()) {
		// Another handler of this device is still open so we can't free it
	} else if (device->IsRemoved()) {
		// The parent device is removed already and none of its handlers are
		// open anymore so we can free it here
		delete device;
		deleted = true;
	}

	mutex_unlock(&sDriverLock);

	// Always delete the cookie to match i2c_elan pattern.
	// When IsRemoved() is true, we already deleted above.
	// In all other cases (IsOpen() or neither), delete here to avoid leak.
	if (!deleted)
		delete device;

	return B_OK;
}


// Driver hooks

static float
i2c_atmel_mxt_support(device_node* parent)
{
	TRACE_ALWAYS("i2c_atmel_mxt_support: node=%p\n", parent);

	// Make sure parent is really the I2C bus manager
	const char* bus;
	if (sDeviceManager->get_attr_string(parent, B_DEVICE_BUS, &bus, false))
		return -1;

	if (strcmp(bus, "i2c"))
		return 0.0;

	TRACE_ALWAYS("i2c_atmel_mxt_support: bus=%s\n", bus);

	// Check whether it's an Atmel maXTouch device
	uint64 handlePointer;
	if (sDeviceManager->get_attr_uint64(parent, ACPI_DEVICE_HANDLE_ITEM,
			&handlePointer, false) != B_OK) {
		TRACE("i2c_atmel_mxt_support found an i2c device without acpi handle\n");
		return B_ERROR;
	}

	const char* name = NULL;
	if (sDeviceManager->get_attr_string(parent, ACPI_DEVICE_HID_ITEM, &name,
			false) == B_OK && name != NULL
		&& strcmp(name, ACPI_NAME_ATMEL_MXT) == 0) {
		TRACE_ALWAYS("i2c_atmel_mxt_support: matched HID=%s\n", name);
		return 0.6;
	}

	if (sDeviceManager->get_attr_string(parent, ACPI_DEVICE_CID_ITEM, &name,
			false) == B_OK && name != NULL
		&& strcmp(name, ACPI_NAME_ATMEL_MXT) == 0) {
		TRACE_ALWAYS("i2c_atmel_mxt_support: matched CID=%s\n", name);
		return 0.6;
	}

	TRACE_ALWAYS("i2c_atmel_mxt_support: no match, HID=(%s), CID=(%s)\n",
		name ? name : "(null)",
		(sDeviceManager->get_attr_string(parent, ACPI_DEVICE_CID_ITEM, &name, false) == B_OK && name != NULL) ? name : "(null)");
	return 0.0;
}


static status_t
i2c_atmel_mxt_register_device(device_node* node)
{
	device_attr attrs[] = {
		{ B_DEVICE_PRETTY_NAME, B_STRING_TYPE,
			{ .string = "Atmel maXTouch Touchpad" }},
		{ NULL }
	};

	return sDeviceManager->register_node(node, I2C_ATMEL_MXT_DRIVER_NAME,
		attrs, NULL, NULL);
}


static status_t
i2c_atmel_mxt_init_driver(device_node* node, void** driverCookie)
{
	TRACE_ALWAYS("i2c_atmel_mxt_init_driver: node=%p\n", node);

	// Attributes are on the parent i2c/device/v1 node (set by I2CBus::RegisterDevice).
	// The node passed here is a child created by _RegisterDynamic(), so attributes
	// are inherited from parent — use searchParents=true.
	const char* hid = NULL;
	sDeviceManager->get_attr_string(node, ACPI_DEVICE_HID_ITEM, &hid, true);

	uint16 slaveAddr = 0;
	sDeviceManager->get_attr_uint16(node, I2C_DEVICE_SLAVE_ADDR_ITEM,
		&slaveAddr, true);

	TRACE_ALWAYS("i2c_atmel_mxt: matched node HID=%s, slave_addr=0x%02x\n",
		hid ? hid : "(null)", slaveAddr);

	device_node* parent;
	i2c_device_interface* i2c;
	i2c_device i2cCookie;

	parent = sDeviceManager->get_parent_node(node);
	sDeviceManager->get_driver(parent, (driver_module_info**)&i2c,
		(void**)&i2cCookie);
	sDeviceManager->put_node(parent);

	MxtDevice* mxtDevice = new(std::nothrow) MxtDevice(node, i2c, i2cCookie);
	if (mxtDevice == NULL) {
		ERROR("failed to allocate MXT device\n");
		return B_NO_MEMORY;
	}

	// Run full initialization sequence
	status_t status = mxtDevice->Initialize();
	if (status != B_OK) {
		ERROR("failed to initialize MXT device: %s\n", strerror(status));
		delete mxtDevice;
		return B_IO_ERROR;
	}

	*driverCookie = mxtDevice;
	return B_OK;
}


static void
i2c_atmel_mxt_uninit_driver(void* driverCookie)
{
	MxtDevice* device = (MxtDevice*)driverCookie;
	delete device;
}


static status_t
i2c_atmel_mxt_register_child_devices(void* cookie)
{
	MxtDevice* device = (MxtDevice*)cookie;
	if (device == NULL)
		return B_OK;

	// As devices can be un- and replugged at will, we cannot
	// simply rely on a device count. If there is just one
	// keyboard, this does not mean that it uses the 0 name.
	// There might have been two keyboards and the one using 0
	// might have been unplugged. So we just generate names
	// until we find one that is not currently in use.
	int32 index = 0;
	char pathBuffer[B_DEV_NAME_LENGTH];
	while (true) {
		sprintf(pathBuffer, "input/touchpad/" DEVICE_PATH_SUFFIX "/%" B_PRId32,
			index++);
		if (gDeviceList->FindDevice(pathBuffer) == NULL) {
			// This name is still free, use it
			device->SetPublishPath(strdup(pathBuffer));
			break;
		}
	}

	gDeviceList->AddDevice(device->PublishPath(), device);

	TRACE_ALWAYS("Publishing device at: %s\n", pathBuffer);
	status_t publishStatus = sDeviceManager->publish_device(device->Parent(), pathBuffer,
		I2C_ATMEL_MXT_DEVICE_NAME);
	if (publishStatus != B_OK) {
		ERROR("failed to publish device node: %s\n", strerror(publishStatus));
	} else {
		TRACE_ALWAYS("Device node published successfully at: /dev/%s\n", pathBuffer);
	}

	return B_OK;
}


static status_t
std_ops(int32 op, ...)
{
	switch (op) {
		case B_MODULE_INIT:
			gDeviceList = new(std::nothrow) DeviceList();
			if (gDeviceList == NULL) {
				return B_NO_MEMORY;
			}
			mutex_init(&sDriverLock, "i2c atmel mxt driver lock");
			return B_OK;
		case B_MODULE_UNINIT:
			delete gDeviceList;
			gDeviceList = NULL;
			mutex_destroy(&sDriverLock);
			return B_OK;
		default:
			break;
	}

	return B_ERROR;
}


// Driver module info
driver_module_info i2c_atmel_mxt_driver_module = {
	{
		I2C_ATMEL_MXT_DRIVER_NAME,
		0,
		&std_ops
	},

	i2c_atmel_mxt_support,
	i2c_atmel_mxt_register_device,
	i2c_atmel_mxt_init_driver,
	i2c_atmel_mxt_uninit_driver,
	i2c_atmel_mxt_register_child_devices,
	NULL,	// rescan
	NULL,	// removed
	NULL,	// suspend
	NULL,	// resume
};


// Device module info
struct device_module_info i2c_atmel_mxt_device_module = {
	{
		I2C_ATMEL_MXT_DEVICE_NAME,
		0,
		NULL
	},

	i2c_atmel_mxt_init_device,
	i2c_atmel_mxt_uninit_device,
	NULL,

	i2c_atmel_mxt_open,
	i2c_atmel_mxt_close,
	i2c_atmel_mxt_free,
	i2c_atmel_mxt_read,
	i2c_atmel_mxt_write,
	NULL,
	i2c_atmel_mxt_control,

	NULL,
	NULL
};


module_dependency module_dependencies[] = {
	{ B_DEVICE_MANAGER_MODULE_NAME, (module_info**)&sDeviceManager },
	{ B_ACPI_MODULE_NAME, (module_info**)&sACPI },
	{}
};


module_info* modules[] = {
	(module_info*)&i2c_atmel_mxt_driver_module,
	(module_info*)&i2c_atmel_mxt_device_module,
	NULL
};
