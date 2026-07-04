/*
 * Copyright 2018-2021 Haiku, Inc. All rights reserved.
 * Distributed under the terms of the MIT License.
 *
 * Authors:
 *		B Krishnan Iyer, krishnaniyer97@gmail.com
 *		Adrien Destugues, pulkomandy@pulkomandy.tk
 */
#include "mmc_bus.h"


#define	MMC_BUS_DEVICE_NAME "bus_managers/mmc_bus/device/v1"


device_manager_info* gDeviceManager = NULL;


static status_t
mmc_bus_init(device_node* node, void** _device)
{
	CALLED();
	TRACE("mmc_bus_init: node=%p\n", (void*)node);

	// Dump parent attributes
	device_node* parent = gDeviceManager->get_parent_node(node);
	if (parent) {
		TRACE("  parent: node=%p\n", (void*)parent);
		device_attr* attr = NULL;
		while (gDeviceManager->get_next_attr(parent, &attr) == B_OK && attr != NULL) {
			TRACE("    [parent] '%s' type=%d ", attr->name, attr->type);
			if (attr->type == B_STRING_TYPE) TRACE("'%s'", attr->value.string);
			else if (attr->type == B_UINT16_TYPE) TRACE("%" B_PRIu16, attr->value.ui16);
			TRACE("\n");
		}
		gDeviceManager->put_node(parent);
	}

	MMCBus* device = new(std::nothrow) MMCBus(node);
	if (device == NULL) {
		ERROR("Unable to allocate MMC bus\n");
		return B_NO_MEMORY;
	}

	status_t result = device->InitCheck();
	if (result != B_OK) {
		TRACE("failed to set up mmc bus device object: %s\n", strerror(result));
		return result;
	}

	TRACE("MMC bus object created, MMCBus*=%p\n", device);
	*_device = device;

	// Card node registration deferred until after fDriverData is set on the
	// MMC bus root node. Without this, nested probing for child drivers
	// (mmc_disk) fails because get_driver(parent) returns B_OK but NULL
	// fDriverData during init_driver execution.
	TRACE("Registering deferred card node\n");
	device->RegisterDeferredCard();

	return B_OK;
}


static void
mmc_bus_uninit(void* _device)
{
	CALLED();
	MMCBus* device = (MMCBus*)_device;
	TRACE("mmc_bus_uninit: MMCBus*=%p\n", device);
	delete device;
}


static status_t
mmc_bus_register_child(void* _device)
{
	// Nothing to do, child devices are registered by the scanning thread
	CALLED();
	return B_OK;
}


static void
mmc_bus_removed(void* _device)
{
	CALLED();
}


static float
mmc_bus_supports_parent(device_node* parent)
{
	TRACE("mmc_bus_supports_parent: node=%p\n", (void*)parent);

	// Support card child nodes — they have B_DEVICE_BUS == "mmc" and a
	// parent that is the sdhci_acpi bus node (which holds MMCBus*).
	const char* bus;
	if (gDeviceManager->get_attr_string(parent, B_DEVICE_BUS, &bus, true) != B_OK) {
		TRACE("  → no B_DEVICE_BUS attr found\n");
		return 0.0f;
	}
	TRACE("  B_DEVICE_BUS='%s'\n", bus);
	if (strcmp(bus, "mmc") != 0) {
		TRACE("  → bus mismatch, expected 'mmc'\n");
		return 0.0f;
	}
	TRACE("  → SUPPORTED (%.1f)\n", 0.8f);
	return 0.8f;
}


static status_t
mmc_bus_init_controller(device_node* node, void** _cookie)
{
	CALLED();

	TRACE("mmc_bus_init_controller: node=%p\n", (void*)node);

	// The card node's parent is the MMC bus root node. Its fDriverData holds
	// the MMCBus* created by mmc_bus_init. Retrieve it here so get_driver() on
	// this card node returns the correct MMCBus* cookie to consumers like
	// mmc_disk. This eliminates the need for child drivers to walk up the tree
	// to the SDHCI slot node — the MMCBus* is sufficient for all commands.
	device_node* parent = gDeviceManager->get_parent_node(node);
	if (parent == NULL) {
		ERROR("mmc_bus: no parent node found\n");
		return B_BAD_VALUE;
	}

	status_t status = gDeviceManager->get_driver(parent, NULL, _cookie);
	gDeviceManager->put_node(parent);
	if (status != B_OK || *_cookie == NULL) {
		ERROR("mmc_bus: could not get MMCBus* from parent node (%s)\n",
			strerror(status));
		return status;
	}

	TRACE("  → stored MMCBus* %p as driver data\n", *_cookie);
	return B_OK;
}


status_t
mmc_bus_added_device(device_node* parent)
{
	CALLED();
	TRACE("mmc_bus_added_device: parent=%p\n", (void*)parent);

	device_attr attributes[] = {
		{ B_DEVICE_BUS, B_STRING_TYPE, { .string = "mmc"}},
		{ B_DEVICE_PRETTY_NAME, B_STRING_TYPE, { .string = "MMC bus root"}},
		{ NULL }
	};

	status_t status = gDeviceManager->register_node(parent, MMC_BUS_DEVICE_NAME,
		attributes, NULL, NULL);
	TRACE("  → register_node: %s\n", strerror(status));
	return status;
}


static status_t
mmc_bus_execute_command(device_node* node, void* cookie, uint16_t rca,
	uint8_t command, uint32_t argument, uint32_t* result)
{
	TRACE("In mmc_bus_execute_command\n");

	MMCBus* bus = reinterpret_cast<MMCBus*>(cookie);

	return bus->ExecuteCommand(rca, command, argument, result);
}


static status_t
mmc_bus_do_io(device_node* node, void* cookie, uint16_t rca, uint8_t command,
	IOOperation* operation, bool offsetAsSectors)
{
	MMCBus* bus = reinterpret_cast<MMCBus*>(cookie);

	return bus->DoIO(rca, command, operation, offsetAsSectors);
}


static status_t
mmc_bus_do_io_adma2(device_node* node, void* cookie, uint16_t rca,
	uint8_t command, uint32_t argument, uint16_t transfer_mode,
	mmc_adma2_descriptor* descriptor_table, uint32_t entry_count)
{
	MMCBus* bus = reinterpret_cast<MMCBus*>(cookie);

	return bus->DoIOADMA2(rca, command, argument, transfer_mode,
		descriptor_table, entry_count);
}


static status_t
mmc_bus_read_ext_csd(device_node* node, void* cookie, uint16_t rca,
	uint8_t* buffer)
{
	MMCBus* bus = reinterpret_cast<MMCBus*>(cookie);

	return bus->ReadExtCsd(rca, buffer);
}


static void
mmc_bus_set_width(device_node* node, void* cookie, int width)
{
	MMCBus* bus = reinterpret_cast<MMCBus*>(cookie);

	bus->SetBusWidth(width);
}


static status_t
mmc_bus_set_clock(device_node* node, void* cookie, uint32_t kilohertz)
{
	MMCBus* bus = reinterpret_cast<MMCBus*>(cookie);

	bus->SetClock(kilohertz);
	return B_OK;
}


static status_t
std_ops(int32 op, ...)
{
	switch (op) {
		case B_MODULE_INIT:
			// Nothing to do
		case B_MODULE_UNINIT:
			return B_OK;

		default:
			break;
	}

	return B_ERROR;
}


driver_module_info mmc_bus_device_module = {
	{
		MMC_BUS_DEVICE_NAME,
		0,
		std_ops
	},
	NULL, // supported devices
	NULL, // register node
	mmc_bus_init,
	mmc_bus_uninit,
	mmc_bus_register_child,
	NULL, // rescan
	mmc_bus_removed,
	NULL, // suspend
	NULL // resume
};


mmc_device_interface mmc_bus_controller_module = {
	{
		{
			MMC_BUS_MODULE_NAME,
			0,
			&std_ops
		},

		mmc_bus_supports_parent, // supported devices
		mmc_bus_added_device,    // register_device (for bus root nodes)
		mmc_bus_init_controller, // init_driver — stores MMCBus* as driver data
		NULL,                    // register_child_devices
		NULL,                    // rescan
		NULL                     // device_removed
	},
	mmc_bus_execute_command,
	mmc_bus_do_io,
	mmc_bus_do_io_adma2,
	mmc_bus_read_ext_csd,
	mmc_bus_set_width,
	mmc_bus_set_clock
};


module_dependency module_dependencies[] = {
	{ B_DEVICE_MANAGER_MODULE_NAME, (module_info **)&gDeviceManager },
	{}
};


module_info* modules[] = {
	(module_info*)&mmc_bus_controller_module,
	(module_info*)&mmc_bus_device_module,
	NULL
};
