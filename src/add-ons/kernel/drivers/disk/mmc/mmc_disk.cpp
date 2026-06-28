/*
 * Copyright 2018-2021 Haiku, Inc. All rights reserved.
 * Copyright 2020, Viveris Technologies.
 * Distributed under the terms of the MIT License.
 *
 * Authors:
 *		B Krishnan Iyer, krishnaniyer97@gmail.com
 *		Adrien Destugues, pulkomandy@pulkomandy.tk
 */

#include <new>

#include <ctype.h>
#include <inttypes.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#include "mmc_disk.h"
#include "mmc_icon.h"
#include "mmc.h"

#include <drivers/device_manager.h>
#include <drivers/KernelExport.h>
#include <drivers/Drivers.h>
#include <kernel/OS.h>
#include <util/fs_trim_support.h>

#include <AutoDeleter.h>


#define TRACE_MMC_DISK
#ifdef TRACE_MMC_DISK
#	define TRACE(x...) dprintf("\33[33mmmc_disk:\33[0m " x)
#else
#	define TRACE(x...) ;
#endif
#define ERROR(x...)			dprintf("\33[33mmmc_disk:\33[0m " x)
#define CALLED() 			TRACE("CALLED %s\n", __PRETTY_FUNCTION__)

#define MMC_DISK_DRIVER_MODULE_NAME "drivers/disk/mmc/mmc_disk/driver_v1"
#define MMC_DISK_DEVICE_MODULE_NAME "drivers/disk/mmc/mmc_disk/device_v1"
#define MMC_DEVICE_ID_GENERATOR "mmc/device_id"


static const uint32 kBlockSize = 512; // FIXME get it from the CSD

static device_manager_info* sDeviceManager;


// ============================================================================
// mmc_disk_csd — decodes a CMD9 response (128-bit CSD register).
// The SDHCI controller writes the 128-bit CSD directly into this struct.
// On little-endian x86_64, bits[0] = first 8 bytes, bits[1] = next 8 bytes.
// Bit positions match the master branch's proven extraction logic.
// ============================================================================

struct mmc_disk_csd {
	// 128-bit CSD register — controller writes directly into this buffer.
	uint64 bits[2];

	// CSD structure version: 0 = V1.0 (SDSC), 1 = V2.0 (SDHC/SDXC)
	uint8 structure_version() const { return bits[1] >> 54; }

	// Max read data block length: 2^read_bl_len bytes
	uint8 read_bl_len() const { return (bits[1] >> 8) & 0xF; }

	// Device size factor — encoding differs by CSD version.
	// V1 (SDSC): 12-bit field spanning bits[0]:[54:61] | bits[1]:[0:1]
	// V2 (SDHC): 22-bit field in bits[0]:[40:61]
	uint32 c_size() const
	{
		if (structure_version() == 0)
			return ((bits[0] >> 54) & 0x3FF) | ((bits[1] & 0x3) << 10);
		// SDHC: C_SIZE is 22 bits, capacity = (C_SIZE + 1) × 512 KB
		return (bits[0] >> 40) & 0x3FFFFF;
	}

	// Device size multiplier — only used for CSD V1 (SDSC).
	// For V2+ this field is not present; we return 8 as a sentinel.
	uint8 c_size_mult() const
	{
		if (structure_version() == 0)
			return (bits[0] >> 39) & 0x7;
		return 8;
	}
};


// ============================================================================
// mmc_disk_ext_csd — decodes EXT_CSD byte fields from MMC_SEND_EXT_CSD (CMD8).
// Only stores the fields we need for geometry computation.
// ============================================================================

struct mmc_disk_ext_csd {
	uint8 data[512];

	// SEC_COUNT field — bytes [215:212] (little-endian uint32_t).
	// Per JESD84-B50.1 §7.4.48: LSB is byte [212], capacity = SEC_COUNT × 512 bytes.
	uint32_t sec_count() const
	{
		return static_cast<uint32_t>(data[212])
		     | (static_cast<uint32_t>(data[213]) << 8)
		     | (static_cast<uint32_t>(data[214]) << 16)
		     | (static_cast<uint32_t>(data[215]) << 24);
	}

	uint8 ext_csd_revision() const { return data[192]; }
};


// ============================================================================
// compute_geometry_from_csd — computes device_geometry from a CSD register.
//
// SDHC/SDXC (CSD V2): capacity = (C_SIZE + 1) × 512 KB (spec §5.3.3)
// SDSC  (CSD V1): capacity = (C_SIZE + 1) × MULT × 2^READ_BL_LEN
//                  where MULT = 2^(C_SIZE_MULT + 2)
// ============================================================================

static status_t
compute_geometry_from_csd(const mmc_disk_csd& csd, card_type type,
	device_geometry* geometry)
{
	uint8 ver = csd.structure_version();

	if (ver > 2) {
		ERROR("Unknown CSD version %d — cannot compute geometry\n", ver);
		return B_NOT_SUPPORTED;
	}

	geometry->device_type = B_DISK;
	geometry->removable = true;
	geometry->read_only = false;
	geometry->write_once = false;

	uint32 cSize = csd.c_size();

	if (type == CARD_TYPE_SDHC || ver >= 1) {
		// SDHC/SDXC: C_SIZE encodes capacity in 512 KB units.
		// capacity = (C_SIZE + 1) × 512 × 1024 bytes
		geometry->bytes_per_sector = 512;
		geometry->sectors_per_track = cSize + 1;
		geometry->cylinder_count = 1;
		geometry->head_count = 1024;
	} else {
		// SDSC (CSD V1): CHS-style formula.
		// capacity = (C_SIZE + 1) × 2^(C_SIZE_MULT + 2) × 2^READ_BL_LEN
		geometry->bytes_per_sector = 1 << csd.read_bl_len();
		geometry->sectors_per_track = cSize + 1;
		geometry->cylinder_count = 1 << (csd.c_size_mult() + 2);
		geometry->head_count = 1;
	}

	return B_OK;
}


// ============================================================================
// compute_geometry_from_ext_csd — computes device_geometry from EXT_CSD.
// Per JESD84-B50.1 §7.4.48: SEC_COUNT [215:212], little-endian, capacity = SEC_COUNT × 512.
// ============================================================================

static status_t
compute_geometry_from_ext_csd(const mmc_disk_ext_csd& extCsd,
	device_geometry* geometry)
{
	geometry->device_type = B_DISK;
	geometry->removable = false; // eMMC is embedded
	geometry->read_only = false;
	geometry->write_once = false;
	geometry->bytes_per_sector = 512;

	// SEC_COUNT [215:212]: little-endian sector count.
	// Device density = SEC_COUNT × 512 bytes (§7.4.48).
	uint32 capacitySectors = extCsd.sec_count();

	// Use conventional CHS values for large devices.
	geometry->sectors_per_track = 63;
	geometry->head_count = 16;
	geometry->cylinder_count = static_cast<uint32>(capacitySectors / (63 * 16));

	TRACE("EXT_CSD SEC_COUNT: %" PRIu32 " sectors (%" PRIu64 " bytes)\n",
		capacitySectors,
		static_cast<uint64>(static_cast<off_t>(capacitySectors) * geometry->bytes_per_sector));

	return B_OK;
}


static float
mmc_disk_supports_device(device_node* parent)
{
	// Filter all devices that are not on an MMC bus
	const char* bus;
	if (sDeviceManager->get_attr_string(parent, B_DEVICE_BUS, &bus,
			true) != B_OK)
		return -1;

	if (strcmp(bus, "mmc") != 0)
		return 0.0;

	CALLED();

	// Filter all devices that are not of the known types
	uint8_t deviceType;
	if (sDeviceManager->get_attr_uint8(parent, kMmcTypeAttribute,
			&deviceType, true) != B_OK)
	{
		ERROR("Could not get device type\n");
		return -1;
	}

	switch (deviceType) {
		case CARD_TYPE_SD:
			TRACE("SD card found, parent: %p\n", parent);
			break;
		case CARD_TYPE_SDHC:
			TRACE("SDHC card found, parent: %p\n", parent);
			break;
		case CARD_TYPE_MMC:
		case CARD_TYPE_MMC_EXTENDED_CAPACITY:
			TRACE("MMC/eMMC card found, parent: %p\n", parent);
			break;
		case CARD_TYPE_SDIO:
			// Ignore silently, since it is not mass storage and should be
			// handled by other drivers
			return 0.0;
		default:
			return 0.0;
	}

	return 0.8;
}


static status_t
mmc_disk_register_device(device_node* node)
{
	CALLED();

	device_attr attrs[] = {
		{ B_DEVICE_PRETTY_NAME, B_STRING_TYPE, { .string = "SD Card" }},
		{ NULL }
	};

	return sDeviceManager->register_node(node, MMC_DISK_DRIVER_MODULE_NAME,
		attrs, NULL, NULL);
}


static status_t
mmc_disk_execute_iorequest(void* data, IOOperation* operation)
{
	mmc_disk_driver_info* info = (mmc_disk_driver_info*)data;
	status_t error;

	uint8_t command;
	if (operation->IsWrite())
		command = SD_WRITE_MULTIPLE_BLOCKS;
	else
		command = SD_READ_MULTIPLE_BLOCKS;
	error = info->mmc->do_io(info->parent, info->parentCookie, info->rca,
		command, operation, (info->flags & kIoCommandOffsetAsSectors) != 0);

	if (error != B_OK) {
		info->scheduler->OperationCompleted(operation, error, 0);
		return error;
	}

	info->scheduler->OperationCompleted(operation, B_OK, operation->Length());
	return B_OK;
}


static status_t
mmc_block_get_geometry(mmc_disk_driver_info* info, device_geometry* geometry)
{
	TRACE("Get geometry\n");

	if (info->geometry.bytes_per_sector != 0) {
		// Geometry already populated by init_driver — just copy it.
		memcpy(geometry, &info->geometry, sizeof(device_geometry));
		TRACE("Geometry already set: %" PRIu64 " bytes\n",
			static_cast<uint64>(info->DeviceSize()));
		return B_OK;
	}

	// Fallback: compute geometry from hardware. This should rarely be needed
	// since init_driver now reads CSD/EXT_CSD directly for all card types.
	switch (info->cardType) {
		case CARD_TYPE_SD:
		case CARD_TYPE_SDHC:
		case CARD_TYPE_MMC: {
			mmc_disk_csd csd;
			status_t error = info->mmc->execute_command(info->parent,
				info->parentCookie, 0, SEND_CSD,
				static_cast<uint32>(info->rca) << 16,
				reinterpret_cast<uint32*>(&csd));
			if (error != B_OK) {
				TRACE("Could not get CSD! %s\n", strerror(error));
				return error;
			}

			TRACE("CSD: %" PRIx64 " %" PRIx64 "\n",
				csd.bits[0], csd.bits[1]);

			return compute_geometry_from_csd(csd, static_cast<card_type>(info->cardType), geometry);
		}

		case CARD_TYPE_MMC_EXTENDED_CAPACITY: {
			mmc_disk_ext_csd extCsd;
			memset(&extCsd, 0, sizeof(extCsd));

			status_t error = info->mmc->execute_command(info->parent,
				info->parentCookie, 0, MMC_SEND_EXT_CSD,
				static_cast<uint32>(info->rca) << 16 | 236,
				reinterpret_cast<uint32*>(&extCsd.data));
			if (error != B_OK) {
				TRACE("Could not get EXT_CSD! %s\n", strerror(error));
				return error;
			}

			return compute_geometry_from_ext_csd(extCsd, geometry);
		}

		default:
			ERROR("Unknown card type %d for geometry fallback\n", info->cardType);
			return B_BAD_DATA;
	}
}


static status_t
mmc_disk_init_driver(device_node* node, void** cookie)
{
	CALLED();
	mmc_disk_driver_info* info = (mmc_disk_driver_info*)malloc(
		sizeof(mmc_disk_driver_info));

	if (info == NULL)
		return B_NO_MEMORY;

	memset(info, 0, sizeof(*info));

	info->node = node;

	// Get the parent (card) node. The card's driver module (mmc_bus_controller_module)
	// was initialized by mmc_bus_init_controller which stored MMCBus* as fDriverData.
	device_node* parent = sDeviceManager->get_parent_node(node);
	if (parent == NULL) {
		ERROR("MMC disk: parent node is NULL\n");
		free(info);
		return B_BAD_VALUE;
	}
	info->parent = parent;

	// Get the mmc_device_interface AND its cookie (MMCBus*) from the card's driver.
	// The cookie was stored by mmc_bus_init_controller which read MMCBus* from the
	// MMC bus root node's fDriverData. This eliminates the need to walk up to the
	// SDHCI slot node — MMCBus* is all we need for commands and I/O.
	void* driverCookie = NULL;
	status_t result = sDeviceManager->get_driver(parent,
			reinterpret_cast<driver_module_info**>(static_cast<void*>(&info->mmc)),
			&driverCookie);
	if (result != B_OK || info->mmc == NULL) {
		ERROR("MMC disk: could not get mmc_device_interface from parent node (%s)\n",
			strerror(result));
		sDeviceManager->put_node(parent);
		free(info);
		return result;
	}

	if (driverCookie == NULL) {
		ERROR("MMC disk: card node has no driver cookie (mmc_bus_init_controller failed?)\n");
		sDeviceManager->put_node(parent);
		free(info);
		return B_BAD_VALUE;
	}

	info->parentCookie = driverCookie;

	if (sDeviceManager->get_attr_uint16(node, kMmcRcaAttribute, &info->rca,
			true) != B_OK) {
		TRACE("MMC card node has no RCA attribute\n");
		sDeviceManager->put_node(info->parent);
		free(info);
		return B_BAD_DATA;
	}

	uint8_t deviceType;
	if (sDeviceManager->get_attr_uint8(node, kMmcTypeAttribute,
			&deviceType, true) != B_OK) {
		ERROR("Could not get device type\n");
		sDeviceManager->put_node(info->parent);
		free(info);
		return B_BAD_DATA;
	}

	info->cardType = deviceType;

	// SD and MMC cards use byte offsets for IO commands, later ones (SDHC,
	// SDXC, ...) use sectors.
	if (deviceType == CARD_TYPE_SD || deviceType == CARD_TYPE_MMC)
		info->flags = 0;
	else
		info->flags = kIoCommandOffsetAsSectors;

	status_t error;

	static const uint32 kDMAResourceBufferCount			= 16;
	static const uint32 kDMAResourceBounceBufferCount	= 16;

	info->dmaResource = new(std::nothrow) DMAResource;
	if (info->dmaResource == NULL) {
		TRACE("Failed to allocate DMA resource");
		sDeviceManager->put_node(info->parent);
		free(info);
		return B_NO_MEMORY;
	}

	error = info->dmaResource->Init(info->node, kBlockSize,
		kDMAResourceBufferCount, kDMAResourceBounceBufferCount);
	if (error != B_OK) {
		TRACE("Failed to init DMA resource");
		delete info->dmaResource;
		sDeviceManager->put_node(info->parent);
		free(info);
		return error;
	}

	info->scheduler = new(std::nothrow) IOSchedulerSimple(info->dmaResource);
	if (info->scheduler == NULL) {
		TRACE("Failed to allocate scheduler");
		delete info->dmaResource;
		sDeviceManager->put_node(info->parent);
		free(info);
		return B_NO_MEMORY;
	}

	error = info->scheduler->Init("mmc storage");
	if (error != B_OK) {
		TRACE("Failed to init scheduler");
		delete info->scheduler;
		delete info->dmaResource;
		sDeviceManager->put_node(info->parent);
		free(info);
		return error;
	}
	info->scheduler->SetCallback(&mmc_disk_execute_iorequest, info);

	memset(&info->geometry, 0, sizeof(info->geometry));

	// Read CSD or EXT_CSD directly to compute geometry. This is the authoritative
	// source — no cached attributes, no endianness confusion from attribute round-trips.
	switch (info->cardType) {
		case CARD_TYPE_SD:
		case CARD_TYPE_SDHC:
		case CARD_TYPE_MMC: {
			// Read CSD register via CMD9 for SD/SDHC/MMC cards.
			mmc_disk_csd csd;
			status_t status = info->mmc->execute_command(info->parent,
				info->parentCookie, 0, SEND_CSD,
				static_cast<uint32>(info->rca) << 16,
				reinterpret_cast<uint32*>(&csd));
			if (status != B_OK) {
				ERROR("Failed to read CSD: %s\n", strerror(status));
				sDeviceManager->put_node(info->parent);
				delete info->scheduler;
				delete info->dmaResource;
				free(info);
				return status;
			}

			TRACE("CSD: %" PRIx64 " %" PRIx64 "\n",
				csd.bits[0], csd.bits[1]);
			TRACE("CSD parsed: struct_ver=%u, read_bl_len=%u, c_size=%u, "
				"c_size_mult=%u\n",
				csd.structure_version(), csd.read_bl_len(),
				csd.c_size(), csd.c_size_mult());

			status = compute_geometry_from_csd(csd, static_cast<card_type>(info->cardType),
				&info->geometry);
			if (status != B_OK) {
				ERROR("Cannot compute geometry from CSD: %s\n", strerror(status));
				sDeviceManager->put_node(info->parent);
				delete info->scheduler;
				delete info->dmaResource;
				free(info);
				return status;
			}

			TRACE("Geometry from CSD: bps=%u spt=%u cyl=%u head=%u "
				"devsize=%" PRIu64 "\n",
				info->geometry.bytes_per_sector,
				info->geometry.sectors_per_track,
				info->geometry.cylinder_count,
				info->geometry.head_count,
				static_cast<uint64>(info->DeviceSize()));
			break;
		}

		case CARD_TYPE_MMC_EXTENDED_CAPACITY: {
			// eMMC EXT_CAPACITY: read EXT_CSD via CMD8 (512-byte data read).
			// Per spec Section 12.1 step 8: must use data phase, not execute_command.
			mmc_disk_ext_csd extCsd;
			memset(&extCsd, 0, sizeof(extCsd));

			status_t status = info->mmc->read_ext_csd(info->parent,
				info->parentCookie, info->rca, extCsd.data);
			if (status != B_OK) {
				ERROR("Failed to read EXT_CSD: %s\n", strerror(status));
				sDeviceManager->put_node(info->parent);
				delete info->scheduler;
				delete info->dmaResource;
				free(info);
				return status;
			}

			TRACE("EXT_CSD rev: %d, SEC_COUNT bytes [212-215]: %" PRIx8 " %" PRIx8
				" %" PRIx8 " %" PRIx8 "\n", extCsd.ext_csd_revision(),
				extCsd.data[212], extCsd.data[213], extCsd.data[214],
				extCsd.data[215]);
			// Dump raw EXT_CSD: SEC_COUNT [215:212] (LE), EXT_CSD_REV [192].
			TRACE("EXT_CSD raw [208-224]: ");
			for (int i = 208; i <= 224; i++)
				TRACE("%02x ", extCsd.data[i]);
			TRACE("\n");
			// Also dump old (wrong) range for comparison.
			TRACE("EXT_CSD raw [232-248]: ");
			for (int i = 232; i <= 248; i++)
				TRACE("%02x ", extCsd.data[i]);
			TRACE("\n");

			status = compute_geometry_from_ext_csd(extCsd, &info->geometry);
			if (status != B_OK) {
				ERROR("Cannot compute geometry from EXT_CSD: %s\n", strerror(status));
				sDeviceManager->put_node(info->parent);
				delete info->scheduler;
				delete info->dmaResource;
				free(info);
				return status;
			}

			TRACE("Geometry from EXT_CSD: bps=%u spt=%u cyl=%u head=%u "
				"devsize=%" PRIu64 "\n",
				info->geometry.bytes_per_sector,
				info->geometry.sectors_per_track,
				info->geometry.cylinder_count,
				info->geometry.head_count,
				static_cast<uint64>(info->DeviceSize()));
			break;
		}

		default:
			ERROR("Unknown card type %d — cannot compute geometry\n",
				info->cardType);
			sDeviceManager->put_node(info->parent);
			delete info->scheduler;
			delete info->dmaResource;
			free(info);
			return B_BAD_DATA;
	}

	TRACE("MMC card device initialized for RCA %x, size: %" PRIu64 " bytes\n",
		info->rca, static_cast<uint64>(info->DeviceSize()));
	*cookie = info;
	return B_OK;
}


static void
mmc_disk_uninit_driver(void* _cookie)
{
	CALLED();
	mmc_disk_driver_info* info = (mmc_disk_driver_info*)_cookie;
	delete info->scheduler;
	delete info->dmaResource;
	sDeviceManager->put_node(info->parent);
	free(info);
}


static status_t
mmc_disk_register_child_devices(void* _cookie)
{
	CALLED();
	mmc_disk_driver_info* info = (mmc_disk_driver_info*)_cookie;

	// Guard: if parentCookie is NULL, init_driver failed or was interrupted.
	if (info->parentCookie == NULL) {
		TRACE("mmc_disk_register_child_devices: parentCookie is NULL, aborting\n");
		return B_BAD_VALUE;
	}

	status_t status;

	int32 id = sDeviceManager->create_id(MMC_DEVICE_ID_GENERATOR);
	if (id < 0)
		return id;

	char name[64];
	snprintf(name, sizeof(name), "disk/mmc/%" B_PRId32 "/raw", id);

	status = sDeviceManager->publish_device(info->node, name,
		MMC_DISK_DEVICE_MODULE_NAME);

	return status;
}


//	#pragma mark - device module API


static status_t
mmc_block_init_device(void* _info, void** _cookie)
{
	CALLED();

	// No additional context, so just reuse the same data as the disk device
	mmc_disk_driver_info* info = (mmc_disk_driver_info*)_info;
	*_cookie = info;

	// Note: it is not possible to execute commands here, because this is called
	// with the mmc_bus locked for enumeration (and still using slow clock).

	return B_OK;
}


static void
mmc_block_uninit_device(void* _cookie)
{
	CALLED();
	//mmc_disk_driver_info* info = (mmc_disk_driver_info*)_cookie;

	// TODO cleanup whatever is relevant
}


static status_t
mmc_block_open(void* _info, const char* path, int openMode, void** _cookie)
{
	//CALLED();
	mmc_disk_driver_info* info = (mmc_disk_driver_info*)_info;

	// allocate cookie
	mmc_disk_handle* handle = new(std::nothrow) mmc_disk_handle;
	*_cookie = handle;
	if (handle == NULL)
		return B_NO_MEMORY;

	handle->info = info;

	if (handle->info->geometry.bytes_per_sector == 0) {
		status_t error = mmc_block_get_geometry(handle->info,
			&handle->info->geometry);
		if (error != B_OK) {
			TRACE("Failed to get disk capacity");
			delete handle;
			*_cookie = NULL;
			return error;
		}
	}

	return B_OK;
}


static status_t
mmc_block_close(void* cookie)
{
	//mmc_disk_handle* handle = (mmc_disk_handle*)cookie;
	//CALLED();

	return B_OK;
}


static status_t
mmc_block_free(void* cookie)
{
	//CALLED();
	mmc_disk_handle* handle = (mmc_disk_handle*)cookie;

	delete handle;
	return B_OK;
}


static status_t
mmc_block_read(void* cookie, off_t position, void* buffer, size_t* _length)
{
	//CALLED();
	mmc_disk_handle* handle = (mmc_disk_handle*)cookie;

	size_t length = *_length;
	if (position >= handle->info->DeviceSize())
		return ERANGE;
	if ((position + (off_t)length) > handle->info->DeviceSize())
		length = (handle->info->DeviceSize() - position);

	IORequest request;
	status_t status = request.Init(position, (addr_t)buffer, length, false, 0);
	if (status != B_OK)
		return status;

	status = handle->info->scheduler->ScheduleRequest(&request);
	if (status != B_OK)
		return status;

	status = request.Wait(0, 0);
	*_length = request.TransferredBytes();
	return status;
}


static status_t
mmc_block_write(void* cookie, off_t position, const void* buffer,
	size_t* _length)
{
	//CALLED();
	mmc_disk_handle* handle = (mmc_disk_handle*)cookie;

	size_t length = *_length;
	if (position >= handle->info->DeviceSize())
		return ERANGE;
	if ((position + (off_t)length) > handle->info->DeviceSize())
		length = (handle->info->DeviceSize() - position);

	IORequest request;
	status_t status = request.Init(position, (addr_t)buffer, length, true, 0);
	if (status != B_OK)
		return status;

	status = handle->info->scheduler->ScheduleRequest(&request);
	if (status != B_OK)
		return status;

	status = request.Wait(0, 0);
	*_length = request.TransferredBytes();
	return status;
}


static status_t
mmc_block_io(void* cookie, io_request* request)
{
	//CALLED();
	mmc_disk_handle* handle = (mmc_disk_handle*)cookie;

	if ((request->Offset() + (off_t)request->Length()) > handle->info->DeviceSize())
		return ERANGE;

	return handle->info->scheduler->ScheduleRequest(request);
}


static status_t
mmc_block_trim(mmc_disk_driver_info* info, fs_trim_data* trimData)
{
	enum {
		kEraseModeErase = 0, // force to actually erase the data
		kEraseModeDiscard = 1,
			// just mark the data as unused for internal wear leveling
			// algorithms
		kEraseModeFullErase = 2, // erase the whole card
	};
	TRACE("trim_device()\n");

	trimData->trimmed_size = 0;

	const off_t deviceSize = info->DeviceSize(); // in bytes
	if (deviceSize < 0)
		return B_BAD_VALUE;

	STATIC_ASSERT(sizeof(deviceSize) <= sizeof(uint64));
	ASSERT(deviceSize >= 0);

	// Do not trim past device end
	for (uint32 i = 0; i < trimData->range_count; i++) {
		uint64 offset = trimData->ranges[i].offset;
		uint64& size = trimData->ranges[i].size;

		if (offset >= (uint64)deviceSize)
			return B_BAD_VALUE;
		size = min_c(size, (uint64)deviceSize - offset);
	}

	uint64 trimmedSize = 0;
	status_t result = B_OK;
	for (uint32 i = 0; i < trimData->range_count; i++) {
		uint64 offset = trimData->ranges[i].offset;
		uint64 length = trimData->ranges[i].size;

		// Round up offset and length to multiple of the sector size
		// The offset is rounded up, so some space may be left
		// (not trimmed) at the start of the range.
		offset = ROUNDUP(offset, kBlockSize);
		// Adjust the length for the possibly skipped range
		length -= offset - trimData->ranges[i].offset;
		// The length is rounded down, so some space at the end may also
		// be left (not trimmed).
		length &= ~(kBlockSize - 1);

		if (length == 0)
			continue;

		TRACE("trim %" B_PRIu64 " bytes from %" B_PRIu64 "\n",
			length, offset);

		ASSERT(offset % kBlockSize == 0);
		ASSERT(length % kBlockSize == 0);

		if ((info->flags & kIoCommandOffsetAsSectors) != 0) {
			offset /= kBlockSize;
			length /= kBlockSize;
		}

		// Parameter of execute_command is uint32_t
		if (offset > UINT32_MAX
			|| length > UINT32_MAX - offset) {
			result = B_BAD_VALUE;
			break;
		}

		uint32_t response;
		result = info->mmc->execute_command(info->parent, info->parentCookie,
			info->rca, SD_ERASE_WR_BLK_START, offset, &response);
		if (result != B_OK)
			break;
		result = info->mmc->execute_command(info->parent, info->parentCookie,
			info->rca, SD_ERASE_WR_BLK_END, offset + length, &response);
		if (result != B_OK)
			break;
		result = info->mmc->execute_command(info->parent, info->parentCookie,
			info->rca, SD_ERASE, kEraseModeDiscard, &response);
		if (result != B_OK)
			break;

		trimmedSize += (info->flags & kIoCommandOffsetAsSectors) != 0
			? length * kBlockSize : length;
	}

	trimData->trimmed_size = trimmedSize;

	return result;
}


static status_t
mmc_block_ioctl(void* cookie, uint32 op, void* buffer, size_t length)
{
	mmc_disk_handle* handle = (mmc_disk_handle*)cookie;
	mmc_disk_driver_info* info = handle->info;

	switch (op) {
		case B_GET_MEDIA_STATUS:
		{
			if (buffer == NULL || length < sizeof(status_t))
				return B_BAD_VALUE;

			status_t status = B_OK;
			return user_memcpy(buffer, &status, sizeof(status_t));
		}

		case B_GET_DEVICE_SIZE:
		{
			// Legacy ioctl, use B_GET_GEOMETRY

			uint64_t size = info->DeviceSize();
			if (size > SIZE_MAX)
				return B_NOT_SUPPORTED;
			size_t size32 = size;
			return user_memcpy(buffer, &size32, sizeof(size_t));
		}

		case B_GET_GEOMETRY:
		{
			if (buffer == NULL || length > sizeof(device_geometry))
				return B_BAD_VALUE;

			return user_memcpy(buffer, &info->geometry, length);
		}

		case B_GET_ICON_NAME:
			return user_strlcpy((char*)buffer, "devices/drive-harddisk",
				B_FILE_NAME_LENGTH);

		case B_GET_VECTOR_ICON:
		{
			// TODO: take device type into account!
			device_icon iconData;
			if (length != sizeof(device_icon))
				return B_BAD_VALUE;
			if (user_memcpy(&iconData, buffer, sizeof(device_icon)) != B_OK)
				return B_BAD_ADDRESS;

			if (iconData.icon_size >= (int32)sizeof(kDriveIcon)) {
				if (user_memcpy(iconData.icon_data, kDriveIcon,
						sizeof(kDriveIcon)) != B_OK)
					return B_BAD_ADDRESS;
			}

			iconData.icon_size = sizeof(kDriveIcon);
			return user_memcpy(buffer, &iconData, sizeof(device_icon));
		}

		case B_TRIM_DEVICE:
		{
			// We know the buffer is kernel-side because it has been
			// preprocessed in devfs
			return mmc_block_trim(info, (fs_trim_data*)buffer);
		}

		/*case B_FLUSH_DRIVE_CACHE:
			return synchronize_cache(info);*/
	}

	return B_DEV_INVALID_IOCTL;
}


module_dependency module_dependencies[] = {
	{B_DEVICE_MANAGER_MODULE_NAME, (module_info**)&sDeviceManager},
	{}
};


// The "block device" associated with the device file. It can be open()
// multiple times, each allocating an mmc_disk_handle. It does not interact
// with the hardware directly, instead it forwards all IO requests to the
// disk driver through the IO scheduler.
struct device_module_info sMMCBlockDevice = {
	{
		MMC_DISK_DEVICE_MODULE_NAME,
		0,
		NULL
	},

	mmc_block_init_device,
	mmc_block_uninit_device,
	NULL, // remove,

	mmc_block_open,
	mmc_block_close,
	mmc_block_free,
	mmc_block_read,
	mmc_block_write,
	mmc_block_io,
	mmc_block_ioctl,

	NULL,	// select
	NULL,	// deselect
};


// Driver for the disk devices itself. This is paired with an
// mmc_disk_driver_info instanciated once per device. Handles the actual disk
// I/O operations
struct driver_module_info sMMCDiskDriver = {
	{
		MMC_DISK_DRIVER_MODULE_NAME,
		0,
		NULL
	},
	mmc_disk_supports_device,
	mmc_disk_register_device,
	mmc_disk_init_driver,
	mmc_disk_uninit_driver,
	mmc_disk_register_child_devices,
	NULL, // mmc_disk_rescan_child_devices,
	NULL,
};


module_info* modules[] = {
	(module_info*)&sMMCDiskDriver,
	(module_info*)&sMMCBlockDevice,
	NULL
};
