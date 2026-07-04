/*
 * Copyright 2019-2020, Haiku, Inc. All Rights Reserved.
 * Distributed under the terms of the MIT License.
 *
 * Authors:
 *		Adrien Destugues, pulkomandy@pulkomandy.tk
 */
#ifndef _MMC_H
#define _MMC_H


#include <device_manager.h>


#define MMC_BUS_MODULE_NAME "bus_managers/mmc/driver_v1"


struct IOOperation;

typedef enum card_type {
	CARD_TYPE_UNKNOWN,
	CARD_TYPE_MMC,
	CARD_TYPE_MMC_EXTENDED_CAPACITY,
	CARD_TYPE_SD,
	CARD_TYPE_SDHC,
	CARD_TYPE_UHS1,
	CARD_TYPE_UHS2,
	CARD_TYPE_SDIO
} card_type;


// Commands for SD/eMMC cards defined in:
// SD: Physical Layer Simplified Specification Version 8.00
// eMMC: JEDEC Standard No. 84-B51. Sec 6.10.4
//
// They are in the common .h file for the mmc stack because the SDHCI driver
// currently needs to map them to the corresponding expected response types.
//
// TODO maybe it would be simpler to have the upper layers (the bus manager and mmc_disk) specify
// the expected response type when sending a command. This would avoid hardcoding command types
// and the corresponding response types in the command sending code.
//
// When the commands are specific to SD or MMC types, the constant is named with the corresponding
// prefix.
enum SD_COMMANDS {
	// Basic commands, class 0
	GO_IDLE_STATE = 0,
	MMC_SEND_OP_COND = 1,
	ALL_SEND_CID = 2,
	SD_SEND_RELATIVE_ADDR = 3,
	MMC_SET_RELATIVE_ADDR = 3,
	MMC_SWITCH = 6, // Same command number as SD_SET_BUS_WIDTH, but this one is not an ACMD
	SELECT_DESELECT_CARD = 7,
	SD_SEND_IF_COND = 8,
	MMC_SEND_EXT_CSD = 8,
	SEND_CSD = 9,
	SD_STOP_TRANSMISSION = 12,

	// Block oriented read and write commands, class 2
	SD_READ_SINGLE_BLOCK = 17,
	SD_READ_MULTIPLE_BLOCKS = 18,

	SD_WRITE_SINGLE_BLOCK = 24,
	SD_WRITE_MULTIPLE_BLOCKS = 25,

	// Erase commands, class 5
	SD_ERASE_WR_BLK_START = 32,
	SD_ERASE_WR_BLK_END = 33,
	SD_ERASE = 38,

	// Application specific commands, class 8
	SD_APP_CMD = 55,

	// I/O mode commands, class 9
	SD_IO_ABORT = 52,
};


// Application commands are sent with a prefix CMD55 (SD_APP_CMD)
enum SDHCI_APPLICATION_COMMANDS {
	SD_SET_BUS_WIDTH = 6,
	SD_SEND_OP_COND = 41,
};


// ADMA2 descriptor — 32-bit scatter/gather entry.
// Per SDHCI spec v3.00 Section 4.4.1: 8 bytes per descriptor, table aligned to
// 64-byte boundary. Each entry describes one contiguous physical memory segment.
typedef struct mmc_adma2_descriptor {
	uint16_t length;		// Bytes in this segment (max 0x3FFF = 16383)
	uint8_t attributes;		// 0x06 = valid data; 0x0C = valid + end-of-table
	uint8_t reserved;		// Must be zero
	uint32_t address;		// 32-bit physical address (little-endian)
} __attribute__((packed)) mmc_adma2_descriptor;

// ADMA2 attribute values
enum {
	MMC_ADMA2_VALID		= 0x06,
	MMC_ADMA2_VALID_END	= 0x0C,
};


// Interface between mmc_bus and underlying implementation (sdhci_pci or any
// other thing that can execute mmc commands)
typedef struct mmc_bus_interface {
	driver_module_info info;

	status_t (*set_clock)(void* controller, uint32_t kilohertz);
		// Configure the bus clock. The bus is initialized with a slow clock
		// that allows device enumeration in all cases, but after enumeration
		// the mmc_bus knows how fast each card can go, and configures the bus
		// accordingly.
	status_t (*execute_command)(void* controller, uint8_t command,
		uint32_t argument, uint32_t* result);
		// Execute a command with no I/O phase
	status_t (*do_io)(void* controller, uint8_t command,
		IOOperation* operation, bool offsetAsSectors);
		// Execute a command that involves a data transfer (SDMA).
	status_t (*do_io_adma2)(void* controller, uint8_t command, uint32_t argument,
		uint16_t transfer_mode, mmc_adma2_descriptor* descriptor_table,
		uint32_t entry_count);
		// Execute a command using ADMA2 scatter/gather DMA.
	void (*set_scan_semaphore)(void* controller, sem_id sem);
		// Pass the semaphore used for device rescan to the bus controller
	void (*set_bus_width)(void* controller, int width);
		// Set the data bus width to 1, 4 or 8 bit mode.
	void (*terminate_bus)(void* controller);
	void (*set_card_type)(void* controller, card_type type);
	void (*restore_after_reset)(void* controller);
		// Restore controller state after terminate_bus(). Re-enables power,
		// applies BayTrail-style power-on delay, reconfigures the init clock,
		// and reinstates interrupt masks. Used by mmc_bus during ACMD41
		// retry loops to recover from bus resets.
	void (*emmc_hardware_reset)(void* controller);
		// Toggle the eMMC hardware reset line (Power Control bit 4).
		// Per spec Section 12.2: assert >=9us, deassert, wait 500us.
		// No-op for non-eMMC controllers. Must be called before CMD0.
	status_t (*read_ext_csd)(void* controller, uint16_t rca, uint8_t* buffer);
		// Read eMMC EXT_CSD (512-byte data read via CMD8).
} mmc_bus_interface;


// Interface between mmc device driver (mmc_disk, sdio drivers, ...) and mmc_bus
// This interface is rather generic as it allows implementation of drivers for
// different type of cards, which will use different commands. The bus
// provides a generic interface for all of them, and is not specific to any
// type of card.
typedef struct mmc_device_interface {
	driver_module_info info;
	status_t (*execute_command)(device_node* node, void* cookie, uint16_t rca,
		uint8_t command, uint32_t argument, uint32_t* result);
		// Execute a command with no I/O phase
	status_t (*do_io)(device_node* controller, void* cookie, uint16_t rca,
		uint8_t command, IOOperation* operation, bool offsetAsSectors);
		// Execute a command that involves a data transfer (SDMA).
	status_t (*do_io_adma2)(device_node* controller, void* cookie, uint16_t rca,
		uint8_t command, uint32_t argument, uint16_t transfer_mode,
		mmc_adma2_descriptor* descriptor_table, uint32_t entry_count);
		// Execute a command using ADMA2 scatter/gather DMA.
	status_t (*read_ext_csd)(device_node* controller, void* cookie,
		uint16_t rca, uint8_t* buffer);
		// Read eMMC EXT_CSD (512 bytes) via CMD8 data read.
		// Helper because execute_command has no data phase support.
	void (*set_bus_width)(device_node* controller, void* cookie, int width);
		// Set the data bus width to 1, 4 or 8 bit mode.
	status_t (*set_clock)(device_node* controller, void* cookie,
		uint32_t kilohertz);
		// Upgrade the bus clock after speed mode switch.
} mmc_device_interface;


// Device attribute paths for the MMC device
const char* const kMmcRcaAttribute = "mmc/rca";
const char* const kMmcTypeAttribute = "mmc/type";


#endif /* _MMC_H */
