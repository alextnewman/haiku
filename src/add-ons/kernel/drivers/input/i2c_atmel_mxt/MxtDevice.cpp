/*
 * Copyright 2026, Haiku, Inc. All rights reserved.
 * Distributed under the terms of the MIT License.
 */

//! Driver for Atmel maXTouch touch controllers.
// Based on Object-Based Protocol (OBP) specification for WINKY Chromebook 2


#include "Driver.h"
#include "MxtConfig.h"
#include "MxtDevice.h"

#include <ByteOrder.h>
#include <kernel.h>

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <new>


MxtDevice::MxtDevice(device_node* parent, i2c_device_interface* i2c,
	i2c_device i2cCookie)
	:	fStatus(B_NO_INIT),
		fOpenCount(0),
		fRemoved(false),
		fPublishPath(NULL),
		fParent(parent),
		fI2C(i2c),
		fI2CCookie(i2cCookie),
		fReportStatus(B_NO_INIT),
		fCurrentReportLength(0),
		fReportID(0),
		fHighPrecision(false),
		fHasT9(false),
		fHasT100(false),
		fLastReportBytes(),
		fT9Address(0),
		fT9ReportIDMin(0),
		fT9ReportIDMax(0),
		fT100Address(0),
		fT100ReportIDMin(0),
		fT100ReportIDMax(0),
		fT5Address(0),
		fT5MsgSize(0),
		fT6Address(0),
		fT6ReportID(0),
		fT7Address(0),
		fT7Idle(MXT_DEFAULT_T7_IDLE),
		fT7Active(MXT_DEFAULT_T7_ACTIVE),
		fT18Address(0),
		fT44Address(0),
		fTouchXRange(0),
		fTouchYRange(0),
		fTouchXSize(0),
		fTouchYSize(0),
		fTouchOrientation(0),
		fTouchSlots(0),
		fWorkerThread(-1)
{
	TRACE("Creating MXT device\n");

	// Initialize hardware specs
	fHardwareSpecs.areaStartX = 0;
	fHardwareSpecs.areaStartY = 0;
	fHardwareSpecs.edgeMotionWidth = 55;
	fHardwareSpecs.minPressure = 0;
	fHardwareSpecs.realMaxPressure = 255;
	fHardwareSpecs.maxPressure = 255;

	// Initialize last report bytes tracker (set to invalid so first real data triggers a log)
	memset(fLastReportBytes, 0xFF, sizeof(fLastReportBytes));

	// Semaphore for worker<->caller ping-pong.
	// Count starts at 1: caller gets the ball first (may read stale data),
	// then worker writes fresh data and passes it back.
	fSemaphore = create_sem(1, "mxt report");
	if (fSemaphore < B_OK) {
		ERROR("failed to create semaphore\n");
		fStatus = B_ERROR;
		return;
	}

	fStatus = B_OK;
}




MxtDevice::~MxtDevice()
{
	_StopWorker();
	if (fSemaphore >= 0)
		delete_sem(fSemaphore);
	free(fPublishPath);
}


// ----------------------------------------------------------------#
// Worker thread — ping-pong with caller via semaphore
// ----------------------------------------------------------------

void
MxtDevice::_StartWorker()
{
	fWorkerThread = spawn_kernel_thread(_WorkerThread, "mxt_worker",
		B_NORMAL_PRIORITY, this);
	resume_thread(fWorkerThread);
	TRACE("Worker thread started (ID %" B_PRId32 ")\n", fWorkerThread);
}


void
MxtDevice::_StopWorker()
{
	if (fWorkerThread >= 0) {
		wait_for_thread(fWorkerThread, NULL);
		fWorkerThread = -1;
	}
	TRACE("Worker thread stopped\n");
}


int32
MxtDevice::_WorkerThread(void* cookie)
{
	MxtDevice* device = (MxtDevice*)cookie;
	if (device == NULL)
		return B_ERROR;

	uint8 msgBuffer[MXT_MSG_SIZE];
	size_t msgSize = MIN(device->fT5MsgSize, sizeof(msgBuffer));

	while (!device->fRemoved) {
		// Acquire the semaphore — only the worker can write when it has the ball
		acquire_sem(device->fSemaphore);

		// maXTouch I2C addresses are big-endian per spec Section 4.1
		uint16 beAddr = B_HOST_TO_BENDIAN_INT16(device->fT5Address);
		uint8 cmd[2] = { (uint8)(beAddr >> 8), (uint8)beAddr };
		status_t status = device->_FetchBuffer(cmd, sizeof(cmd), msgBuffer, msgSize);
		if (status == B_OK) {
			uint8 reportID = msgBuffer[0];
			if (reportID != MXT_REPORT_ID_INVALID) {
				// Only log when data changes — catches touches, not heartbeats
				bool changed = memcmp(msgBuffer, device->fLastReportBytes, 5) != 0;
				if (changed) {
					TRACE("Got report: ID=0x%02x, bytes=[0x%02x 0x%02x 0x%02x 0x%02x 0x%02x]\n",
						reportID, msgBuffer[0], msgBuffer[1], msgBuffer[2],
						msgBuffer[3], msgBuffer[4]);
					memcpy(device->fLastReportBytes, msgBuffer, 5);
				}
				device->fCurrentReportLength = (int)MIN(msgSize, sizeof(device->fCurrentReport));
				memcpy(device->fCurrentReport, msgBuffer, device->fCurrentReportLength);
				device->fReportStatus = B_OK;
			} else {
				snooze(1000); // no valid report, retry after short delay
			}
		} else {
			snooze(1000); // I2C failure, retry after short delay
		}

		// Release the semaphore — caller can now read and pass the ball back
		release_sem(device->fSemaphore);
	}

	return B_OK;
}


// ----------------------------------------------------------------#
// I/O control
// ----------------------------------------------------------------

void
MxtDevice::SetPublishPath(char* publishPath)
{
	free(fPublishPath);
	fPublishPath = publishPath;
}


status_t
MxtDevice::Control(uint32 op, void* buffer, size_t length)
{
	switch (op) {
		case B_GET_DEVICE_NAME:
		{
			if (!IS_USER_ADDRESS(buffer))
				return B_BAD_ADDRESS;

			if (user_strlcpy((char*)buffer, "Atmel maXTouch Touchpad", length) > 0)
				return B_OK;

			return B_ERROR;
		}

		case MS_IS_TOUCHPAD:
			TRACE("MS_IS_TOUCHPAD\n");
			if (buffer == NULL)
				return B_OK;
			return user_memcpy(buffer, &fHardwareSpecs, sizeof(fHardwareSpecs));

		case MS_READ_TOUCHPAD:
		{
			touchpad_read read;
			int zeroReportCount = 0;
			if (length < sizeof(touchpad_read))
				return B_BUFFER_OVERFLOW;

			if (user_memcpy(&read.timeout, &(((touchpad_read*)buffer)->timeout),
					sizeof(bigtime_t)) != B_OK)
				return B_BAD_ADDRESS;

			read.event = MS_READ_TOUCHPAD;

			while (true) {
				status_t result = _ReadAndParseReport(
					&read.u.touchpad, read.timeout, zeroReportCount);
				if (result == B_INTERRUPTED)
					return result;
				if (result == B_BUSY)
					continue;

				if (!IS_USER_ADDRESS(buffer)
					|| user_memcpy(buffer, &read, sizeof(read)) != B_OK) {
					return B_BAD_ADDRESS;
				}

				return result;
			}
		}
	}

	return B_ERROR;
}


status_t
MxtDevice::Open(uint32 flags)
{
	atomic_add(&fOpenCount, 1);
	return B_OK;
}


status_t
MxtDevice::Close()
{
	atomic_add(&fOpenCount, -1);
	return B_OK;
}


void
MxtDevice::Removed()
{
	fRemoved = true;
}


status_t
MxtDevice::_WaitForReport(bigtime_t timeout)
{
	// Acquire the semaphore — only the caller can read when it has the ball.
	// Blocks until worker writes data or times out (for timeout support).
	status_t result = acquire_sem_etc(fSemaphore, 1, B_CAN_INTERRUPT, timeout);

	if (result != B_OK) {
		// Timed out or interrupted — caller didn't get the ball
		TRACE("Wait returned: %s\n", strerror(result));
		return result;
	}

	if (fReportStatus != B_OK) {
		release_sem(fSemaphore);
		return fReportStatus;
	}

	return B_OK;
}


status_t
MxtDevice::_ReadAndParseReport(touchpad_movement* info, bigtime_t timeout,
	int& zeroReportCount)
{
	status_t result = _WaitForReport(timeout);
	if (result != B_OK) {
		if (IsRemoved()) {
			TRACE("device has been removed\n");
			return B_DEV_NOT_READY;
		}

		if (result == B_INTERRUPTED)
			return result;

		if (result != B_BUSY) {
			TRACE_ALWAYS("error waiting for report: %s\n", strerror(result));
		}

		if (result == B_TIMED_OUT)
			return result;

		return B_BUSY;
	}

	// Copy report into local buffer — caller owns the ball, worker can't
	// write until we release. Safe single-reader model.
	uint8 reportCopy[MXT_MSG_SIZE];
	memset(reportCopy, 0, MXT_MSG_SIZE);
	memcpy(reportCopy, fCurrentReport, MIN(MXT_MSG_SIZE, fCurrentReportLength));

	// Release the semaphore — worker can now write fresh data and pass
	// the ball back for the next call.
	release_sem(fSemaphore);

	memset(info, 0, sizeof(*info));

	if (reportCopy[0] == 0 || reportCopy[0] == 0xFF)
		return B_OK;

	// Parse touch report based on T9 or T100 format
	uint8 fingers = reportCopy[1] & 0x0F;
	info->buttons = (reportCopy[0] & 0x01) ? 1 : 0;
	info->fingers = fingers;

	if (fHasT100) {
		if (fCurrentReportLength >= 7) {
			info->xPosition = reportCopy[2] | (reportCopy[3] << 8);
			info->yPosition = reportCopy[4] | (reportCopy[5] << 8);
			TRACE("T100 touch: x=%u, y=%u, fingers=%u\n",
				info->xPosition, info->yPosition, fingers);
		}
	} else if (fHasT9) {
		if (fCurrentReportLength >= 8) {
			info->xPosition = reportCopy[2] | (reportCopy[3] << 8);
			info->yPosition = reportCopy[4] | (reportCopy[5] << 8);
			TRACE("T9 touch: x=%u, y=%u, fingers=%u\n",
				info->xPosition, info->yPosition, fingers);
		}
	}

	return B_OK;
}


status_t
MxtDevice::_ExecCommand(i2c_op op, uint8* cmd, size_t cmdLength, void* buffer,
	size_t bufferLength)
{
	status_t status = fI2C->acquire_bus(fI2CCookie);
	if (status != B_OK)
		return status;

	status = fI2C->exec_command(fI2CCookie, op, cmd, cmdLength, buffer,
		bufferLength);
	fI2C->release_bus(fI2CCookie);
	return status;
}


status_t
MxtDevice::_FetchBuffer(uint8* cmd, size_t cmdLength, void* buffer,
	size_t bufferLength)
{
	return _ExecCommand(I2C_OP_READ_STOP, cmd, cmdLength, buffer,
		bufferLength);
}


// ----------------------------------------------------------------#
// OBP-specific operations
// ----------------------------------------------------------------

status_t
MxtDevice::_ReadInfoBlock()
{
	CALLED();

	uint8 cmd[2] = { 0x00, 0x00 };	// Address 0x0000
	uint8 data[7];

	status_t status = _FetchBuffer(cmd, sizeof(cmd), data, sizeof(data));
	if (status != B_OK) {
		ERROR("failed to read info block\n");
		return status;
	}

	TRACE("Info Block: family=0x%02x (%u), variant=0x%02x (%u), "
		"version=%u.%u, build=%u\n",
		data[0], data[0], data[1], data[1],
		(data[2] >> 4) & 0x0F, data[2] & 0x0F, data[3]);
	TRACE("Info Block: xSize=%u, ySize=%u, numObjects=%u\n",
		data[4], data[5], data[6]);

	return B_OK;
}


status_t
MxtDevice::_ParseObjectTable()
{
	CALLED();

	// Read number of objects from info block (offset 6, address 0x0006)
	// maXTouch I2C addresses are big-endian per spec Section 4.1
	uint8 cmd[2] = { 0x00, 0x06 };
	uint8 data[1];
	status_t status = _FetchBuffer(cmd, sizeof(cmd), data, sizeof(data));
	if (status != B_OK) {
		ERROR("failed to read object count\n");
		return status;
	}

	uint8 numObjects = data[0];
	size_t tableSize = numObjects * 6;

	// Read the full object table (starts at address 0x0007)
	cmd[0] = 0x00;
	cmd[1] = 0x07;

	uint8* tableData = new(std::nothrow) uint8[tableSize];
	if (tableData == NULL)
		return B_NO_MEMORY;

	status = _FetchBuffer(cmd, sizeof(cmd), tableData, tableSize);
	if (status != B_OK) {
		ERROR("failed to read object table\n");
		delete[] tableData;
		return status;
	}

	fObjectTable.Initialize(tableData, tableSize);
	delete[] tableData;

	// Cache important object addresses
	const mxt_object_entry* t5 = fObjectTable.FindObject(MXT_OBJECT_TYPE_T5);
	if (t5) {
		fT5Address = t5->startAddress;
		fT5MsgSize = t5->size;
		TRACE("T5 (Message Processor): addr=0x%04x, size=%u\n",
			fT5Address, fT5MsgSize);
	}

	const mxt_object_entry* t6 = fObjectTable.FindObject(MXT_OBJECT_TYPE_T6);
	if (t6) {
		fT6Address = t6->startAddress;
		TRACE("T6 (Command Processor): addr=0x%04x\n", fT6Address);
	}

	const mxt_object_entry* t7 = fObjectTable.FindObject(MXT_OBJECT_TYPE_T7);
	if (t7) {
		fT7Address = t7->startAddress;
		TRACE("T7 (Power Config): addr=0x%04x\n", fT7Address);
	}

	const mxt_object_entry* t9 = fObjectTable.FindObject(MXT_OBJECT_TYPE_T9);
	if (t9) {
		fHasT9 = true;
		fT9Address = t9->startAddress;
		fT9ReportIDMin = t9->startAddress + 1;
		fT9ReportIDMax = fT9ReportIDMin + t9->numReportIDs - 1;
		TRACE("T9 (Multi-Touch): addr=0x%04x, reportIDs=%u-%u\n",
			fT9Address, fT9ReportIDMin, fT9ReportIDMax);
	}

	const mxt_object_entry* t100 = fObjectTable.FindObject(MXT_OBJECT_TYPE_T100);
	if (t100) {
		fHasT100 = true;
		fT100Address = t100->startAddress;
		fT100ReportIDMin = t100->startAddress + 1;
		fT100ReportIDMax = fT100ReportIDMin + t100->numReportIDs - 1;
		TRACE("T100 (Multi-Touch): addr=0x%04x, reportIDs=%u-%u\n",
			fT100Address, fT100ReportIDMin, fT100ReportIDMax);
	}

	const mxt_object_entry* t18 = fObjectTable.FindObject(MXT_OBJECT_TYPE_T18);
	if (t18) {
		fT18Address = t18->startAddress;
		TRACE("T18 (Comm Config): addr=0x%04x\n", fT18Address);
	}

	const mxt_object_entry* t44 = fObjectTable.FindObject(MXT_OBJECT_TYPE_T44);
	if (t44) {
		fT44Address = t44->startAddress;
		TRACE("T44 (Message Count): addr=0x%04x\n", fT44Address);
	}

	return B_OK;
}


status_t
MxtDevice::_CheckBootloaderState()
{
	CALLED();

	if (fT6Address == 0) {
		ERROR("T6 address not found\n");
		return B_ERROR;
	}

	// T6 Status field is at offset 1 within the object data.
	uint16 addr = fT6Address + 1;
	// maXTouch I2C addresses are big-endian per spec Section 4.1
	uint16 beAddr = B_HOST_TO_BENDIAN_INT16(addr);
	uint8 cmd[2] = { (uint8)(beAddr >> 8), (uint8)beAddr };
	uint8 data[1];

	status_t status = _FetchBuffer(cmd, sizeof(cmd), data, sizeof(data));
	if (status != B_OK) {
		ERROR("failed to read T6 status\n");
		return status;
	}

	uint8 statusByte = data[0];
	TRACE("T6 status: 0x%02x\n", statusByte);

	if ((statusByte & 0xC0) == 0xC0) {
		ERROR("device is in bootloader mode (status=0x%02x)\n", statusByte);
		return B_DEVICE_NOT_FOUND;
	}

	TRACE("device is in application mode\n");
	return B_OK;
}


status_t
MxtDevice::_InitializePowerConfig()
{
	CALLED();

	if (fT7Address == 0) {
		ERROR("T7 address not found\n");
		return B_ERROR;
	}

	// maXTouch I2C addresses are big-endian per spec Section 4.1
	uint16 beAddr = B_HOST_TO_BENDIAN_INT16(fT7Address);
	uint8 cmd[2] = { (uint8)(beAddr >> 8), (uint8)beAddr };
	uint8 data[2];

	status_t status = _FetchBuffer(cmd, sizeof(cmd), data, sizeof(data));
	if (status != B_OK) {
		ERROR("failed to read T7 config\n");
		return status;
	}

	fT7Idle = data[0];
	fT7Active = data[1];
	TRACE("T7 config: idle=%u, active=%u\n", fT7Idle, fT7Active);

	if (fT7Idle == 0 && fT7Active == 0) {
		TRACE("T7 is zero, applying defaults\n");
		fT7Idle = MXT_DEFAULT_T7_IDLE;
		fT7Active = MXT_DEFAULT_T7_ACTIVE;
	}

	uint8 writeCmd[4] = {
		(uint8)(beAddr >> 8),
		(uint8)beAddr,
		fT7Idle,
		fT7Active
	};

	status = _ExecCommand(I2C_OP_WRITE_STOP, writeCmd, sizeof(writeCmd),
		NULL, 0);
	if (status != B_OK) {
		ERROR("failed to write T7 config\n");
		return status;
	}

	TRACE("T7 config written: idle=%u, active=%u\n", fT7Idle, fT7Active);
	return B_OK;
}


status_t
MxtDevice::_ReadTouchResolution()
{
	CALLED();

	if (fHasT9) {
		// T9 object: X Range at offset 6, Y Range at offset 7
		uint16 addr = fT9Address + 6;
		// maXTouch I2C addresses are big-endian per spec Section 4.1
		uint16 beAddr = B_HOST_TO_BENDIAN_INT16(addr);
		uint8 cmd[2] = { (uint8)(beAddr >> 8), (uint8)beAddr };
		uint8 data[4];

		status_t status = _FetchBuffer(cmd, sizeof(cmd), data, sizeof(data));
		if (status == B_OK) {
			fTouchXRange = B_BENDIAN_TO_HOST_INT16(
				(uint16)(data[0] | (data[1] << 8)));
			fTouchYRange = B_BENDIAN_TO_HOST_INT16(
				(uint16)(data[2] | (data[3] << 8)));
			TRACE("T9 X Range: %u, Y Range: %u\n",
				fTouchXRange, fTouchYRange);
		}
	} else if (fHasT100) {
		// T100 object: X Range at offset 13, Y Range at offset 24
		uint16 addr = fT100Address + 13;
		uint16 beAddr = B_HOST_TO_BENDIAN_INT16(addr);
		uint8 cmd[2] = { (uint8)(beAddr >> 8), (uint8)beAddr };
		uint8 data[2];

		status_t status = _FetchBuffer(cmd, sizeof(cmd), data, sizeof(data));
		if (status == B_OK) {
			fTouchXRange = B_BENDIAN_TO_HOST_INT16(
				(uint16)(data[0] | (data[1] << 8)));
			TRACE("T100 X Range: %u\n", fTouchXRange);
		}

		addr = fT100Address + 24;
		beAddr = B_HOST_TO_BENDIAN_INT16(addr);
		cmd[0] = (uint8)(beAddr >> 8);
		cmd[1] = (uint8)beAddr;
		status = _FetchBuffer(cmd, sizeof(cmd), data, sizeof(data));
		if (status == B_OK) {
			fTouchYRange = B_BENDIAN_TO_HOST_INT16(
				(uint16)(data[0] | (data[1] << 8)));
			TRACE("T100 Y Range: %u\n", fTouchYRange);
		}
	}

	return B_OK;
}


status_t
MxtDevice::_ReadMessage(uint8* buffer, size_t length)
{
	if (fT5Address == 0 || fT5MsgSize == 0)
		return B_ERROR;

	uint8 cmd[2] = {
		(uint8)(fT5Address & 0xff),
		(uint8)(fT5Address >> 8)
	};

	return _FetchBuffer(cmd, sizeof(cmd), buffer, length);
}


status_t
MxtDevice::_ApplyDefaultConfig()
{
	CALLED();

	TRACE("Applying configuration (%" B_PRIuSIZE " entries)\n",
		gMxtConfigEntryCount);

	const size_t kMaxPayloadPerChunk = 30;

	for (size_t i = 0; i < gMxtConfigEntryCount; i++) {
		const ConfigEntry& entry = gMxtConfigEntries[i];
		TRACE("Config: objectID=0x%04x, instance=0x%04x, len=%" B_PRIuSIZE "\n",
			entry.objectID, entry.startAddr, entry.payloadSize);

		// Look up the object in the object table to get its base address.
		// The "startAddr" field is an instance offset, not an absolute device
		// address. Per spec: device_addr = object.start_address + offset.
		const mxt_object_entry* obj = fObjectTable.FindObject(entry.objectID);
		if (obj == NULL) {
			ERROR("config entry 0x%04x: object not found in table\n",
				entry.objectID);
			continue;
		}

		uint16 deviceAddr = obj->startAddress + entry.startAddr;
		size_t offset = 0;
		while (offset < entry.payloadSize) {
			size_t chunkSize = MIN(entry.payloadSize - offset,
				kMaxPayloadPerChunk);
			size_t cmdSize = 2 + chunkSize;
			uint8 cmd[32];

			uint16 beAddr = B_HOST_TO_BENDIAN_INT16(deviceAddr);
			cmd[0] = (uint8)(beAddr >> 8);
			cmd[1] = (uint8)beAddr;
			memcpy(cmd + 2, entry.payload + offset, chunkSize);

			status_t status = _ExecCommand(I2C_OP_WRITE_STOP, cmd, cmdSize,
				NULL, 0);
			if (status != B_OK) {
				ERROR("failed to write config entry 0x%04x at "
					"0x%04x+%zu: %s\n",
					entry.objectID, deviceAddr, offset, strerror(status));
				break;
			}

			TRACE("Config entry 0x%04x written to 0x%04x+%zu (%zu bytes)\n",
				entry.objectID, deviceAddr, offset, chunkSize);
			offset += chunkSize;
			deviceAddr += (uint16)chunkSize;
		}
	}

	return B_OK;
}


// ----------------------------------------------------------------#
// Full initialization sequence per OBP spec Section 7
// ----------------------------------------------------------------

status_t
MxtDevice::Initialize()
{
	CALLED();

	TRACE("Starting maXTouch initialization sequence\n");

	status_t status = _ReadInfoBlock();
	if (status != B_OK) {
		ERROR("failed to read info block\n");
		return status;
	}

	status = _ParseObjectTable();
	if (status != B_OK) {
		ERROR("failed to parse object table\n");
		return status;
	}

	TRACE("Skipping RESET# GPIO sequence (not implemented)\n");

	status = _CheckBootloaderState();
	if (status != B_OK) {
		ERROR("device in bootloader mode, attempting unlock\n");

		uint16 beAddr = B_HOST_TO_BENDIAN_INT16(fT6Address);
		uint8 unlockCmd[] = {
			(uint8)(beAddr >> 8),
			(uint8)beAddr,
			MXT_BOOTLOADER_UNLOCK_1,
			MXT_BOOTLOADER_UNLOCK_2
		};

		status = _ExecCommand(I2C_OP_WRITE_STOP, unlockCmd, sizeof(unlockCmd),
			NULL, 0);
		if (status != B_OK) {
			ERROR("failed to send bootloader unlock\n");
			return status;
		}

		snooze(50000);

		uint8 resetCmd[] = {
			(uint8)(beAddr >> 8),
			(uint8)beAddr,
			MXT_BOOTLOADER_RESET,
			0x01
		};

		status = _ExecCommand(I2C_OP_WRITE_STOP, resetCmd, sizeof(resetCmd),
			NULL, 0);
		if (status != B_OK) {
			ERROR("failed to reset device after unlock\n");
			return status;
		}

		snooze(100000);

		status = _ReadInfoBlock();
		if (status != B_OK) {
			ERROR("failed to re-read info block after reset\n");
			return status;
		}

		status = _ParseObjectTable();
		if (status != B_OK) {
			ERROR("failed to re-parse object table after reset\n");
			return status;
		}

		status = _CheckBootloaderState();
		if (status != B_OK) {
			ERROR("device still in bootloader mode after unlock\n");
			return status;
		}

		TRACE("Device unlocked from bootloader mode\n");
	}

	status = _InitializePowerConfig();
	if (status != B_OK) {
		ERROR("failed to initialize power config\n");
		return status;
	}

	status = _ApplyDefaultConfig();
	if (status != B_OK) {
		ERROR("failed to apply default configuration\n");
		return status;
	}

	// Backup config to NVM (spec Section 10.2 step 6)
	TRACE("Backing up config to NVM...\n");
	uint16 beT6Addr = B_HOST_TO_BENDIAN_INT16(fT6Address);
	uint8 backupCmd[] = {
		(uint8)(beT6Addr >> 8),
		(uint8)beT6Addr,
		0x55 // T6 BackupNV command
	};
	status = _ExecCommand(I2C_OP_WRITE_STOP, backupCmd, sizeof(backupCmd),
		NULL, 0);
	if (status != B_OK) {
		ERROR("failed to backup config\n");
		return status;
	}

	// Soft reset — required per spec Section 10.2 step 7 for config to take effect
	TRACE("Sending soft reset...\n");
	uint8 resetCmd[] = {
		(uint8)(beT6Addr >> 8),
		(uint8)beT6Addr,
		MXT_T6_CMD_SOFT_RESET
	};
	status = _ExecCommand(I2C_OP_WRITE_STOP, resetCmd, sizeof(resetCmd),
		NULL, 0);
	if (status != B_OK) {
		ERROR("failed to send soft reset\n");
		return status;
	}

	// Wait for RESET status bit to clear (spec: wait up to 100ms)
	for (int i = 0; i < 100; i++) {
		uint8 cmd[2] = { (uint8)(beT6Addr >> 8), (uint8)beT6Addr };
		uint8 data[1];
		status = _FetchBuffer(cmd, sizeof(cmd), data, sizeof(data));
		if (status == B_OK && !(data[0] & 0x01)) // RESET bit is clear
			break;
		snooze(1000); // 1ms
	}

	TRACE("Soft reset complete\n");

	status = _ReadTouchResolution();
	if (status == B_OK) {
		fHardwareSpecs.areaEndX = fTouchXRange;
		fHardwareSpecs.areaEndY = fTouchYRange;
		TRACE("Touchpad dimensions: %dx%d\n", fTouchXRange, fTouchYRange);
	}

	// Start worker thread — it will read T5 and signal condvar
	_StartWorker();

	TRACE("Initialization sequence complete\n");
	return B_OK;
}
