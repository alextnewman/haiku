/*
 * Copyright 2026, Haiku, Inc. All rights reserved.
 * Distributed under the terms of the MIT License.
 */

//! Driver for Atmel maXTouch touch controllers.
// Based on Object-Based Protocol (OBP) specification for WINKY Chromebook 2


#include "Driver.h"
#include "MxtConfig.h"
#include "MxtDevice.h"

#include <kernel.h>

#include <stdlib.h>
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
	int pollCount = 0;

	while (!device->fRemoved) {
		// Acquire the semaphore — only the worker can write when it has the ball
		acquire_sem(device->fSemaphore);

		// Per spec Section 5.2 and Windows driver: when T44 is present,
		// messages are packed contiguously starting at T44+1. The count byte
		// is at T44. We read from T44's address with msgSize bytes to get the
		// count + first message in one transaction. This is the key pattern:
		//   byte 0 = message count (T44 register)
		//   bytes 1..N = first message data (at T44+1)
		// Subsequent messages follow at T44+1+(i*msgSize).
		uint8 messageCount = 0;
		if (device->fT44Address != 0) {
			uint8 addr[2];
			device->_EncodeAddr(device->fT44Address, addr);
			status_t countStatus = device->_FetchBuffer(addr, sizeof(addr),
				msgBuffer, msgSize);
			if (countStatus == B_OK) {
				messageCount = msgBuffer[0];  // byte 0 = count

				// Process first message (at offset 1, i.e. T44+1)
				if (messageCount > 0 && messageCount < 0xFF) {
					uint8 reportID = msgBuffer[1];
					if (reportID != MXT_REPORT_ID_INVALID) {
						bool changed = memcmp(msgBuffer + 1, device->fLastReportBytes, 5) != 0;
						if (changed) {
							TRACE("Got report: ID=0x%02x, bytes=[0x%02x 0x%02x 0x%02x 0x%02x 0x%02x]\n",
								reportID, msgBuffer[1], msgBuffer[2], msgBuffer[3],
								msgBuffer[4], msgBuffer[5]);
							memcpy(device->fLastReportBytes, msgBuffer + 1, 5);
						}
						device->fCurrentReportLength = (int)MIN(msgSize - 1, sizeof(device->fCurrentReport));
						memcpy(device->fCurrentReport, msgBuffer + 1, device->fCurrentReportLength);
						device->fReportStatus = B_OK;
					}

					// Read remaining messages: each is msgSize bytes, packed at
					// T44+1+(i*msgSize), ending with a 0xFF terminator.
					for (uint8 i = 1; i < messageCount; i++) {
						uint8 nextAddr[2];
						device->_EncodeAddr(device->fT44Address + 1 + (i * msgSize),
							nextAddr);
						status_t readStatus = device->_FetchBuffer(nextAddr, sizeof(nextAddr),
							msgBuffer, msgSize);
						if (readStatus == B_OK) {
							uint8 nextReportID = msgBuffer[0];
							if (nextReportID == MXT_REPORT_ID_INVALID)
								break;  // terminator reached

							bool changed = memcmp(msgBuffer, device->fLastReportBytes, 5) != 0;
							if (changed) {
								TRACE("Got report: ID=0x%02x, bytes=[0x%02x 0x%02x 0x%02x 0x%02x 0x%02x]\n",
									nextReportID, msgBuffer[0], msgBuffer[1], msgBuffer[2],
									msgBuffer[3], msgBuffer[4]);
								memcpy(device->fLastReportBytes, msgBuffer, 5);
							}
							device->fCurrentReportLength = (int)MIN(msgSize, sizeof(device->fCurrentReport));
							memcpy(device->fCurrentReport, msgBuffer, device->fCurrentReportLength);
							device->fReportStatus = B_OK;
						}
					}
				}
			} else {
				ERROR("T44 I2C read failed: %s\n", strerror(countStatus));
			}
		} else {
			// No T44 — poll T5 directly (fallback path).
			uint8 addr[2];
			device->_EncodeAddr(device->fT5Address, addr);
			status_t status = device->_FetchBuffer(addr, sizeof(addr), msgBuffer,
				msgSize);
			if (status == B_OK) {
				uint8 reportID = msgBuffer[0];
				if (reportID != MXT_REPORT_ID_INVALID) {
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
				}
			} else {
				ERROR("T5 poll I2C read failed: %s\n", strerror(status));
			}
		}

		if (pollCount < 10) {
			snooze(10000);  // 10ms between polls when idle
		} else {
			snooze(50000);  // 50ms when persistently idle
		}
		pollCount++;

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
		if (fCurrentReportLength >= 5) {
			// T9 uses a custom 12-bit bit-packing across bytes [1-4]:
			// byte[1]: flags (detect, press, release, etc.)
			// byte[2]: X high nibble (bits [11:4])
			// byte[3]: Y high nibble (bits [11:4])
			// byte[4]: X low nibble (bits [7:4]) + Y low nibble (bits [3:0])
			// Per Windows driver (atmel.c, AtmelTPProcessMessage)
			uint16_t rawX = (reportCopy[2] << 4) | ((reportCopy[4] >> 4) & 0xf);
			uint16_t rawY = (reportCopy[3] << 4) | (reportCopy[4] & 0xf);

			// Scale down from 12-bit if range < 1024 (Windows driver logic)
			if (fTouchXRange < 1024)
				rawX >>= 2;
			if (fTouchYRange < 1024)
				rawY >>= 2;

			info->xPosition = rawX;
			info->yPosition = rawY;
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
	if (bufferLength == 0)
		return B_BAD_VALUE;

	// BayTrail I2C controllers need a small delay between consecutive
	// transactions to ensure the device is ready for the next operation.
	snooze(100);

	status_t status = _ExecCommand(I2C_OP_READ_STOP, cmd, cmdLength, buffer,
		bufferLength);
	if (status != B_OK)
		return status;

	// Log single-byte reads so we can distinguish "device returned 0" from
	// "device didn't respond at all."
	if (bufferLength == 1) {
		TRACE("_FetchBuffer addr 0x%02x%02x: read byte=0x%02x\n",
			cmd[0], cmd[1], static_cast<uint8*>(buffer)[0]);
	}

	return B_OK;
}


// ----------------------------------------------------------------#
// I2C wire helpers (spec Section 4.1 — all addresses big-endian)
// ----------------------------------------------------------------

void
MxtDevice::_EncodeAddr(uint16 addr, uint8* out)
{
	// NOTE: The Windows ChromeOS touchpad driver sends address bytes as
	// {low, high} (LE order). If this doesn't work, try BE order instead.
	// The Haiku pch_i2c controller may interpret bytes differently than
	// the Intel SPB driver.
	out[0] = addr & 0xff;		// low byte first
	out[1] = addr >> 8;		// high byte second
}


// ----------------------------------------------------------------#
// OBP-specific operations
// ----------------------------------------------------------------

status_t
MxtDevice::_ReadInfoBlock()
{
	uint8 cmd[2] = { 0x00, 0x00 };	// Address 0x0000
	uint8 data[7];

	status_t status = _FetchBuffer(cmd, sizeof(cmd), data, sizeof(data));
	if (status != B_OK) {
		ERROR("failed to read info block\n");
		return status;
	}

	TRACE_ALWAYS("Info Block: family=0x%02x (%u), variant=0x%02x (%u), "
		"version=%u.%u, build=%u\n",
		data[0], data[0], data[1], data[1],
		(data[2] >> 4) & 0x0F, data[2] & 0x0F, data[3]);
	TRACE_ALWAYS("Info Block: xSize=%u, ySize=%u, numObjects=%u\n",
		data[4], data[5], data[6]);

	// Dump raw info block bytes for debugging — confirms we're talking to
	// the right chip at the right I2C address.
	TRACE_ALWAYS("Info Block raw: [0x%02x 0x%02x 0x%02x 0x%02x 0x%02x "
		"0x%02x 0x%02x]\n",
		data[0], data[1], data[2], data[3], data[4], data[5], data[6]);

	return B_OK;
}


uint8
MxtDevice::_ReportIDMinAt(size_t index) const
{
	uint8 minID = 1;
	for (size_t j = 0; j < index; j++) {
		const mxt_object_entry* obj = fObjectTable.ObjectAt(j);
		if (obj && obj->numReportIDs > 0)
			minID += obj->numReportIDs * obj->instances;
	}
	return minID;
}


uint8
MxtDevice::_ReportIDMaxAt(size_t index) const
{
	const mxt_object_entry* obj = fObjectTable.ObjectAt(index);
	if (!obj || obj->numReportIDs == 0)
		return 0;

	uint8 minID = _ReportIDMinAt(index);
	return minID + obj->numReportIDs * obj->instances - 1;
}


status_t
MxtDevice::_ParseObjectTable()
{
	// Read number of objects from info block (offset 6, address 0x0006)
	// maXTouch I2C addresses are big-endian per spec Section 4.1
	uint8 encoded[2];
	_EncodeAddr(0x0006, encoded);
	uint8 data[1];
	TRACE("_ParseObjectTable: reading object count from addr 0x%02x%02x\n",
		encoded[0], encoded[1]);

	// Extra delay after info block read — device may need time to prepare
	// subsequent register reads.
	snooze(500);

	status_t status = _FetchBuffer(encoded, sizeof(encoded), data, sizeof(data));
	if (status != B_OK) {
		ERROR("failed to read object count: %s\n", strerror(status));
		return status;
	}

	uint8 numObjects = data[0];
	TRACE("_ParseObjectTable: numObjects=%u, tableSize=%" B_PRIu32 "\n",
		numObjects, (uint32)(numObjects * 6));

	if (numObjects == 0) {
		ERROR("object count is zero — device may not be responding at this "
			"address (check I2C address or bootloader mode)\n");
		return B_ERROR;
	}

	size_t tableSize = numObjects * 6;

	// Read the full object table (starts at address 0x0007)
	uint8 encoded2[2];
	_EncodeAddr(0x0007, encoded2);

	uint8* tableData = new(std::nothrow) uint8[tableSize];
	if (tableData == NULL)
		return B_NO_MEMORY;

	status = _FetchBuffer(encoded2, sizeof(encoded2), tableData, tableSize);
	if (status != B_OK) {
		ERROR("failed to read object table\n");
		delete[] tableData;
		return status;
	}

	fObjectTable.Initialize(tableData, tableSize);

	// Dump raw object table bytes for debugging — confirms the device is
	// responding with valid Atmel data at the right I2C address.
	dprintf("i2c_atmel_mxt: Object Table raw (%d bytes): ", (int)tableSize);
	for (uint32 i = 0; i < tableSize && i < 48; i++) {
		if (i % 12 == 0)
			dprintf("\n");
		dprintf("0x%02x ", tableData[i]);
	}
	dprintf("\n");

	delete[] tableData;

	// Per spec Section 8.2: report IDs are assigned sequentially starting
	// from 1, in the order objects appear in the Object Table.
	// Every object with num_report_ids > 0 consumes report IDs regardless
	// of whether we track it — other objects (T15 keys, T22 noise, etc.)
	// may sit between our tracked objects and shift their ranges.
	//
	// Config objects (T5, T7, T44) may have numReportIDs == 0 but still
	// need their addresses cached — only message-producing objects need
	// report ID assignment.
	for (size_t i = 0; i < fObjectTable.CountObjects(); i++) {
		const mxt_object_entry& obj = *fObjectTable.ObjectAt(i);

		switch (obj.type) {
			case MXT_OBJECT_TYPE_T5: {
				fT5Address = obj.startAddress;
				// T5 message size excludes the checksum byte (spec Section 9.1).
				// The Windows driver does mxt_obj_size(obj) - 1 when CRC is disabled.
				fT5MsgSize = obj.size - 1;
				TRACE("T5 (Message Processor): addr=0x%04x, size=%u\n",
					fT5Address, fT5MsgSize);
				break;
			}
			case MXT_OBJECT_TYPE_T6: {
				fT6Address = obj.startAddress;
				fT6ReportID = _ReportIDMinAt(i);
				TRACE("T6 (Command Processor): addr=0x%04x, reportID=%u\n",
					fT6Address, fT6ReportID);
				break;
			}
			case MXT_OBJECT_TYPE_T7:
				fT7Address = obj.startAddress;
				TRACE("T7 (Power Config): addr=0x%04x\n", fT7Address);
				break;
			case MXT_OBJECT_TYPE_T9: {
				uint8 minID = _ReportIDMinAt(i);
				uint8 maxID = _ReportIDMaxAt(i);
				fHasT9 = true;
				fT9Address = obj.startAddress;
				fT9ReportIDMin = minID;
				fT9ReportIDMax = maxID;
				TRACE("T9 (Multi-Touch): addr=0x%04x, reportIDs=%u-%u\n",
					fT9Address, fT9ReportIDMin, fT9ReportIDMax);
				break;
			}
			case MXT_OBJECT_TYPE_T100: {
				uint8 minID = _ReportIDMinAt(i);
				uint8 maxID = _ReportIDMaxAt(i);
				fHasT100 = true;
				fT100Address = obj.startAddress;
				fT100ReportIDMin = minID;
				fT100ReportIDMax = maxID;
				TRACE("T100 (Multi-Touch): addr=0x%04x, reportIDs=%u-%u\n",
					fT100Address, fT100ReportIDMin, fT100ReportIDMax);
				break;
			}
			case MXT_OBJECT_TYPE_T18: {
				fT18Address = obj.startAddress;
				fT18ReportID = _ReportIDMinAt(i);
				TRACE("T18 (Comm Config): addr=0x%04x, reportID=%u\n",
					fT18Address, fT18ReportID);
				break;
			}
			case MXT_OBJECT_TYPE_T19: {
				fT19ReportID = _ReportIDMinAt(i);
				TRACE("T19 (GPIO/PWM): reportID=%u\n", fT19ReportID);
				break;
			}
			case MXT_OBJECT_TYPE_T44:
				fT44Address = obj.startAddress;
				TRACE("T44 (Message Count): addr=0x%04x\n", fT44Address);
				break;
		}
	}

	return B_OK;
}


status_t
MxtDevice::_InitializePowerConfig()
{
	if (fT7Address == 0) {
		ERROR("T7 address not found\n");
		return B_ERROR;
	}

	uint8 encoded[2];
	_EncodeAddr(fT7Address, encoded);
	uint8 data[2];

	status_t status = _FetchBuffer(encoded, sizeof(encoded), data,
		sizeof(data));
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

	uint8 writeCmd[4] = { encoded[0], encoded[1], fT7Idle, fT7Active };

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
	status_t status = B_OK;

	if (fHasT9) {
		// T9 object: X Range at offset 18, Y Range at offset 20
		// Per spec Section 4.1 and Windows driver (atmel_mxt.h MXT_T9_RANGE=18)
		uint8 encoded[2];
		uint8 data[2];

		_EncodeAddr(fT9Address + 18, encoded);
		status = _FetchBuffer(encoded, sizeof(encoded), data, sizeof(data));
		if (status == B_OK) {
			fTouchXRange = data[0] | (data[1] << 8);
			TRACE("T9 X Range: %u\n", fTouchXRange);
		}

		if (status == B_OK) {
			_EncodeAddr(fT9Address + 20, encoded);
			status = _FetchBuffer(encoded, sizeof(encoded), data, sizeof(data));
			if (status == B_OK) {
				fTouchYRange = data[0] | (data[1] << 8);
				TRACE("T9 Y Range: %u\n", fTouchYRange);
			}
		}

		// Windows driver fallback: if range reads as zero, default to 1023
		if (status == B_OK && fTouchXRange == 0) {
			TRACE("T9 X Range is zero, defaulting to 1023\n");
			fTouchXRange = 1023;
		}
		if (status == B_OK && fTouchYRange == 0) {
			TRACE("T9 Y Range is zero, defaulting to 1023\n");
			fTouchYRange = 1023;
		}
	} else if (fHasT100) {
		// T100 object: X Range at offset 13, Y Range at offset 24
		uint8 encoded[2];
		uint8 data[2];

		_EncodeAddr(fT100Address + 13, encoded);
		status = _FetchBuffer(encoded, sizeof(encoded), data, sizeof(data));
		if (status == B_OK) {
			fTouchXRange = data[0] | (data[1] << 8);
			TRACE("T100 X Range: %u\n", fTouchXRange);
		}

		if (status == B_OK) {
			_EncodeAddr(fT100Address + 24, encoded);
			status = _FetchBuffer(encoded, sizeof(encoded), data, sizeof(data));
			if (status == B_OK) {
				fTouchYRange = data[0] | (data[1] << 8);
				TRACE("T100 Y Range: %u\n", fTouchYRange);
			}
		}

		if (status == B_OK && fTouchXRange == 0) {
			TRACE("T100 X Range is zero, defaulting to 1023\n");
			fTouchXRange = 1023;
		}
		if (status == B_OK && fTouchYRange == 0) {
			TRACE("T100 Y Range is zero, defaulting to 1023\n");
			fTouchYRange = 1023;
		}
	}

	return status;
}


status_t
MxtDevice::_ReadMessage(uint8* buffer, size_t length)
{
	if (fT5Address == 0 || fT5MsgSize == 0)
		return B_ERROR;

	uint8 addr[2];
	_EncodeAddr(fT5Address, addr);

	return _FetchBuffer(addr, sizeof(addr), buffer, length);
}


status_t
MxtDevice::_ApplyDefaultConfig()
{
	if (gMxtConfigEntryCount == 0) {
		ERROR("no config entries available\n");
		return B_NO_INIT;
	}

	TRACE("Applying configuration (%" B_PRIuSIZE " entries)\n",
		gMxtConfigEntryCount);

	// Structural validation: verify that config entries reference objects
	// present in the parsed object table. The Windows driver validates
	// CRC-24 over config space before applying; we use structural checks
	// to ensure we don't corrupt device state by writing to unknown
	// addresses. Critical objects (T7 power config, T9/T100 touch) must
	// be present — without them the device remains in an unconfigured state.
	for (size_t i = 0; i < gMxtConfigEntryCount; i++) {
		const ConfigEntry& entry = gMxtConfigEntries[i];
		uint8 type = static_cast<uint8>(entry.objectID & 0xff);

		const mxt_object_entry* obj = fObjectTable.FindObject(type);
		if (obj == NULL) {
			// Critical objects: T7 (power config), T9/T100 (touch).
			// Non-critical objects are skipped with a trace.
			if (type == MXT_OBJECT_TYPE_T7
				|| type == MXT_OBJECT_TYPE_T9
				|| type == MXT_OBJECT_TYPE_T100) {
				ERROR("config entry 0x%04x: critical object type %u not "
					"found in object table (refusing to download config)\n",
					entry.objectID, type);
				return B_BAD_DATA;
			}
			TRACE("config entry 0x%04x: non-critical object type %u not "
				"found in table (skipping)\n",
				entry.objectID, type);
			continue;
		}

		TRACE("Config: objectID=0x%04x, offset=0x%04x, len=%" B_PRIuSIZE "\n",
			entry.objectID, entry.startAddr, entry.payloadSize);

		// Clamp the write to the object's actual data region size.
		// Writing past the end would corrupt the next object — a bug that
		// can leave the device in an unrecoverable state.
		uint32 objSize = obj->size * obj->instances;
		uint16 deviceAddr = obj->startAddress + entry.startAddr;
		size_t maxOffset = objSize - (deviceAddr - obj->startAddress);
		if (maxOffset == 0 || maxOffset > objSize) {
			ERROR("config entry 0x%04x: offset %u beyond object size %u "
				"(truncating to 0)\n",
				entry.objectID, deviceAddr - obj->startAddress, objSize);
			continue;
		}

		size_t effectivePayloadSize = MIN(entry.payloadSize, maxOffset);
		if (effectivePayloadSize < entry.payloadSize) {
			TRACE("config entry 0x%04x: payload truncated from %" B_PRIuSIZE
				" to %zu (object size=%u)\n",
				entry.objectID, entry.payloadSize, effectivePayloadSize, objSize);
		}

		size_t offset = 0;
		while (offset < effectivePayloadSize) {
			size_t chunkSize = MIN(effectivePayloadSize - offset,
				30);
			size_t cmdSize = 2 + chunkSize;
			uint8 cmd[32];

			uint8 encoded[2];
			_EncodeAddr(deviceAddr, encoded);
			cmd[0] = encoded[0];
			cmd[1] = encoded[1];
			memcpy(cmd + 2, entry.payload + offset, chunkSize);

			status_t status = _ExecCommand(I2C_OP_WRITE_STOP, cmd, cmdSize,
				NULL, 0);
			if (status != B_OK) {
				ERROR("failed to write config entry 0x%04x at "
					"0x%04x+%zu: %s\n",
					entry.objectID, deviceAddr, offset, strerror(status));
				break;
			}

			TRACE("Config entry 0x%04x written to 0x%04x (%zu bytes)\n",
				entry.objectID, deviceAddr, chunkSize);
			offset += chunkSize;
			deviceAddr += (uint16)chunkSize;
		}
	}

	return B_OK;
}


status_t
MxtDevice::_WriteEssentialConfig()
{
	// Write essential configuration values directly, matching the Windows
	// driver's hard-coded approach. This ensures critical settings are
	// applied even if the generic config file has issues.
	status_t status = B_OK;

	// T7 (Power Config): Active=20, Idle=100 — matches Windows driver defaults
	if (fT7Address != 0) {
		TRACE("Writing T7 power config: Active=20, Idle=100\n");
		uint8 encoded[2];
		_EncodeAddr(fT7Address, encoded);
		uint8 t7Cmd[] = { encoded[0], encoded[1], MXT_DEFAULT_T7_ACTIVE,
			MXT_DEFAULT_T7_IDLE };
		status = _ExecCommand(I2C_OP_WRITE_STOP, t7Cmd, sizeof(t7Cmd),
			NULL, 0);
		if (status != B_OK) {
			ERROR("failed to write T7 power config\n");
			return status;
		}
	}

	// T9 (Multi-Touch): Ctrl=0x83 — enables DETECT and PRESS detection
	// This is critical: without it, the device produces no touch messages.
	if (fHasT9 && fT9Address != 0) {
		TRACE("Writing T9 Ctrl: 0x83 (DETECT + PRESS enable)\n");
		uint8 encoded[2];
		_EncodeAddr(fT9Address, encoded);
		uint8 t9Cmd[] = { encoded[0], encoded[1], 0x83 };
		status = _ExecCommand(I2C_OP_WRITE_STOP, t9Cmd, sizeof(t9Cmd),
			NULL, 0);
		if (status != B_OK) {
			ERROR("failed to write T9 Ctrl\n");
			return status;
		}
	}

	// T18 (Comm Config): Ctrl=0x00 — default interrupt behavior
	if (fT18Address != 0) {
		TRACE("Writing T18 Ctrl: 0x00\n");
		uint8 encoded[2];
		_EncodeAddr(fT18Address, encoded);
		uint8 t18Cmd[] = { encoded[0], encoded[1], 0x00 };
		status = _ExecCommand(I2C_OP_WRITE_STOP, t18Cmd, sizeof(t18Cmd),
			NULL, 0);
		if (status != B_OK) {
			ERROR("failed to write T18 Ctrl\n");
			return status;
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
	TRACE("Starting maXTouch initialization sequence\n");

	// Phase 1: Read Information Block (address 0x0000)
	status_t status = _ReadInfoBlock();
	if (status != B_OK) {
		ERROR("failed to read info block\n");
		return status;
	}

	// Phase 2: Parse Object Table — we need fT6Address before any
	// T6 commands (soft reset, backup, etc.)
	status = _ParseObjectTable();
	if (status != B_OK) {
		ERROR("failed to parse object table\n");
		return status;
	}

	// Phase 3: Soft reset — the Windows driver does this even without
	// config download. This clears any stale device state and ensures
	// we start from a known baseline before applying configuration.
	TRACE("Sending soft reset...\n");
	uint8 encoded[2];
	_EncodeAddr(fT6Address, encoded);
	uint8 resetCmd[] = { encoded[0], encoded[1], MXT_T6_CMD_SOFT_RESET };
	status = _ExecCommand(I2C_OP_WRITE_STOP, resetCmd, sizeof(resetCmd),
		NULL, 0);
	if (status != B_OK) {
		ERROR("failed to send soft reset\n");
		return status;
	}

	// Wait for RESET bit (T6 + 0) to clear — spec: wait up to 100ms.
	TRACE("Waiting for reset to complete...\n");
	for (int i = 0; i < 100; i++) {
		uint8 data[1];
		_EncodeAddr(fT6Address, encoded);
		status = _FetchBuffer(encoded, sizeof(encoded), data, sizeof(data));
		if (status == B_OK && !(data[0] & 0x01)) // RESET bit is clear
			break;
		snooze(1000); // 1ms
	}

	TRACE("Soft reset complete\n");

	// Phase 4: Load configuration — the Windows driver validates CRC-24
	// over config space and applies it as a fundamental step. Without
	// config, the T9/T100 object may be in a factory default state where
	// range registers return 0 and touch events are not reported.
	status = _ApplyDefaultConfig();
	if (status != B_OK) {
		ERROR("config download failed (%s), falling back to essential "
			"config\n", strerror(status));
		status = _WriteEssentialConfig();
		if (status != B_OK)
			ERROR("essential config also failed (%s)\n", strerror(status));
	}

	// Phase 5: Read touch resolution — device is now properly configured.
	// The Windows driver reads T9/T100 resolution from the device after
	// config has been validated and applied. Reading before config causes
	// 0x0 dimensions because the chip's range registers are zero in the
	// factory default state.
	status = _ReadTouchResolution();
	if (status == B_OK) {
		fHardwareSpecs.areaEndX = fTouchXRange;
		fHardwareSpecs.areaEndY = fTouchYRange;
		TRACE("Touchpad dimensions: %dx%d\n", fTouchXRange, fTouchYRange);
	} else {
		ERROR("failed to read touch resolution: %s\n", strerror(status));
	}

	// Start worker thread — polls T5 for touch reports
	_StartWorker();

	TRACE("Initialization sequence complete\n");
	return B_OK;
}
