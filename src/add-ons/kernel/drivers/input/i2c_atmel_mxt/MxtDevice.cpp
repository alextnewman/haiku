/*
 * Copyright 2026, Haiku, Inc. All rights reserved.
 * Distributed under the terms of the MIT License.
 */

//! Driver for Atmel maXTouch touch controllers.
// Based on Object-Based Protocol (OBP) specification for WINKY Chromebook 2


#include "Driver.h"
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
		fReadySem(-1),
		fDataSem(-1),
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
		fWorkerThread(-1),
		fPanicTimerThread(-1)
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

	// Two-semaphore handshake:
	// fReadySem (count=1): caller releases to request data ("I want data")
	// fDataSem  (count=0): worker releases when outbox has data ("data ready")
	fReadySem = create_sem(1, "mxt_ready");
	fDataSem = create_sem(0, "mxt_data");

	fStatus = B_OK;
}




MxtDevice::~MxtDevice()
{
	_StopPanicTimer();
	_StopWorker();
	if (fReadySem >= B_OK)
		delete_sem(fReadySem);
	if (fDataSem >= B_OK)
		delete_sem(fDataSem);
	free(fPublishPath);
}


// ----------------------------------------------------------------#
// Worker thread — ISR-like polling model
// ----------------------------------------------------------------
// The worker acts as an interrupt handler: it polls the device for
// messages, stores the latest valid report in fCurrentReport/fReportStatus,
// and calls NotifyOne() to wake any caller waiting in _WaitForReport().
// If no data is available or I2C fails, the worker snoozes briefly and
// retries. This matches the ELAN driver's CV-based pattern where an
// async callback stores the result and notifies the waiter.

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


// ----------------------------------------------------------------#
// KDL timebomb — drops into kernel debugger 120 seconds after start
// ----------------------------------------------------------------
// This gives a 2-minute window after boot to trigger the panic. Once
// in KDL, input (touchpad/keyboard) works so you can inspect the
// input server and desktop state.

void
MxtDevice::_StartPanicTimer()
{
	fPanicTimerThread = spawn_kernel_thread(_PanicTimerThread, "mxt_panic_timer",
		B_LOW_PRIORITY, this);
	resume_thread(fPanicTimerThread);
	TRACE("KDL panic timer started (fires in 180s)\n");
}


void
MxtDevice::_StopPanicTimer()
{
	if (fPanicTimerThread >= 0) {
		wait_for_thread(fPanicTimerThread, NULL);
		fPanicTimerThread = -1;
	}
	TRACE("KDL panic timer stopped\n");
}


int32
MxtDevice::_PanicTimerThread(void* cookie)
{
	MxtDevice* device = (MxtDevice*)cookie;
	if (device == NULL)
		return B_ERROR;

	// Sleep for 180 seconds (3 minutes) — allows for slow boot paths
	TRACE("KDL panic timer: sleeping 180 seconds...\n");
	snooze(180000000); // 180 seconds in microseconds

	TRACE("KDL panic timer: FIRING — entering KDL\n");
	kernel_debugger("i2c_atmel_mxt: KDL timebomb fired after 180s — inspect input server state");

	return B_OK;
}


int32
MxtDevice::_WorkerThread(void* cookie)
{
	MxtDevice* device = (MxtDevice*)cookie;
	if (device == NULL)
		return B_ERROR;

	uint8 msgBuffer[MXT_MSG_SIZE];
	size_t msgSize = MIN(device->fT5MsgSize, sizeof(msgBuffer));

	// Worker owns internal buffer and I2C device completely.
	// gotValidReport persists across iterations until successfully delivered.
	// This prevents the worker from overwriting valid data before the caller
	// can consume it, and prevents a tight spin loop when acquire fails.
	bool gotValidReport = false;

	TRACE("Worker: starting continuous poll loop\n");

	while (!device->fRemoved) {
		// Only read I2C if we don't already have undelivered data.
		// This preserves the current report until the caller consumes it.
		if (!gotValidReport) {
			if (device->fT44Address != 0) {
				uint8 addr[2];
				device->_EncodeAddr(device->fT44Address, addr);
				size_t countAndMsgSize = MIN(1 + msgSize, sizeof(msgBuffer));
				status_t countStatus = device->_FetchBuffer(addr, sizeof(addr),
					msgBuffer, countAndMsgSize);
				if (countStatus == B_OK) {
					uint8 messageCount = msgBuffer[0];

					if (messageCount > 0 && messageCount < 0xFF) {
						uint8 firstMsg[MXT_MSG_SIZE];
						memcpy(firstMsg, msgBuffer + 1, msgSize);

						uint8 reportID = firstMsg[0];
						if (reportID != MXT_REPORT_ID_INVALID && reportID != 0) {
							// Dump raw message bytes so we can verify what the
							// device is actually returning on the wire.
							TRACE("Worker: T44 message[%u] raw: ", messageCount);
							for (uint8 j = 0; j < msgSize && j < 8; j++) {
								if (j > 0) dprintf(" ");
								dprintf("%02x", firstMsg[j]);
							}
							dprintf("\n");

							memcpy((void*)device->fWorkerBuffer, firstMsg, msgSize);
							gotValidReport = true;

							bool changed = memcmp(firstMsg, device->fLastReportBytes,
									msgSize) != 0;
							if (changed) {
								memcpy(device->fLastReportBytes, firstMsg, msgSize);
							}
						}

						for (uint8 i = 1; i < messageCount; i++) {
							uint8 nextAddr[2];
							device->_EncodeAddr(device->fT44Address + 1 + (i * msgSize),
								nextAddr);
							status_t readStatus = device->_FetchBuffer(nextAddr, sizeof(nextAddr),
								msgBuffer, msgSize);
							if (readStatus == B_OK) {
								uint8 nextReportID = msgBuffer[0];
								if (nextReportID == MXT_REPORT_ID_INVALID)
									break;
							} else {
								ERROR("T44 message %u I2C read failed: %s\n", i,
									strerror(readStatus));
							}
						}
					}
				} else {
					ERROR("T44 I2C read failed: %s\n", strerror(countStatus));
					device->fReportStatus = B_IO_ERROR;
				}
			} else {
				uint8 addr[2];
				device->_EncodeAddr(device->fT5Address, addr);
				status_t status = device->_FetchBuffer(addr, sizeof(addr), msgBuffer,
					msgSize);
				if (status == B_OK) {
					uint8 reportID = msgBuffer[0];
					if (reportID != MXT_REPORT_ID_INVALID && reportID != 0) {
						// Dump raw message bytes so we can verify what the
						// device is actually returning on the wire.
						TRACE("Worker: T5 raw: ");
						for (uint8 j = 0; j < msgSize && j < 8; j++) {
							if (j > 0) dprintf(" ");
							dprintf("%02x", msgBuffer[j]);
						}
						dprintf("\n");

						memcpy((void*)device->fWorkerBuffer, msgBuffer, msgSize);
						gotValidReport = true;

						bool changed = memcmp(msgBuffer, device->fLastReportBytes,
								msgSize) != 0;
						if (changed) {
							memcpy(device->fLastReportBytes, msgBuffer, msgSize);
						}
					}
				} else {
					ERROR("T5 poll I2C read failed: %s\n", strerror(status));
					device->fReportStatus = B_IO_ERROR;
				}
			}
		}

		// At bottom of loop: try to deliver to outbox.
		// Only attempt if we have a valid report — test gotValidReport before
		// ever touching a semaphore. Non-blocking acquire of fReadySem tells
		// us the caller is ready to receive (it released fReadySem to signal
		// "I want data"). If we get the lock and have data, blast to outbox
		// and release fDataSem to wake the caller.
		if (gotValidReport) {
			status_t lockResult = acquire_sem_etc(device->fReadySem, 1,
				B_DO_NOT_RESCHEDULE, 0);
			if (lockResult == B_OK) {
				device->fCurrentReportLength = (int)msgSize;
				memcpy((void*)device->fCurrentReport, (const void*)device->fWorkerBuffer, msgSize);
				device->fReportStatus = B_OK;
				gotValidReport = false; // invalidate — caller owns it now
				release_sem(device->fDataSem); // count 0→1, wakes caller
			} else {
				// Caller hasn't released fReadySem yet. Yield to let the
				// caller run and request data. Don't overwrite buffer.
				snooze(1000); // 1ms yield
			}
		} else {
			device->_DrainMessages();
			snooze(50000); // 50ms backoff on I2C failure
		}
	}

	TRACE("Worker: exiting poll loop\n");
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
	TRACE_ALWAYS("Control: op=%u, fOpenCount=%d\n", op, fOpenCount);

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
			TRACE_ALWAYS("MS_IS_TOUCHPAD: areaEndX=%u, areaEndY=%u, edgeMotionWidth=%u\n",
				fHardwareSpecs.areaEndX, fHardwareSpecs.areaEndY,
				fHardwareSpecs.edgeMotionWidth);
			return user_memcpy(buffer, &fHardwareSpecs, sizeof(fHardwareSpecs));

		case MS_READ_TOUCHPAD:
		{
			touchpad_read read;
			memset(&read, 0, sizeof(read));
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

				TRACE("MS_READ_TOUCHPAD returning: event=%d, x=%" B_PRIu32
					" y=%" B_PRIu32 " btn=%" B_PRIu8 "\n",
					read.event, read.u.touchpad.xPosition,
					read.u.touchpad.yPosition, read.u.touchpad.buttons);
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
	// Caller is the expert protocol owner:
	// 1. Release fReadySem → "I want data" (count 1→0, gives worker a chance)
	// 2. Block on fDataSem → waiting for worker to populate outbox
	// 3. Read outbox while holding the data semaphore

	release_sem(fReadySem); // count 1→0, signals worker "I want data"

	status_t result = acquire_sem_etc(fDataSem, 1, 0, timeout);
	if (result != B_OK) {
		TRACE("_WaitForReport: fDataSem wait returned %s\n", strerror(result));
		return result;
	}

	// Worker has swapped fresh data into outbox. Read it.
	if (fReportStatus != B_OK)
		return fReportStatus;

	return B_OK;
}


status_t
MxtDevice::_ReadAndParseReport(touchpad_movement* info, bigtime_t timeout,
	int& zeroReportCount)
{
	status_t result = _WaitForReport(timeout);
	if (result != B_OK) {
		TRACE("_ReadAndParseReport: wait failed: %s\n", strerror(result));
		if (IsRemoved()) {
			TRACE("device has been removed\n");
			return B_DEV_NOT_READY;
		}

		if (result == B_INTERRUPTED)
			return result;

		if (result == B_TIMED_OUT)
			return result;

		// B_NO_INIT means the worker ran but couldn't produce a report
		// (I2C error, no valid messages). Don't spin — return B_BUSY to
		// let the input server retry on the next poll cycle.
		if (result == B_NO_INIT)
			return B_BUSY;

		TRACE("error waiting for report: %s\n", strerror(result));
		return B_BUSY;
	}

	TRACE("_ReadAndParseReport: wait succeeded, fReportStatus=%d\n",
		fReportStatus);

	// Copy raw message from worker — the caller is the expert interpreter.
	uint8 reportCopy[MXT_MSG_SIZE];
	memset(reportCopy, 0, MXT_MSG_SIZE);
	memcpy(reportCopy, (const void*)fCurrentReport, MIN(MXT_MSG_SIZE, fCurrentReportLength));

	// Dump raw outbox bytes so we can compare worker vs caller side.
	TRACE("_ReadAndParseReport: outbox raw: ");
	for (uint8 j = 0; j < fCurrentReportLength && j < 8; j++) {
		if (j > 0) dprintf(" ");
		dprintf("%02x", reportCopy[j]);
	}
	dprintf("\n");

	memset(info, 0, sizeof(*info));

	if (reportCopy[0] == 0 || reportCopy[0] == 0xFF) {
		TRACE("_ReadAndParseReport: invalid report ID 0x%02x, returning B_BUSY\n",
			reportCopy[0]);
		return B_BUSY;
	}

	// Parse touch report based on T9 or T100 format.
	// Per Windows driver (atmel.c, AtmelTPProcessMessage):
	//   message[0] = report ID
	//   message[1] = flags byte (detect/press/release + contact ID)
	//   message[2+] = data fields

	uint8 flags = reportCopy[1];
	uint8 fingers = flags & 0x0F;  // contact ID from bits [3:0]

	if (fHasT100) {
		if (fCurrentReportLength >= 7) {
			// T100 message format:
			//   [0] report ID, [1] flags, [2-3] X (LE), [4-5] Y (LE),
			//   [6] area, [7] amplitude
			info->xPosition = reportCopy[2] | (reportCopy[3] << 8);
			info->yPosition = reportCopy[4] | (reportCopy[5] << 8);

			// T100 flags: bits [7]=detect, [6:4]=type
			uint8 type = (flags & 0x70) >> 4;
			if (type == 1 || type == 2 || type == 5) {
				info->buttons = (flags & 0x80) ? 1 : 0;
			}

			info->zPressure = reportCopy[6];
			info->fingers = fingers;
		} else {
			return B_BUSY;
		}
	} else if (fHasT9) {
		if (fCurrentReportLength >= 5) {
			// T9 message format:
			//   [0] report ID, [1] flags, [2] X_hi, [3] Y_hi,
			//   [4] X_lo[7:4]|Y_lo[3:0], [5] area, [6] amplitude
			uint16_t rawX = (reportCopy[2] << 4) | ((reportCopy[4] >> 4) & 0xf);
			uint16_t rawY = (reportCopy[3] << 4) | (reportCopy[4] & 0xf);

			// Clamp to hardware range so output matches areaEndX/Y.
			if (fTouchXRange > 0 && rawX > fTouchXRange)
				rawX = fTouchXRange;
			if (fTouchYRange > 0 && rawY > fTouchYRange)
				rawY = fTouchYRange;

			info->xPosition = rawX;
			info->yPosition = rawY;

			// T9 flags: bit[6]=press → button press
			info->buttons = (flags & MXT_T9_PRESS) ? 1 : 0;

			info->zPressure = reportCopy[5];  // area as pressure proxy
			info->fingers = fingers;
		}
	}

	TRACE("Touch: x=%u, y=%u, btn=0x%02x, press=%u\n",
		info->xPosition, info->yPosition, info->buttons,
		(int)(flags & MXT_T9_PRESS));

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

	// BayTrail DesignWare I2C controllers require separate transactions for
	// the address pointer write and the data read. Combining them into a
	// single repeated-start transaction causes the controller to generate
	// the RESTART too quickly — the device doesn't have time to latch the
	// register address before the read phase begins. This matches the Windows
	// driver's two-transaction approach (mxt_read_reg).
	status_t status = _ExecCommand(I2C_OP_WRITE_STOP, cmd, cmdLength,
		NULL, 0);
	if (status != B_OK)
		return status;

	// Give the device time to latch the register address internally.
	// Linux atmel_mxt_ts uses 10us; we use 50us for margin on BayTrail.
	snooze(50);

	status = _ExecCommand(I2C_OP_READ_STOP, NULL, 0, buffer, bufferLength);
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
// I2C wire helpers — address bytes are little-endian on the wire.
// Matches the Windows driver's mxt_read_reg / mxt_write_reg_buf which
// sends {reg & 0xff, reg >> 8} (low byte first, high byte second).
// ----------------------------------------------------------------

void
MxtDevice::_EncodeAddr(uint16 addr, uint8* out)
{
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
	dprintf("i2c_atmel_mxt: Object Table raw (%" B_PRIu32 " bytes): ", (uint32)tableSize);
	for (uint32 i = 0; i < tableSize; i++) {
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

	TRACE_ALWAYS("Object table parsing complete: T9=%s(addr=0x%04x, "
		"IDs=%u-%u), T100=%s(addr=0x%04x, IDs=%u-%u), T5=0x%04x(%u bytes), "
		"T6=0x%04x, T44=0x%04x\n",
		fHasT9 ? "yes" : "no", fT9Address, fT9ReportIDMin, fT9ReportIDMax,
		fHasT100 ? "yes" : "no", fT100Address, fT100ReportIDMin,
		fT100ReportIDMax, fT5Address, fT5MsgSize,
		fT6Address, fT44Address);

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

	TRACE_ALWAYS("Final touch resolution: X=%u, Y=%u (%s)\n",
		fTouchXRange, fTouchYRange,
		fHasT9 ? "T9" : (fHasT100 ? "T100" : "none"));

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
MxtDevice::_DrainMessages()
{
	// Drain all pending messages from the device. The Windows driver calls
	// AtmelTPProcessMessagesUntilInvalid after parsing the object table and
	// before resetting — this clears any stale messages accumulated during
	// power-on or firmware initialization. Without this, the device may be
	// in an undefined state when we issue a soft reset.
	//
	// We read up to max_reportid messages from T5 (or T44+T5 if available).
	// Each message is processed; when we encounter report ID 0xFF (invalid),
	// the drain stops. This matches the Windows driver's behavior exactly.

	if (fT5Address == 0 || fT5MsgSize == 0)
		return B_ERROR;

	uint32 maxMsgs = fT9ReportIDMax;
	if (maxMsgs == 0)
		maxMsgs = fT100ReportIDMax;
	if (maxMsgs == 0)
		maxMsgs = 16; // safety fallback

	uint8 msgBuffer[MXT_MSG_SIZE];
	uint8 tries = 2;
	uint8 readCount = 0;

	do {
		uint8 addr[2];
		_EncodeAddr(fT5Address, addr);
		status_t status = _FetchBuffer(addr, sizeof(addr),
			msgBuffer, fT5MsgSize);
		if (status != B_OK)
			break;

		readCount = 0;
		for (uint32 i = 0; i < maxMsgs; i++) {
			uint8 reportID = msgBuffer[0];
			if (reportID == MXT_REPORT_ID_INVALID || reportID == 0)
				break; // invalid message — drain complete

			readCount++;

			// Check if this is a T6 command message (status + CRC)
			if (reportID == fT6ReportID)
				continue; // ignore command processor messages

			// Check if this is a T9 or T100 touch message
			if (fHasT9 && reportID >= fT9ReportIDMin && reportID <= fT9ReportIDMax)
				continue;
			if (fHasT100 && reportID >= fT100ReportIDMin && reportID <= fT100ReportIDMax)
				continue;
		}

		// If we read fewer messages than max, we hit an invalid one — done
		if (readCount < maxMsgs)
			break;
	} while (--tries > 0);

	return B_OK;
}


status_t
MxtDevice::_ApplyDefaultConfig()
{
	// The ChromeOS UEFI firmware (MrChromebox) already programs the
	// device with working configuration. We skip config download entirely
	// and rely on the firmware-provided state, matching the Windows driver
	// approach which does not download a config file.
	TRACE("_ApplyDefaultConfig: skipping (firmware provides config)\n");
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
// Full initialization sequence — matches Windows driver BOOTTRACKPAD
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

	// Phase 3: Drain all pending messages. The Windows driver calls
	// AtmelTPProcessMessagesUntilInvalid after parsing the object table
	// and before doing anything else. This clears any stale messages
	// accumulated during power-on or firmware initialization, ensuring
	// we start from a clean state.
	TRACE("Phase 3: Draining pending messages\n");
	status = _DrainMessages();
	if (status != B_OK) {
		ERROR("failed to drain messages\n");
		// Non-fatal — continue anyway
	}

	// Phase 4: Read touch resolution — BEFORE soft reset. The Windows
	// driver reads T9/T100 range registers while the firmware-provided
	// configuration is still active. If we reset first, the chip returns
	// to factory defaults where range registers are 0x0.
	TRACE("Phase 4: Reading touch resolution (pre-reset)\n");
	status = _ReadTouchResolution();
	if (status == B_OK) {
		fHardwareSpecs.areaEndX = fTouchXRange;
		fHardwareSpecs.areaEndY = fTouchYRange;
		TRACE("Touchpad dimensions (pre-reset): %dx%d\n", fTouchXRange, fTouchYRange);
	} else {
		ERROR("failed to read touch resolution: %s\n", strerror(status));
	}

	// Phase 5: Soft reset — the Windows driver does this even without
	// config download. This clears any stale device state and ensures
	// we start from a known baseline before applying configuration.
	TRACE("Phase 5: Sending soft reset...\n");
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

	// Phase 5b: Drain stale messages post-reset. Per spec Section 4.2, the
	// change line and message queue may present stale or invalid contents
	// for ~100ms after any reset. We drain once to clear the queue before
	// trusting events.
	TRACE("Phase 5b: Draining post-reset messages\n");
	status = _DrainMessages();
	if (status != B_OK) {
		ERROR("failed to drain post-reset messages\n");
	}

	// Phase 6: Apply essential configuration. The Windows driver writes
	// T9 Ctrl=0x83 (enables DETECT + PRESS detection) in its boot timer
	// callback, which fires 200ms after the soft reset. We replicate this
	// by waiting a short time for the device to exit reset state, then
	// writing the essential registers. This is critical — without T9 Ctrl
	// = 0x83 the controller generates no touch messages.
	TRACE("Phase 6: Applying essential configuration...\n");
	snooze(10000); // 10ms delay for device to exit reset state
	status = _WriteEssentialConfig();
	if (status != B_OK) {
		ERROR("failed to apply essential config\n");
		// Non-fatal — continue anyway, firmware may have set reasonable defaults
	}

	// Worker thread — polls T5 for touch reports
	_StartWorker();

	// KDL timebomb — fires 120 seconds after init, drops into kernel debugger
	// so you can inspect input server / desktop state with working input.
	_StartPanicTimer();

	TRACE("Initialization sequence complete\n");
	return B_OK;
}
