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


// The maXTouch device maintains an internal circular message buffer.
// When it overflows, old messages are dropped — the hardware does lossy
// sampling for us. We block until messages arrive (ISR emulation), drain
// the queue, and return. No worker thread needed; the device queue is
// our FIFO and the input server's RT thread is our wait context.

// Cap on B_INFINITE_TIMEOUT from input server. We poll T44 every 1ms;
// 100ms gives us time to detect device removal via IsRemoved() check.
#define MXT_POLL_SLEEP_US		1000	// 1ms between T44 checks
#define MXT_BLOCK_CAP_US		100000	// 100ms max block


MxtDevice::MxtDevice(device_node* parent, i2c_device_interface* i2c,
	i2c_device i2cCookie)
	:	fStatus(B_NO_INIT),
		fOpenCount(0),
		fRemoved(false),
		fPublishPath(NULL),
		fParent(parent),
		fI2C(i2c),
		fI2CCookie(i2cCookie),
		fHasT9(false),
		fHasT100(false),
		fT9Address(0),
		fT9ReportIDMin(0),
		fT9ReportIDMax(0),
		fT9Orientation(0),
		fT100Address(0),
		fT100ReportIDMin(0),
		fT100ReportIDMax(0),
		fT5Address(0),
		fT5MsgSize(0),
		fT44Address(0),
		fT6Address(0),
		fT7Address(0),
		fT7Idle(MXT_DEFAULT_T7_IDLE),
		fT7Active(MXT_DEFAULT_T7_ACTIVE),
		fT18Address(0),
		fT19ReportID(0),
		fTouchXRange(0),
		fTouchYRange(0),
		fTouchXSize(0),
		fTouchYSize(0)
{
	TRACE("Creating MXT device\n");

	// Initialize hardware specs defaults
	fHardwareSpecs.areaStartX = 0;
	fHardwareSpecs.areaStartY = 0;
	fHardwareSpecs.edgeMotionWidth = 55;
	fHardwareSpecs.minPressure = 0;
	fHardwareSpecs.realMaxPressure = 255;
	fHardwareSpecs.maxPressure = 255;

	fStatus = B_OK;
}


MxtDevice::~MxtDevice()
{
	free(fPublishPath);
}


// ----------------------------------------------------------------#
// I/O control — input server protocol
// ----------------------------------------------------------------#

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
			TRACE_ALWAYS("MS_IS_TOUCHPAD: areaEndX=%u, areaEndY=%u\n",
				fHardwareSpecs.areaEndX, fHardwareSpecs.areaEndY);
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


bool
MxtDevice::IsRemoved() const
{
	return fRemoved;
}


// ----------------------------------------------------------------#
// Input server protocol — wait and parse
// ----------------------------------------------------------------#

status_t
MxtDevice::_WaitForReport(bigtime_t timeout)
{
	// ISR emulation: block until the device has messages, polling T44
	// with brief sleeps. The device's circular buffer drops old messages
	// on overflow — newest events (releases) always survive.

	if (fT5Address == 0 || fT5MsgSize == 0)
		return B_NO_INIT;

	// Cap infinite/large timeouts so IsRemoved() can unblock us.
	bigtime_t effectiveTimeout = timeout;
	if (effectiveTimeout < 0 || effectiveTimeout > MXT_BLOCK_CAP_US)
		effectiveTimeout = MXT_BLOCK_CAP_US;

	bigtime_t endTime = system_time() + effectiveTimeout;
	uint8 addr[2];
	_EncodeAddr(fT44Address, addr);

	while (!IsRemoved()) {
		uint8 countBuf[1];
		status_t status = _FetchBuffer(addr, sizeof(addr), countBuf, 1);
		if (status == B_OK && countBuf[0] > 0 && countBuf[0] < 0xFF)
			return B_OK;	// messages available

		bigtime_t remaining = endTime - system_time();
		if (remaining <= 0)
			return B_TIMED_OUT;

		snooze(MIN(MXT_POLL_SLEEP_US, remaining));
	}

	return B_DEV_NOT_READY;
}


status_t
MxtDevice::_ReadAndParseReport(touchpad_movement* info, bigtime_t timeout,
	int& zeroReportCount)
{
	if (IsRemoved())
		return B_DEV_NOT_READY;

	status_t result = _WaitForReport(timeout);
	if (result != B_OK) {
		if (result == B_INTERRUPTED)
			return result;
		if (result == B_TIMED_OUT)
			return result;
		return B_BUSY;
	}

	// Messages available — drain queue and aggregate into touch state
	mxt_touch_state state;
	memset(&state, 0, sizeof(state));

	result = _ReadAndAggregateMessages(state);
	if (result != B_OK)
		return B_BUSY;

	// Build touchpad_movement from aggregated state
	memset(info, 0, sizeof(*info));
	info->xPosition = state.x;
	info->yPosition = state.y;
	info->zPressure = state.pressure;
	info->buttons = state.button ? 1 : 0;

	// fingers: bitmask of active contacts (bit n = contact n+1).
	// TouchpadMovement::two_fingers() uses count_set_bits(fingers).
	// We report a bitmask matching our contact count.
	if (state.contactCount > 0)
		info->fingers = (1u << MIN(state.contactCount, 32)) - 1;

	// fingerWidth: 0=2-finger scroll, 1=3+, 2=pen, 4-7=normal, 8-14=wide, 15=max.
	// CRITICAL: leaving this at 0 (from memset) triggers two-finger scrolling!
	// We report 4 (normal single-finger) for one contact, scale up for more.
	if (state.contactCount == 0) {
		info->fingerWidth = 4;
	} else if (state.contactCount == 1) {
		info->fingerWidth = 4;
	} else {
		info->fingerWidth = MIN(15, 4 + state.contactCount);
	}

	TRACE("Touch: contacts=%d, x=%" B_PRIu32 " y=%" B_PRIu32
		" btn=%u, pressure=%" B_PRIu8 "\n",
		state.contactCount, info->xPosition, info->yPosition,
		info->buttons, info->zPressure);

	return B_OK;
}


// ----------------------------------------------------------------#
// I2C transport
// ----------------------------------------------------------------#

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

	// BayTrail DesignWare I2C: separate write (set address pointer) and read.
	status_t status = _ExecCommand(I2C_OP_WRITE_STOP, cmd, cmdLength,
		NULL, 0);
	if (status != B_OK)
		return status;

	snooze(50);	// 50us for device to latch register address

	status = _ExecCommand(I2C_OP_READ_STOP, NULL, 0, buffer, bufferLength);
	if (status != B_OK)
		return status;

	if (bufferLength == 1) {
		TRACE("_FetchBuffer addr 0x%02x%02x: read byte=0x%02x\n",
			cmd[0], cmd[1], static_cast<uint8*>(buffer)[0]);
	}

	return B_OK;
}


void
MxtDevice::_EncodeAddr(uint16 addr, uint8* out)
{
	out[0] = addr & 0xff;		// little-endian on wire
	out[1] = addr >> 8;
}


// ----------------------------------------------------------------#
// OBP discovery — info block and object table
// ----------------------------------------------------------------#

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

	TRACE_ALWAYS("Info Block: family=0x%02x, variant=0x%02x, "
		"version=%u.%u, build=%u\n",
		data[0], data[1],
		(data[2] >> 4) & 0x0F, data[2] & 0x0F, data[3]);
	TRACE_ALWAYS("Info Block: xSize=%u, ySize=%u, numObjects=%u\n",
		data[4], data[5], data[6]);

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
	// Read object count from info block offset 6
	uint8 encoded[2];
	_EncodeAddr(0x0006, encoded);
	uint8 data[1];

	snooze(500);	// settle after info block read

	status_t status = _FetchBuffer(encoded, sizeof(encoded), data, sizeof(data));
	if (status != B_OK) {
		ERROR("failed to read object count: %s\n", strerror(status));
		return status;
	}

	uint8 numObjects = data[0];
	TRACE("_ParseObjectTable: numObjects=%u\n", numObjects);

	if (numObjects == 0) {
		ERROR("object count is zero\n");
		return B_ERROR;
	}

	// Read full object table (6 bytes per entry, starts at 0x0007)
	size_t tableSize = numObjects * 6;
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

	// Dump raw object table for debugging
	TRACE("Object Table raw (%" B_PRIu32 " bytes): ", (uint32)tableSize);
	for (uint32 i = 0; i < tableSize && i < 48; i++) {
		if (i % 12 == 0)
			dprintf("\n");
		dprintf("0x%02x ", tableData[i]);
	}
	dprintf("\n");

	delete[] tableData;

	// Cache addresses and report ID ranges for objects we care about
	for (size_t i = 0; i < fObjectTable.CountObjects(); i++) {
		const mxt_object_entry& obj = *fObjectTable.ObjectAt(i);

		switch (obj.type) {
			case MXT_OBJECT_TYPE_T5: {
				fT5Address = (uint16)obj.startAddress;
				// Message size excludes checksum byte (CRC disabled on this device)
				fT5MsgSize = (uint8)(obj.size - 1);
				TRACE("T5: addr=0x%04x, msgSize=%u\n", fT5Address, fT5MsgSize);
				break;
			}
			case MXT_OBJECT_TYPE_T6:
				fT6Address = (uint16)obj.startAddress;
				TRACE("T6: addr=0x%04x\n", fT6Address);
				break;
			case MXT_OBJECT_TYPE_T7:
				fT7Address = (uint16)obj.startAddress;
				TRACE("T7: addr=0x%04x\n", fT7Address);
				break;
			case MXT_OBJECT_TYPE_T9: {
				fHasT9 = true;
				fT9Address = (uint16)obj.startAddress;
				fT9ReportIDMin = _ReportIDMinAt(i);
				fT9ReportIDMax = _ReportIDMaxAt(i);
				TRACE("T9: addr=0x%04x, reportIDs=%u-%u\n",
					fT9Address, fT9ReportIDMin, fT9ReportIDMax);
				break;
			}
			case MXT_OBJECT_TYPE_T100: {
				fHasT100 = true;
				fT100Address = (uint16)obj.startAddress;
				fT100ReportIDMin = _ReportIDMinAt(i);
				fT100ReportIDMax = _ReportIDMaxAt(i);
				TRACE("T100: addr=0x%04x, reportIDs=%u-%u\n",
					fT100Address, fT100ReportIDMin, fT100ReportIDMax);
				break;
			}
			case MXT_OBJECT_TYPE_T18:
				fT18Address = (uint16)obj.startAddress;
				TRACE("T18: addr=0x%04x\n", fT18Address);
				break;
			case MXT_OBJECT_TYPE_T19:
				fT19ReportID = _ReportIDMinAt(i);
				TRACE("T19: reportID=%u\n", fT19ReportID);
				break;
			case MXT_OBJECT_TYPE_T44:
				fT44Address = (uint16)obj.startAddress;
				TRACE("T44: addr=0x%04x\n", fT44Address);
				break;
		}
	}

	TRACE_ALWAYS("Object table: T9=%s(0x%04x,%u-%u), T100=%s(0x%04x,%u-%u), "
		"T5=0x%04x(%u), T6=0x%04x, T44=0x%04x\n",
		fHasT9 ? "yes" : "no", fT9Address, fT9ReportIDMin, fT9ReportIDMax,
		fHasT100 ? "yes" : "no", fT100Address, fT100ReportIDMin,
		fT100ReportIDMax, fT5Address, fT5MsgSize,
		fT6Address, fT44Address);

	return B_OK;
}


// ----------------------------------------------------------------#
// OBP configuration — power, touch resolution, essential registers
// ----------------------------------------------------------------#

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

	status_t status = _FetchBuffer(encoded, sizeof(encoded), data, sizeof(data));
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
	status = _ExecCommand(I2C_OP_WRITE_STOP, writeCmd, sizeof(writeCmd), NULL, 0);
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
		uint8 encoded[2];
		uint8 data[2];

		// T9 X Range at offset 18 (2 bytes LE)
		_EncodeAddr(fT9Address + 18, encoded);
		status = _FetchBuffer(encoded, sizeof(encoded), data, sizeof(data));
		if (status == B_OK) {
			fTouchXRange = data[0] | (data[1] << 8);
			TRACE("T9 X Range: %u\n", fTouchXRange);
		}

		// T9 Y Range at offset 20 (2 bytes LE)
		if (status == B_OK) {
			_EncodeAddr(fT9Address + 20, encoded);
			status = _FetchBuffer(encoded, sizeof(encoded), data, sizeof(data));
		}
		if (status == B_OK) {
			fTouchYRange = data[0] | (data[1] << 8);
			TRACE("T9 Y Range: %u\n", fTouchYRange);
		}

		// T9 X Size at offset 3, Y Size at offset 4
		if (fT9Address != 0) {
			_EncodeAddr(fT9Address + 3, encoded);
			_FetchBuffer(encoded, sizeof(encoded), data, sizeof(data));
			if (status == B_OK) {
				fTouchXSize = data[0];
				fTouchYSize = data[1];
			}
		}

		// T9 Orientation at offset 9
		if (fT9Address != 0) {
			uint8 orient[1];
			_EncodeAddr(fT9Address + 9, encoded);
			_FetchBuffer(encoded, sizeof(encoded), orient, sizeof(orient));
			fT9Orientation = orient[0];
			TRACE("T9 Orientation: 0x%02x\n", fT9Orientation);
		}

		// Fallback if range reads failed or returned zero
		if (fTouchXRange == 0) {
			TRACE("T9 X Range is zero, defaulting to 1023\n");
			fTouchXRange = 1023;
		}
		if (fTouchYRange == 0) {
			TRACE("T9 Y Range is zero, defaulting to 1023\n");
			fTouchYRange = 1023;
		}
	} else if (fHasT100) {
		uint8 encoded[2];
		uint8 data[2];

		// T100 X Range at offset 13
		_EncodeAddr(fT100Address + 13, encoded);
		status = _FetchBuffer(encoded, sizeof(encoded), data, sizeof(data));
		if (status == B_OK) {
			fTouchXRange = data[0] | (data[1] << 8);
			TRACE("T100 X Range: %u\n", fTouchXRange);
		}

		// T100 Y Range at offset 24
		if (status == B_OK) {
			_EncodeAddr(fT100Address + 24, encoded);
			status = _FetchBuffer(encoded, sizeof(encoded), data, sizeof(data));
		}
		if (status == B_OK) {
			fTouchYRange = data[0] | (data[1] << 8);
			TRACE("T100 Y Range: %u\n", fTouchYRange);
		}

		if (fTouchXRange == 0) {
			fTouchXRange = 1023;
		}
		if (fTouchYRange == 0) {
			fTouchYRange = 1023;
		}
	}

	TRACE_ALWAYS("Touch resolution: X=%u, Y=%u (%s)\n",
		fTouchXRange, fTouchYRange,
		fHasT9 ? "T9" : (fHasT100 ? "T100" : "none"));

	return status;
}


status_t
MxtDevice::_WriteEssentialConfig()
{
	status_t status = B_OK;

	// T7 (Power Config): Active=20, Idle=100
	if (fT7Address != 0) {
		uint8 encoded[2];
		_EncodeAddr(fT7Address, encoded);
		uint8 t7Cmd[] = { encoded[0], encoded[1], MXT_DEFAULT_T7_ACTIVE,
			MXT_DEFAULT_T7_IDLE };
		status = _ExecCommand(I2C_OP_WRITE_STOP, t7Cmd, sizeof(t7Cmd), NULL, 0);
		if (status != B_OK) {
			ERROR("failed to write T7 power config\n");
			return status;
		}
		TRACE("T7 written: active=%u, idle=%u\n", MXT_DEFAULT_T7_ACTIVE,
			MXT_DEFAULT_T7_IDLE);
	}

	// T9 Ctrl=0x83: enable scan + report + auto mode
	// This is critical — without it the controller generates no messages.
	if (fHasT9 && fT9Address != 0) {
		uint8 encoded[2];
		_EncodeAddr(fT9Address, encoded);
		uint8 t9Cmd[] = { encoded[0], encoded[1], 0x83 };
		status = _ExecCommand(I2C_OP_WRITE_STOP, t9Cmd, sizeof(t9Cmd), NULL, 0);
		if (status != B_OK) {
			ERROR("failed to write T9 Ctrl\n");
			return status;
		}
		TRACE("T9 Ctrl written: 0x83\n");
	}

	// T18 Ctrl=0x00: default interrupt behavior
	if (fT18Address != 0) {
		uint8 encoded[2];
		_EncodeAddr(fT18Address, encoded);
		uint8 t18Cmd[] = { encoded[0], encoded[1], 0x00 };
		status = _ExecCommand(I2C_OP_WRITE_STOP, t18Cmd, sizeof(t18Cmd), NULL, 0);
		if (status != B_OK) {
			ERROR("failed to write T18 Ctrl\n");
			return status;
		}
		TRACE("T18 Ctrl written: 0x00\n");
	}

	return status;
}


status_t
MxtDevice::_ApplyDefaultConfig()
{
	// ChromeOS UEFI firmware already programs the device. We skip config
	// download and rely on firmware-provided state.
	TRACE("_ApplyDefaultConfig: skipping (firmware provides config)\n");
	return B_OK;
}


// ----------------------------------------------------------------#
// Message queue — drain, parse, aggregate
// ----------------------------------------------------------------#

status_t
MxtDevice::_DrainInitMessages()
{
	// Drain stale messages accumulated during power-on or reset.
	// Read from T44 count and discard all messages.
	if (fT44Address == 0 || fT5MsgSize == 0)
		return B_ERROR;

	uint8 addr[2];
	_EncodeAddr(fT44Address, addr);

	// Read count + first message in one burst
	uint8 buf[MXT_MSG_SIZE];
	size_t readSize = MIN((size_t)(1 + fT5MsgSize), sizeof(buf));
	status_t status = _FetchBuffer(addr, sizeof(addr), buf, readSize);
	if (status != B_OK)
		return status;

	uint8 count = buf[0];
	if (count == 0 || count >= 0xFF)
		return B_OK;

	// Read remaining messages from T5 address (auto-incrementing)
	uint8 t5Addr[2];
	_EncodeAddr(fT5Address, t5Addr);

	for (uint8 i = 1; i < count; i++) {
		_FetchBuffer(t5Addr, sizeof(t5Addr), buf, fT5MsgSize);
	}

	TRACE("Drained %u init messages\n", count);
	return B_OK;
}


status_t
MxtDevice::_ReadAndAggregateMessages(mxt_touch_state& state)
{
	// Read T44 message count + first message in one burst read.
	// Per spec Section 9.4: the message-count object sits immediately before
	// the message object, so a single burst returns count byte + first message.

	if (fT44Address == 0 || fT5MsgSize == 0)
		return B_ERROR;

	uint8 addr[2];
	_EncodeAddr(fT44Address, addr);

	uint8 buf[MXT_MSG_SIZE];
	size_t readSize = MIN((size_t)(1 + fT5MsgSize), sizeof(buf));
	status_t status = _FetchBuffer(addr, sizeof(addr), buf, readSize);
	if (status != B_OK) {
		ERROR("T44 read failed: %s\n", strerror(status));
		return status;
	}

	uint8 count = buf[0];
	if (count == 0)
		return B_OK;	// no messages

	if (count >= 0xFF) {
		ERROR("invalid message count: %u\n", count);
		return B_ERROR;
	}

	// Process first message (already in buf[1..msgSize])
	status = _ProcessMessage(buf + 1, fT5MsgSize, state);
	if (status != B_OK)
		return status;

	// Read remaining messages from T5 address (device auto-increments pointer)
	uint8 t5Addr[2];
	_EncodeAddr(fT5Address, t5Addr);

	for (uint8 i = 1; i < count; i++) {
		status = _FetchBuffer(t5Addr, sizeof(t5Addr), buf, fT5MsgSize);
		if (status != B_OK) {
			ERROR("message %u read failed: %s\n", i, strerror(status));
			break;
		}
		_ProcessMessage(buf, fT5MsgSize, state);
	}

	// Check T6 status for overflow — indicates the device dropped messages
	// because the queue filled faster than we drained. This is expected during
	// rapid multi-touch; the device preserves newest events (releases).
	if (fT6Address != 0) {
		uint8 t6Status[1];
		uint8 t6Addr[2];
		_EncodeAddr(fT6Address, t6Addr);
		if (_FetchBuffer(t6Addr, sizeof(t6Addr), t6Status, 1) == B_OK) {
			if (t6Status[0] & 0x40) {	// bit 6 = overflow
				TRACE("T6 overflow — device dropped old messages\n");
			}
		}
	}

	// Compute centroid from all active contacts
	if (state.contactCount > 0) {
		state.x /= state.contactCount;
		state.y /= state.contactCount;
		state.pressure /= state.contactCount;
		state.fingers = (uint8)state.contactCount;
	}

	// Apply orientation transform (spec Section 11.1)
	if (fHasT9 && state.contactCount > 0) {
		if (fT9Orientation & 0x01) {		// switch X/Y
			uint16 tmp = state.x;
			state.x = state.y;
			state.y = tmp;
		}
		if (fT9Orientation & 0x02) {		// invert X
			state.x = fTouchXRange - state.x;
		}
		if (fT9Orientation & 0x04) {		// invert Y
			state.y = fTouchYRange - state.y;
		}
	}

	// Flip Y for screen space: device Y=0 is top of touchpad,
	// screen Y=0 is bottom. Always apply regardless of orientation.
	if (state.contactCount > 0) {
		state.y = fTouchYRange - state.y;
	}

	return B_OK;
}


status_t
MxtDevice::_ProcessMessage(const uint8* msg, size_t msgSize,
	mxt_touch_state& state)
{
	if (msg == NULL || msgSize < 2)
		return B_OK;

	uint8 reportID = msg[0];

	// Skip invalid/empty messages
	if (reportID == MXT_REPORT_ID_INVALID || reportID == 0)
		return B_OK;

	// T9 legacy touch message
	if (fHasT9 && reportID >= fT9ReportIDMin && reportID <= fT9ReportIDMax) {
		return _ParseT9Message(msg, msgSize, state);
	}

	// T100 modern touch message
	if (fHasT100 && reportID >= fT100ReportIDMin
		&& reportID <= fT100ReportIDMax) {
		return _ParseT100Message(msg, msgSize, state);
	}

	// T19 GPIO (clickpad button) — handled below if we have a T19
	if (fT19ReportID != 0 && reportID == fT19ReportID) {
		// GPIO bits are active-low: a clear bit means pressed
		if (msgSize >= 2) {
			uint8 gpioState = msg[1];
			// Bit 0 = primary button (active-low)
			if (!(gpioState & 0x01))
				state.button = true;
		}
		return B_OK;
	}

	// T6 command/status, T22 noise, etc. — silently ignored
	return B_OK;
}


status_t
MxtDevice::_ParseT9Message(const uint8* msg, size_t msgSize,
	mxt_touch_state& state)
{
	// T9 message format (spec Section 10.3):
	// [0] report ID, [1] flags, [2] X high, [3] Y high,
	// [4] X lo[7:4] | Y lo[3:0], [5] area, [6] amplitude, [7] vector

	if (msgSize < 7)
		return B_OK;

	uint8 flags = msg[1];

	// Skip suppressed contacts
	if (flags & MXT_T9_SUPPRESS)
		return B_OK;

	// Reconstruct 12-bit coordinates
	uint16 x = (msg[2] << 4) | ((msg[4] >> 4) & 0xf);
	uint16 y = (msg[3] << 4) | (msg[4] & 0xf);

	// Downscale to 10-bit if range < 1024 (spec Section 10.3)
	if (fTouchXRange < 1024)
		x >>= 2;
	if (fTouchYRange < 1024)
		y >>= 2;

	// Clamp to hardware range
	if (x > fTouchXRange)
		x = fTouchXRange;
	if (y > fTouchYRange)
		y = fTouchYRange;

	uint8 area = msg[5];
	uint8 amplitude = msg[6];
	(void)amplitude;	// used in TRACE below
	bool detect = (flags & MXT_T9_DETECT) != 0;

	TRACE("T9: id=0x%02x flags=0x%02x x=%u y=%u area=%u amp=%u\n",
		msg[0], flags, x, y, area, amplitude);

	// Accumulate contact into state.
	// Button state comes from T19 GPIO (clickpad), NOT from touch flags.
	// DETECT/PRESS control per-contact tip switch in HID, not the mouse button.
	if (detect) {
		state.x += x;
		state.y += y;
		state.pressure += area;
		state.contactCount++;
	}

	return B_OK;
}


status_t
MxtDevice::_ParseT100Message(const uint8* msg, size_t msgSize,
	mxt_touch_state& state)
{
	// T100 message format (spec Section 10.4):
	// [0] report ID, [1] flags, [2-3] X (LE), [4-5] Y (LE),
	// [6+] auxiliary bytes per aux-enable field

	if (msgSize < 6)
		return B_OK;

	uint8 flags = msg[1];
	uint8 type = (flags & 0x70) >> 4;
	bool detect = (flags & 0x80) != 0;

	// Skip non-active contact types
	if (type == MXT_T100_TYPE_HOVER_FINGER || type == MXT_T100_TYPE_LARGE)
		return B_OK;

	uint16 x = msg[2] | (msg[3] << 8);
	uint16 y = msg[4] | (msg[5] << 8);

	// Clamp to hardware range
	if (x > fTouchXRange)
		x = fTouchXRange;
	if (y > fTouchYRange)
		y = fTouchYRange;

	uint8 area = 0;
	uint8 amplitude = 0;
	if (msgSize >= 7)
		amplitude = msg[6];
	if (msgSize >= 8)
		area = msg[7];

	TRACE("T100: id=0x%02x type=%u x=%u y=%u area=%u amp=%u\n",
		msg[0], type, x, y, area, amplitude);

	// Accumulate contact into state.
	// Button state comes from T19 GPIO (clickpad), NOT from touch flags.
	if (detect && (type == MXT_T100_TYPE_FINGER
		|| type == MXT_T100_TYPE_PASSIVE_STYLUS
		|| type == MXT_T100_TYPE_GLOVE)) {
		state.x += x;
		state.y += y;
		state.pressure += area;
		state.contactCount++;
	}

	return B_OK;
}


// ----------------------------------------------------------------#
// Full initialization sequence
// ----------------------------------------------------------------#

status_t
MxtDevice::Initialize()
{
	TRACE("Starting maXTouch initialization\n");

	// Phase 1: Read Information Block
	status_t status = _ReadInfoBlock();
	if (status != B_OK) {
		ERROR("failed to read info block\n");
		return status;
	}

	// Phase 2: Parse Object Table
	status = _ParseObjectTable();
	if (status != B_OK) {
		ERROR("failed to parse object table\n");
		return status;
	}

	// Phase 3: Drain pending messages from boot
	TRACE("Draining pending messages\n");
	_DrainInitMessages();	// non-fatal if fails

	// Phase 4: Read touch resolution (before reset — firmware config active)
	status = _ReadTouchResolution();
	if (status == B_OK) {
		// Apply orientation swap to specs (matches Windows driver)
		if (fHasT9 && (fT9Orientation & 0x01)) {
			fHardwareSpecs.areaEndX = fTouchYRange;
			fHardwareSpecs.areaEndY = fTouchXRange;
		} else {
			fHardwareSpecs.areaEndX = fTouchXRange;
			fHardwareSpecs.areaEndY = fTouchYRange;
		}
		TRACE("Touchpad dimensions: %dx%d (orientation 0x%02x)\n",
			fHardwareSpecs.areaEndX, fHardwareSpecs.areaEndY, fT9Orientation);
	} else {
		ERROR("failed to read touch resolution\n");
		// Fallback
		fHardwareSpecs.areaEndX = 1023;
		fHardwareSpecs.areaEndY = 1023;
		fTouchXRange = 1023;
		fTouchYRange = 1023;
	}

	// Phase 5: Soft reset
	TRACE("Sending soft reset...\n");
	uint8 encoded[2];
	_EncodeAddr(fT6Address, encoded);
	uint8 resetCmd[] = { encoded[0], encoded[1], MXT_T6_CMD_SOFT_RESET };
	status = _ExecCommand(I2C_OP_WRITE_STOP, resetCmd, sizeof(resetCmd), NULL, 0);
	if (status != B_OK) {
		ERROR("failed to send soft reset\n");
		return status;
	}

	// Wait for RESET bit to clear (up to 100ms)
	for (int i = 0; i < 100; i++) {
		uint8 data[1];
		_EncodeAddr(fT6Address, encoded);
		status = _FetchBuffer(encoded, sizeof(encoded), data, sizeof(data));
		if (status == B_OK && !(data[0] & 0x01))
			break;
		snooze(1000);
	}
	TRACE("Soft reset complete\n");

	// Phase 5b: Drain post-reset messages
	_DrainInitMessages();

	// Phase 6: Apply essential configuration
	snooze(10000);	// 10ms for device to exit reset
	status = _WriteEssentialConfig();
	if (status != B_OK) {
		ERROR("failed to apply essential config\n");
		// Non-fatal — firmware may have set reasonable defaults
	}

	TRACE("Initialization complete\n");
	return B_OK;
}


