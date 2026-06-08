/*
 * Copyright 2026, Haiku, Inc. All rights reserved.
 * Distributed under the terms of the MIT License.
 */

//! Object table parsing for Atmel maXTouch controllers.


#include "Driver.h"
#include "ObjectTable.h"

#include <ByteOrder.h>

#include <new>
#include <stdio.h>
#include <string.h>


// Embedded default configuration values for WINKY touchpad
// These are written to T7 (Power Configuration) and other objects during init
static const struct {
	uint32	address;
	uint8	value;
} sDefaultConfig[] = {
	// T7 Power Configuration: Idle timeout, Active scan multiplier
	{ 0x00070000, 100 },	// T7 Idle (offset 0) - default from spec
	{ 0x00070001, 20 },	// T7 Active (offset 1) - default from spec
};


ObjectTable::ObjectTable()
	:	fStatus(B_NO_INIT),
		fObjectCount(0)
{
	memset(fObjects, 0, sizeof(fObjects));
}


ObjectTable::~ObjectTable()
{
}


status_t
ObjectTable::Initialize(uint8* data, size_t length)
{
	CALLED();

	if (data == NULL || length < 6) {
		ERROR("invalid object table data: data=%p, length=%zu\n", data, length);
		return B_BAD_DATA;
	}

	// Parse raw object table entries (6 bytes each)
	fStatus = _ParseEntries(data, length);
	if (fStatus != B_OK) {
		ERROR("failed to parse object table entries\n");
		return fStatus;
	}

	TRACE("Object table initialized: %zu objects\n", fObjectCount);
	return B_OK;
}


status_t
ObjectTable::_ParseEntries(uint8* data, size_t length)
{
	CALLED();

	if (length % 6 != 0) {
		ERROR("object table length %zu is not a multiple of 6\n", length);
		return B_BAD_DATA;
	}

	fObjectCount = length / 6;
	if (fObjectCount > MXT_MAX_OBJECT_TYPES) {
		ERROR("object count %zu exceeds maximum %d\n", fObjectCount, MXT_MAX_OBJECT_TYPES);
		return B_BAD_DATA;
	}

	for (size_t i = 0; i < fObjectCount; i++) {
		uint8* entry = data + (i * 6);

		fObjects[i].type = entry[0];
		// Object table entries are big-endian per spec Section 3.2
		// entry[1] is high byte, entry[2] is low byte — convert to host order
		fObjects[i].startAddress = (entry[1] << 8) | entry[2];
		fObjects[i].size = entry[3] + 1;
		fObjects[i].instances = entry[4] + 1;
		fObjects[i].numReportIDs = entry[5];

		TRACE("Object %zu: type=%u, addr=0x%04x, size=%u, instances=%u, reportIDs=%u\n",
			i, fObjects[i].type, fObjects[i].startAddress,
			fObjects[i].size, fObjects[i].instances, fObjects[i].numReportIDs);
	}

	return B_OK;
}


const mxt_object_entry*
ObjectTable::FindObject(uint8 type) const
{
	for (size_t i = 0; i < fObjectCount; i++) {
		if (fObjects[i].type == type)
			return &fObjects[i];
	}
	return NULL;
}


uint32
ObjectTable::GetStartAddress(uint8 type) const
{
	const mxt_object_entry* obj = FindObject(type);
	if (obj == NULL)
		return 0;
	return obj->startAddress;
}


uint8
ObjectTable::GetSize(uint8 type) const
{
	const mxt_object_entry* obj = FindObject(type);
	if (obj == NULL)
		return 0;
	return obj->size;
}


uint8
ObjectTable::GetInstances(uint8 type) const
{
	const mxt_object_entry* obj = FindObject(type);
	if (obj == NULL)
		return 0;
	return obj->instances;
}


uint8
ObjectTable::GetNumReportIDs(uint8 type) const
{
	const mxt_object_entry* obj = FindObject(type);
	if (obj == NULL)
		return 0;
	return obj->numReportIDs;
}


bool
ObjectTable::HasObject(uint8 type) const
{
	return FindObject(type) != NULL;
}


const mxt_object_entry*
ObjectTable::ObjectAt(size_t index) const
{
	if (index >= fObjectCount)
		return NULL;
	return &fObjects[index];
}


uint32
ObjectTable::CalculateMemorySize() const
{
	uint32 maxEnd = 0;

	for (size_t i = 0; i < fObjectCount; i++) {
		uint32 endAddress = fObjects[i].startAddress +
			(fObjects[i].size * fObjects[i].instances) - 1;
		if (endAddress > maxEnd)
			maxEnd = endAddress;
	}

	return maxEnd + 1;
}


status_t
ObjectTable::VerifyCRC(uint8* checksum, size_t length) const
{
	CALLED();

	if (checksum == NULL || length < 3) {
		ERROR("invalid checksum data\n");
		return B_BAD_DATA;
	}

	uint32 readCRC = checksum[0] | (checksum[1] << 8) | (checksum[2] << 16);

	// Compute CRC over the object table entries
	uint32 computedCRC = mxt_crc24_compute((uint8*)fObjects, fObjectCount * sizeof(mxt_object_entry));

	TRACE("CRC check: read=0x%06x\n", readCRC);
	TRACE("CRC check: computed=0x%06x\n", computedCRC);

	if (readCRC != computedCRC) {
		ERROR("CRC mismatch!\n");
		return B_ERROR;
	}

	TRACE("CRC verified OK\n");
	return B_OK;
}


uint32
ObjectTable::_CRC24(uint8* data, size_t length) const
{
	// CRC-24 with polynomial 0x001B0001 (reflected form of 0x80001B)
	uint32 crc = 0;

	for (size_t i = 0; i < length; i++) {
		crc ^= (uint32)data[i] << 16;
		for (int bit = 0; bit < 8; bit++) {
			if (crc & 0x800000)
				crc = (crc << 1) ^ 0x1B0001;
			else
				crc <<= 1;
		}
	}

	return crc & 0xFFFFFF;
}


// CRC-24 utility function implementations
status_t
mxt_crc24_init(mxt_crc24_context* context)
{
	if (context == NULL)
		return B_BAD_DATA;

	context->crc = 0;
	return B_OK;
}


status_t
mxt_crc24_update(mxt_crc24_context* context, uint8 byte)
{
	if (context == NULL)
		return B_BAD_DATA;

	context->crc ^= (uint32)byte << 16;
	for (int bit = 0; bit < 8; bit++) {
		if (context->crc & 0x800000)
			context->crc = (context->crc << 1) ^ 0x1B0001;
		else
			context->crc <<= 1;
	}

	return B_OK;
}


uint32
mxt_crc24_finish(mxt_crc24_context* context)
{
	if (context == NULL)
		return 0;

	return context->crc & 0xFFFFFF;
}


uint32
mxt_crc24_compute(uint8* data, size_t length)
{
	uint32 crc = 0;

	for (size_t i = 0; i < length; i++) {
		crc ^= (uint32)data[i] << 16;
		for (int bit = 0; bit < 8; bit++) {
			if (crc & 0x800000)
				crc = (crc << 1) ^ 0x1B0001;
			else
				crc <<= 1;
		}
	}

	return crc & 0xFFFFFF;
}
