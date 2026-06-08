/*
 * Copyright 2026, Haiku, Inc. All rights reserved.
 * Distributed under the terms of the MIT License.
 */
#ifndef _I2C_ATMEL_MXT_CONFIG_H
#define _I2C_ATMEL_MXT_CONFIG_H


#include <SupportDefs.h>


// Compile-time array size deducer (kernel C++ — no STL)
template <typename T, size_t N>
size_t array_count(T (&)[N]) { return N; }

template <typename T, size_t N>
size_t array_count(const T (&)[N]) { return N; }


// Parsed config entry with inline payload.
// Max payload is 54 bytes (the largest in the raw file); unused bytes are zero.
struct ConfigEntry {
	uint16			objectID;
	uint16			startAddr;
	size_t			payloadSize;
	uint8			payload[54];
};


// Total number of object blocks — computed at compile time from array size
extern const ConfigEntry gMxtConfigEntries[];
extern const size_t		gMxtConfigEntryCount;


#endif	// _I2C_ATMEL_MXT_CONFIG_H
