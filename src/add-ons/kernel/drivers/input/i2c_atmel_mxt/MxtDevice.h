/*
 * Copyright 2026, Haiku, Inc. All rights reserved.
 * Distributed under the terms of the MIT License.
 */
#ifndef _I2C_ATMEL_MXT_DEVICE_H
#define _I2C_ATMEL_MXT_DEVICE_H


#include <condition_variable.h>

#include <i2c.h>
#include <keyboard_mouse_driver.h>

#include "HIDReport.h"
#include "I2CHIDProtocol.h"
#include "ObjectTable.h"


#define TRANSFER_BUFFER_SIZE 128
#define MXT_MSG_SIZE 64


// OBP register addresses
#define MXT_INFO_BLOCK_ADDR		0x0000
#define MXT_OBJECT_TABLE_ADDR	0x0007

// Object types
#define MXT_OBJECT_TYPE_T5		5	// Message Processor
#define MXT_OBJECT_TYPE_T6		6	// Command Processor
#define MXT_OBJECT_TYPE_T7		7	// Power Configuration
#define MXT_OBJECT_TYPE_T9		9	// Multi-Touch Touchscreen (legacy)
#define MXT_OBJECT_TYPE_T18		18	// Communications Config
#define MXT_OBJECT_TYPE_T19		19	// GPIO/PWM Support
#define MXT_OBJECT_TYPE_T44		44	// Message Count
#define MXT_OBJECT_TYPE_T100	100	// Multi-Touch Touchscreen (modern)

// T6 commands
#define MXT_T6_CMD_RESET		0xA5
#define MXT_T6_CMD_SOFT_RESET	0x01

// Bootloader unlock sequence
#define MXT_BOOTLOADER_UNLOCK_1	0xAA
#define MXT_BOOTLOADER_UNLOCK_2	0xDC
#define MXT_BOOTLOADER_RESET	0x01

// Report ID terminator
#define MXT_REPORT_ID_INVALID	0xFF

// Default power config values (applied when T7 reads as zero)
#define MXT_DEFAULT_T7_ACTIVE	20
#define MXT_DEFAULT_T7_IDLE		100

// T9 (Multi-Touch) status flags — per atmel_mxt.h
#define MXT_T9_UNGRIP		(1 << 0)
#define MXT_T9_SUPPRESS		(1 << 1)
#define MXT_T9_AMP		(1 << 2)
#define MXT_T9_VECTOR		(1 << 3)
#define MXT_T9_MOVE		(1 << 4)
#define MXT_T9_RELEASE		(1 << 5)
#define MXT_T9_PRESS		(1 << 6)
#define MXT_T9_DETECT		(1 << 7)

// T100 (Multi-Touch Screen) flags — per atmel_mxt.h
#define MXT_T100_DETECT		BIT(7)
#define MXT_T100_TYPE_MASK	0x70
#define MXT_T100_TYPE_FINGER	1


class MxtDevice {
public:
								MxtDevice(device_node* parent,
									i2c_device_interface* i2c,
									i2c_device i2cCookie);
								~MxtDevice();

			status_t			InitCheck() const { return fStatus; }

			bool				IsOpen() const { return fOpenCount > 0; }
			status_t			Open(uint32 flags);
			status_t			Close();
			int32				OpenCount() const { return fOpenCount; }

			void				Removed();
			bool				IsRemoved() const { return fRemoved; }

			void				SetPublishPath(char *publishPath);
			const char *			PublishPath() { return fPublishPath; }
			status_t			Control(uint32 op, void *buffer, size_t length);
			device_node*			Parent() { return fParent; }

			// Full initialization sequence (called from Driver.cpp)
			status_t				Initialize();

private:
			status_t			_Reset();
			status_t			_SetPower(uint8 power);
			status_t			_FetchBuffer(uint8* cmd, size_t cmdLength,
									void* buffer, size_t bufferLength);
			status_t			_ExecCommand(i2c_op op, uint8* cmd,
									size_t cmdLength, void* buffer,
									size_t bufferLength);
			void				_SetReport(status_t status, uint8 *report,
									size_t length);
			status_t			_ReadAndParseReport(touchpad_movement *buffer,
									bigtime_t timeout, int& zero_report_count);
			status_t			_WaitForReport(bigtime_t timeout);

			// OBP-specific operations
			status_t				_DrainMessages();
			status_t				_ReadInfoBlock();
			status_t				_ParseObjectTable();
			status_t				_InitializePowerConfig();
			status_t				_ReadTouchResolution();
			status_t				_ReadMessage(uint8* buffer, size_t length);
			status_t				_ApplyDefaultConfig();
			status_t				_WriteEssentialConfig();

			// I2C wire helpers — all multi-byte addresses are big-endian on the
			// wire (spec Section 4.1). These keep every callsite clean and audit-
			// able; no manual byte-shuffling should appear elsewhere.
			void					_EncodeAddr(uint16 addr, uint8* out);

			// OBP helpers — compute report ID range for an object at a given
			// index in the object table (spec Section 8.2).
			uint8					_ReportIDMinAt(size_t index) const;
			uint8					_ReportIDMaxAt(size_t index) const;

			// Worker thread — reads T5 in a loop, signals caller via report semaphore
			static int32			_WorkerThread(void* cookie);
			void				_StartWorker();
			void				_StopWorker();

private:
			status_t			fStatus;

			int32				fOpenCount;
			bool				fRemoved;

			char *				fPublishPath;

			device_node*			fParent;

			i2c_device_interface*	fI2C;
			i2c_device			fI2CCookie;

			status_t			fReportStatus;
			volatile uint8		fCurrentReport[MXT_MSG_SIZE]; // shared outbox — only visible while caller holds semaphore
			int					fCurrentReportLength;

			// Worker's internal buffer — always written. Swapped to outbox
			// when caller signals ready via fReadySem.
			volatile uint8		fWorkerBuffer[MXT_MSG_SIZE];

			touchpad_specs			fHardwareSpecs;

			// OBP state
			ObjectTable			fObjectTable;
			uint8				fReportID;
			bool				fHighPrecision;
			bool				fHasT9;
			bool				fHasT100;
			sem_id				fReadySem;	// owned by caller: release = "I want data"
			sem_id				fDataSem;	// owned by worker: release = "data in outbox"
			uint8				fLastReportBytes[5]; // track changes for tracing
			uint16				fT9Address;
			uint8				fT9ReportIDMin;
			uint8				fT9ReportIDMax;
			uint16				fT100Address;
			uint8				fT100ReportIDMin;
			uint8				fT100ReportIDMax;
			uint32				fT5Address;
			uint8				fT5MsgSize;
			uint32				fT6Address;
			uint8				fT6ReportID;
			uint8				fT18ReportID;
			uint8				fT19ReportID;
			uint32				fT7Address;
			uint8				fT7Idle;
			uint8				fT7Active;
			uint32				fT18Address;
			uint32				fT44Address;
			uint16				fTouchXRange;
			uint16				fTouchYRange;
			uint16				fTouchXSize;
			uint16				fTouchYSize;
			uint8				fTouchOrientation;
			int32				fTouchSlots;

			thread_id				fWorkerThread;
			thread_id				fPanicTimerThread;

			// KDL timebomb — wakes 120 seconds after init, drops into KDL
			static int32			_PanicTimerThread(void* cookie);
			void				_StartPanicTimer();
			void				_StopPanicTimer();

	};


#endif	// _I2C_ATMEL_MXT_DEVICE_H
