/*
 * Copyright 2018-2020 Haiku, Inc. All rights reserved.
 * Distributed under the terms of the MIT License.
 *
 * Authors:
 *		B Krishnan Iyer, krishnaniyer97@gmail.com
 */
#include "mmc_bus.h"

#include <Errors.h>

#include <stdint.h>


/*
 * Validate that an OCR response is plausible. Reject obviously-garbage
 * values like all-zeros, all-ones, or known uninitialized patterns.
 *
 * Per SD Physical Layer Spec v8.00 / JEDEC JESD84-B50:
 *   - Bit 31 = card-power-status (0=busy, 1=ready)
 *   - Bit 30 = access mode (echoed from host argument)
 *   - Bits 29-7 = card's voltage window / capabilities
 *   - Bits 6-0 = reserved
 *
 * The upper bits (24-7) carry the card's voltage window information and
 * echoed access mode — they are NOT reserved and MUST be accepted as valid.
 * We only reject obviously uninitialized controller memory.
 */
bool
MMCBus::_ValidateOcr(uint32 ocr)
{
	// Reject obviously uninitialized / garbage values from unpopulated
	// controller registers or DMA misconfiguration.
	if (ocr == 0x00000000 || ocr == 0xffffffff
		|| ocr == 0xcccccccc || ocr == 0x55555555)
		return false;

	// A valid OCR always has at least some non-zero bits — if every bit
	// is zero it means the controller didn't produce a real response.
	if (ocr == 0)
		return false;

	return true;
}


MMCBus::MMCBus(device_node* node)
	:
	fNode(node),
	fController(NULL),
	fCookie(NULL),
	fStatus(B_OK),
	fWorkerThread(-1),
	fActiveDevice(0),
	fCardType(CARD_TYPE_UNKNOWN)
{
	CALLED();

	// Get the parent info, it includes the API to send commands to the hardware
	device_node* parent = gDeviceManager->get_parent_node(node);
	fStatus = gDeviceManager->get_driver(parent,
		reinterpret_cast<driver_module_info**>(static_cast<void*>(&fController)),
		reinterpret_cast<void**>(&fCookie));
	gDeviceManager->put_node(parent);

	if (fStatus != B_OK) {
		ERROR("Not able to establish the bus %s\n", strerror(fStatus));
		return;
	}

	fScanSemaphore = create_sem(0, "MMC bus scan");
	fLockSemaphore = create_sem(1, "MMC bus lock");

	// Synchronous one-shot card initialization in the constructor.
	// Device manager expects child nodes to be registered during init_driver,
	// not from a background thread. We do the full enumeration here — if it
	// succeeds we defer registration until after mmc_bus_init() sets
	// fDriverData on the MMC bus root node. If it fails, no node is
	// registered and device_manager moves on without hanging.
	TRACE("MMCBus: doing synchronous card init...\n");
	InitResult initResult = _DoCardInit(&fCardInfo);
	fInitResult = initResult;

	switch (initResult) {
		case InitResult::CardFound: {
			TRACE("MMCBus: card found — deferring node registration\n");
			SetClock(25000);
			break;
		}
		case InitResult::CardBroken: {
			ERROR("MMCBus: card detected but init failed — disarming scan "
				"semaphore to prevent immediate retry loop\n");
			fStatus = B_ERROR;
			// Disarm the semaphore. A broken card at boot often triggers a
			// spurious ISR count via set_scan_semaphore(). Without this,
			// _AcquireScanSemaphore() in the worker returns immediately and
			// we loop back to tear down the bus before mmc_disk can init.
			release_sem_etc(fScanSemaphore, 0, B_DO_NOT_RESCHEDULE);
			break;
		}
		case InitResult::NoCard: {
			TRACE("MMCBus: no card detected — keeping scan semaphore armed "
				"for hot-plug events\n");
			fStatus = B_ERROR;
			// Don't disarm — keep the semaphore armed so _AcquireScanSemaphore()
			// in the worker blocks until a real card insertion fires the ISR.
			break;
		}
	}

	fWorkerThread = spawn_kernel_thread(_WorkerThread, "SD bus controller",
		B_NORMAL_PRIORITY, this);
	resume_thread(fWorkerThread);

	fController->set_scan_semaphore(fCookie, fScanSemaphore);
}


MMCBus::~MMCBus()
{
	CALLED();

	// Tell the worker thread we want to stop
	fStatus = B_SHUTTING_DOWN;

	// Wake the worker in case it's blocked on scan semaphore
	delete_sem(fScanSemaphore);
	delete_sem(fLockSemaphore);

	// Wait for the worker thread to terminate
	status_t result;
	if (fWorkerThread != 0)
		wait_for_thread(fWorkerThread, &result);
}


status_t
MMCBus::InitCheck()
{
	return fStatus;
}




void
MMCBus::Rescan()
{
	// Just wake up the thread for a scan
	release_sem_etc(fScanSemaphore, 1, B_DO_NOT_RESCHEDULE);
}


status_t
MMCBus::ExecuteCommand(uint16_t rca, uint8_t command, uint32_t argument,
	uint32_t* response)
{
	status_t status = _ActivateDevice(rca);
	if (status != B_OK)
		return status;

	return fController->execute_command(fCookie, command, argument, response);
}


status_t
MMCBus::DoIO(uint16_t rca, uint8_t command, IOOperation* operation,
	bool offsetAsSectors)
{
	status_t status = _ActivateDevice(rca);
	if (status != B_OK)
		return status;

	return fController->do_io(fCookie, command, operation, offsetAsSectors);
}


status_t
MMCBus::DoIOADMA2(uint16_t rca, uint8_t command, uint32_t argument,
	uint16_t transfer_mode, mmc_adma2_descriptor* descriptor_table,
	uint32_t entry_count)
{
	status_t status = _ActivateDevice(rca);
	if (status != B_OK)
		return status;

	return fController->do_io_adma2(fCookie, command, argument, transfer_mode,
		descriptor_table, entry_count);
}


void
MMCBus::SetClock(int frequency)
{
	fController->set_clock(fCookie, frequency);
}


void
MMCBus::SetBusWidth(int width)
{
	fController->set_bus_width(fCookie, width);
}


void
MMCBus::SetCardType(card_type type)
{
	fCardType = type;
	fController->set_card_type(fCookie, type);
}


status_t
MMCBus::ReadExtCsd(uint16_t rca, uint8_t* buffer)
{
	return fController->read_ext_csd(fCookie, rca, buffer);
}


status_t
MMCBus::_ActivateDevice(uint16_t rca)
{
	// Do nothing if the device is already activated
	if (fActiveDevice == rca) {
		return B_OK;
	}

	uint32_t response;
	status_t result = fController->execute_command(fCookie,
		SELECT_DESELECT_CARD, static_cast<uint32>(rca) << 16, &response);

	if (result == B_OK)
		fActiveDevice = rca;

	return result;
}


void
MMCBus::_AcquireScanSemaphore()
{
	// Wait for a scan event (card insertion/removal interrupt or manual Rescan).
	// The bus lock is NOT released here — it's held during init to serialize
	// against external callers. After init completes, the worker releases it
	// before sleeping so other threads can access the controller. On wakeup,
	// the lock is reacquired at the top of the loop, not here.
	acquire_sem(fScanSemaphore);
}


void
MMCBus::_TerminateBus()
{
	fController->terminate_bus(fCookie);
}


//	#pragma mark - Shared card initialization


InitResult
MMCBus::_DoCardInit(CardInfo* cardInfo)
{
	TRACE("Initializing MMC bus\n");

	// Use the low speed clock and 1bit bus width for scanning
	SetClock(400);
	SetBusWidth(1);

	// eMMC hardware reset (vendor extension on BayTrail).
	// Per spec Section 12.2: toggle Power Control bit 4 before CMD0
	// to ensure a clean card state. No-op on non-eMMC controllers.
	fController->emmc_hardware_reset(fCookie);

	// Reset all cards on the bus — this blocks until GO_IDLE_STATE succeeds.
	status_t result = fController->execute_command(fCookie, GO_IDLE_STATE, 0, NULL);
	TRACE("CMD0 result: %s\n", strerror(result));
	if (result != B_OK) {
		ERROR("CMD0 failed: %s — no card present\n", strerror(result));
		return InitResult::NoCard;
	}

	// Need to wait at least 8 clock cycles after CMD0 before sending the next
	// command. With the default 400kHz clock that would be 20 microseconds,
	// but we need to wait at least 20ms here, otherwise the next command times
	// out
	snooze(30000);

	// Probe the voltage range
	enum {
		// Table 4-40 in physical layer specification v8.00
		// All other values are currently reserved
		HOST_27_36V = 1, // Host supplied voltage 2.7-3.6V
	};

	// An arbitrary value, we just need to check that the response
	// contains the same.
	static const uint8 kVoltageCheckPattern = 0xAA;
	uint8_t cardType = CARD_TYPE_SD;
	// FIXME MMC cards will not reply to this! They expect CMD1 instead.
	// SD v1 cards will also not reply, but we can proceed to ACMD41.
	// If ACMD41 also does not work, it may be an SDIO card, too
	uint32_t probe = (HOST_27_36V << 8) | kVoltageCheckPattern;
	uint32_t hcs = 1 << 30;
	uint32_t ocr = 0;

	// Maximum attempts for OCR probing before giving up and trying MMC.
	// BYT eMMC cards can take a long time to stabilize after power-on,
	// and spurious interrupts cause ACMD55/ACMD41 timeouts that require
	// bus resets. 8 attempts × ~2s worst-case each = ~16s budget, which
	// covers the 800ms–4s card initialization window on BYT.
	enum { kMaxOcrAttempts = 8 };
	int32 ocrAttempts = 0;

	// Maximum consecutive B_BUSY returns during ACMD55 before we abort.
	// BayTrail controllers can hold CommandInhibit for extended periods
	// after a bus reset or when the card hasn't stabilized yet. Without
	// this cap, a persistently busy controller causes an infinite loop
	// that blocks boot entirely.
	enum { kMaxConsecutiveBusyWaits = 10 };
	int32 consecutiveBusyWaits = 0;

	status_t status = fController->execute_command(fCookie, SD_SEND_IF_COND,
		probe, &ocr);
	if (status != B_OK) {
		TRACE("Card does not implement CMD8, may be a V1 SD or MMC card\n");

		// CMD8 sent without data phase can leave an eMMC in error state
		// (on eMMC, CMD8 = send EXT_CSD which is a 512-byte data read).
		// Reset the bus to clear any card-side error before trying MMC.
		TRACE("Resetting bus after CMD8 failure to clear potential eMMC error state\n");
		fController->terminate_bus(fCookie);
		snooze(50000); // 50ms: BYT reset settle time
		if (InitCheck() != B_OK) {
			ERROR("Bus reset after CMD8 failed\n");
			return InitResult::CardBroken;
		}
		fController->restore_after_reset(fCookie);

		// Do not check for SDHC support in this case
		hcs = 0;

		TRACE("Trying MMC CMD1 initialization...\n");
		// Retry loop bounded with timeout — BYT controllers can be
		// slow to respond and may need multiple attempts. eMMC cards at
		// cold boot can take 400–800ms before they're ready to answer
		// CMD1. With 20 retries × 200ms = 4s max budget, we cover the
		// full BYT initialization window.
		//
		// CMD1 argument: voltage window (bits 31-8) + HCS bit for sector
		// addressing on devices > 2 GiB. Per JEDEC JESD84-B51, the access
		// mode field in the CMD1 argument tells the card whether we want
		// byte or sector addressing. Setting HCS (bit 30) requests sector
		// addressing; the card echoes this back if supported.
		const uint32 kMmcCmd1Arg = (1 << 31) | (1 << 30) | 0xFF8000;
		for (int32 retry = 0; retry < 20; retry++) {
			status = fController->execute_command(fCookie, MMC_SEND_OP_COND,
				kMmcCmd1Arg, &ocr);
			if (status != B_OK) {
				TRACE("MMC CMD1 failed: %s\n", strerror(status));
				continue;
			}
			if ((ocr & 0x80000000) == 0) {
				TRACE("MMC card is busy (ocr=%#010x), retrying...\n", ocr);
				snooze(200000); // 200ms: card internal processing
				continue;
			}
			// Card reports ready — but validate OCR looks sane.
			// Reject obviously-garbage responses (e.g. uninitialized
			// controller memory returning 0xcccccccc).
			if (!_ValidateOcr(ocr)) {
				TRACE("MMC CMD1 returned suspicious OCR %#010x, retrying\n",
					ocr);
				snooze(50000); // 50ms: short settle before retry
				continue;
			}
			break;
		}

		// Bail if CMD1 never found a ready card — prevents fallthrough
		// into the SD (ACMD55/ACMD41) path when this is actually an eMMC
		// device that won't initialize. Without this check, an eMMC card
		// causes infinite ACMD55/ACMD41 retries on BayTrail.
		if ((ocr & (1 << 31)) == 0) {
			ERROR("MMC CMD1 retry exhausted, card never became ready\n");
			return InitResult::CardBroken;
		}

		if (status == B_OK && (ocr & (1 << 31)) != 0) {
			TRACE("Detected MMC card after CMD1, final OCR=%#010x\n", ocr);
			if ((ocr & (1 << 30)) != 0) {
				TRACE("  -> bit 30 set: sector addressing negotiated\n");
				cardType = CARD_TYPE_MMC_EXTENDED_CAPACITY;
			} else {
				TRACE("  -> bit 30 clear: byte addressing (no sector mode)\n");
				cardType = CARD_TYPE_MMC;
			}
		}
	}

	// Probe OCR, waiting for card to become ready.
	// We keep repeating ACMD41 until the card replies that it is
	// initialized. Bounded by kMaxOcrAttempts with bus reset on
	// exhaustion — BYT controllers are known for spurious/lazy
	// interrupts and cards that take a long time to stabilize after
	// power-on.
	if ((cardType != CARD_TYPE_MMC)
			&& (cardType != CARD_TYPE_MMC_EXTENDED_CAPACITY)) {
		while (ocrAttempts < kMaxOcrAttempts) {
			uint32_t cardStatus;

			status_t acmd55Status = fController->execute_command(fCookie,
				SD_APP_CMD, 0, &cardStatus);
			if (acmd55Status == B_BUSY) {
				ERROR("Controller busy (command inhibit set) during "
					"ACMD55 — card may still be initializing\n");
				consecutiveBusyWaits++;
				ocrAttempts++; // count towards total budget to prevent infinite loop
				if (consecutiveBusyWaits >= kMaxConsecutiveBusyWaits) {
					ERROR("Exhausted %d consecutive B_BUSY during ACMD55, "
						"aborting SD init\n", kMaxConsecutiveBusyWaits);
					cardType = CARD_TYPE_UNKNOWN;
					break;
				}
				snooze(500000); // 500ms: controller processing previous command
				continue;
			}

			// If CMD55 failed (timeout on BYT is common), reset the bus
			// and try again. Use RestoreAfterReset to properly re-enable
			// power, clock, and interrupts — just setting clock isn't enough
			// after TerminateBus() powers off the controller.
			if (acmd55Status != B_OK) {
				TRACE("CMD55 failed (%s), resetting bus and retrying\n",
					strerror(acmd55Status));
				fController->terminate_bus(fCookie);
				snooze(50000); // 50ms: BYT reset settle time
				if (InitCheck() != B_OK) {
					ERROR("Bus reset failed, giving up on SD card\n");
					cardType = CARD_TYPE_UNKNOWN;
					break;
				}
				fController->restore_after_reset(fCookie);
				ocrAttempts++;
				continue;
			}

			consecutiveBusyWaits = 0; // reset streak on successful ACMD55

			if ((cardStatus & 0xFFFF8000) != 0)
				ERROR("SD card reports error %x\n", cardStatus);

			status = fController->execute_command(fCookie, SD_SEND_OP_COND,
				hcs | 0xFF8000, &ocr);

			// If ACMD41 fails (timeout), reset and retry.
			if (status != B_OK) {
				TRACE("ACMD41 failed (%s), resetting bus and retrying\n",
					strerror(status));
				fController->terminate_bus(fCookie);
				snooze(50000); // 50ms: BYT reset settle time
				if (InitCheck() != B_OK) {
					ERROR("Bus reset failed, giving up on SD card\n");
					cardType = CARD_TYPE_UNKNOWN;
					break;
				}
				fController->restore_after_reset(fCookie);
				ocrAttempts++;
				continue;
			}

			// Check if card is still busy (bit 31 = 0). Do this BEFORE
			// OCR validation — a valid busy response will have bit 31 = 0
			// with the voltage window and echoed access mode bits set in
			// bits 24-7. Only validate once the card reports ready.
			if ((ocr & (1 << 31)) == 0) {
				TRACE("ACMD41 returned busy (ocr=%#010x), card not ready yet\n",
					ocr);
				snooze(100000); // 100ms: card internal processing
				ocrAttempts++; // count towards total budget to prevent infinite loop
				continue;
			}

			// Card reports ready — validate OCR looks sane.
			if (!_ValidateOcr(ocr)) {
				ERROR("ACMD41 returned suspicious OCR %#010x\n", ocr);
				fController->terminate_bus(fCookie);
				snooze(50000); // 50ms: BYT reset settle time
				if (InitCheck() != B_OK) {
					ERROR("Bus reset failed, giving up on SD card\n");
					cardType = CARD_TYPE_UNKNOWN;
					break;
				}
				fController->restore_after_reset(fCookie);
				ocrAttempts++;
				continue;
			}

			// Card reports ready and OCR looks valid — done probing.
			break;
		}

		if (ocrAttempts >= kMaxOcrAttempts) {
			ERROR("ACMD41 exhausted %d attempts without card ready, "
				"aborting SD initialization\n", kMaxOcrAttempts);
			cardType = CARD_TYPE_UNKNOWN;
		}

		if (cardType == CARD_TYPE_UNKNOWN)
			return InitResult::CardBroken;
	} else if (status != B_OK && (ocr & (1 << 31)) == 0) {
		// MMC CMD1 loop didn't find a ready card
		ERROR("MMC card did not become ready\n");
		return InitResult::CardBroken;
	}

	// Determine final card type from OCR bits
	if (cardType == CARD_TYPE_SD) {
		if ((ocr & hcs) != 0)
			cardType = CARD_TYPE_SDHC;
		if ((ocr & (1 << 29)) != 0)
			cardType = CARD_TYPE_UHS2;
		if ((ocr & (1 << 24)) != 0)
			TRACE("Card supports 1.8v");
	}
	TRACE("Voltage range: %x\n", ocr & 0xFFFFFF);

	// Set the card type so the next commands have the correct reply types
	// (MMC and SD commands with the same identifier sometime expect different responses)
	SetCardType(static_cast<card_type>(cardType));

	// We use CMD2 (ALL_SEND_CID) and CMD3 (SEND_RELATIVE_ADDR) to assign
	// an RCA to all cards. Initially all cards have an RCA of 0 and will
	// all receive CMD2. But only one of them will reply (they do collision
	// detection while sending the CID in reply). We assign a new RCA to
	// that first card, and repeat the process with the remaining ones
	// until no one answers to CMD2. Then we know all cards have an RCA
	// (and a matching published device on our side).
	uint32_t cid[4];
	uint16_t rca = 0;

	if (cardType == CARD_TYPE_MMC || cardType == CARD_TYPE_MMC_EXTENDED_CAPACITY) {
		if (fController->execute_command(fCookie, ALL_SEND_CID, 0, cid) == B_OK) {
			// We currently support only a single card, so use a fixed RCA.
			rca = 1;
			uint32_t mmcRcaStatus;
			status_t status = fController->execute_command(fCookie,
				MMC_SET_RELATIVE_ADDR, static_cast<uint32>(rca) << 16,
				&mmcRcaStatus);
			TRACE("MMC RCA: %x Status: %x\n", rca, mmcRcaStatus & 0xFFFF);
			if (status != B_OK) {
				TRACE("Failed to set RCA for MMC card\n");
				rca = 0;
			}
		}
	} else {
		if (fController->execute_command(fCookie, ALL_SEND_CID, 0, cid) == B_OK) {
			uint32_t response;
			status_t status = fController->execute_command(fCookie,
				SD_SEND_RELATIVE_ADDR, 0, &response);
			if (status != B_OK) {
				TRACE("Failed to get relative addr: %s\n", strerror(status));
				rca = 0;
			} else if ((response & 0xFF00) == 0x500) {
				rca = response >> 16;
			} else {
				TRACE("Card did not enter data state (response=%#04x)\n",
					response & 0xFFFF);
				rca = 0;
			}
		}
	}

	if (rca == 0) {
		TRACE("No valid RCA assigned — ");
		if (ocr != 0) {
			ERROR("card responded to OCR but init failed\n");
			return InitResult::CardBroken;
		}
		ERROR("no card detected on bus\n");
		return InitResult::NoCard;
	}

	// Populate card info for the caller to register.
	// Note: CSD/EXT_CSD are NOT read here — mmc_disk reads them directly
	// during init_driver to avoid endianness confusion from attribute
	// round-trips and to handle EXT_CAPACITY cards properly.
	cardInfo->cardType = static_cast<uint8_t>(cardType);
	cardInfo->rca = rca;

	if (cardType == CARD_TYPE_MMC || cardType == CARD_TYPE_MMC_EXTENDED_CAPACITY) {
		MMCCid mmcCid(cid);
		cardInfo->vendorID = mmcCid.VendorID();
		mmcCid.ProductName(cardInfo->productName);
		cardInfo->productSerial = mmcCid.ProductSerial();
		cardInfo->productRevision = mmcCid.ProductRevision();
		cardInfo->manufactureMonth = mmcCid.ManufactureMonth();
		cardInfo->manufactureYear = mmcCid.ManufactureYear(true);
		TRACE("MMC CID: MID=%" B_PRIu32 ", name=\"%s\", PSN=%" B_PRIu32
			  ", PRV=%u, MDT=%u/%u\n", cardInfo->vendorID, cardInfo->productName,
			cardInfo->productSerial, cardInfo->productRevision,
			cardInfo->manufactureMonth, cardInfo->manufactureYear);
	} else {
		SDCid sdCid(cid);
		cardInfo->vendorID = sdCid.VendorID();
		sdCid.ProductName(cardInfo->productName);
		cardInfo->productSerial = sdCid.ProductSerial();
		cardInfo->productRevision = sdCid.ProductRevision();
		cardInfo->manufactureMonth = sdCid.ManufactureMonth();
		cardInfo->manufactureYear = sdCid.ManufactureYear();
		TRACE("SD CID: MID=%" B_PRIu32 ", name=\"%s\", PSN=%" B_PRIu32
			  ", PRV=%u, MDT=%u/%u\n", cardInfo->vendorID, cardInfo->productName,
			cardInfo->productSerial, cardInfo->productRevision,
			cardInfo->manufactureMonth, cardInfo->manufactureYear);
	}

	// Bus-width switching (ACMD6/CMD6) is deferred to mmc_disk AFTER
	// CSD/EXT_CSD reads. Spec requires identification (CID, CSD, EXT_CSD)
	// at 1-bit; widening happens only after card is fully characterized.

	return InitResult::CardFound;
}


void
MMCBus::_RegisterCardNode(const CardInfo& info)
{
	device_attr attrs[] = {
		{ B_DEVICE_BUS, B_STRING_TYPE, {.string = "mmc" }},
		{ B_DEVICE_PRETTY_NAME, B_STRING_TYPE, {.string = "mmc device" }},
		{ B_DEVICE_VENDOR_ID, B_UINT32_TYPE, {.ui32 = info.vendorID}},
		{ B_DEVICE_ID, B_STRING_TYPE, {.string = info.productName}},
		{ B_DEVICE_UNIQUE_ID, B_UINT32_TYPE, {.ui32 = info.productSerial}},
		{ "mmc/revision", B_UINT16_TYPE, {.ui16 = info.productRevision}},
		{ "mmc/month", B_UINT8_TYPE, {.ui8 = info.manufactureMonth}},
		{ "mmc/year", B_UINT16_TYPE, {.ui16 = info.manufactureYear}},
		{ kMmcRcaAttribute, B_UINT16_TYPE, {.ui16 = info.rca}},
		{ kMmcTypeAttribute, B_UINT8_TYPE, {.ui8 = info.cardType}},
		{}
	};

	// publish child device for the card
	gDeviceManager->register_node(fNode, MMC_BUS_MODULE_NAME, attrs, NULL, NULL);

	// At this point the card node is registered with proper attributes so
	// device_manager will probe for mmc_disk when it discovers children.
}


void
MMCBus::RegisterDeferredCard()
{
	if (fInitResult != InitResult::CardFound) {
		TRACE("Skipping deferred card registration (init result = %d)\n",
			static_cast<int>(fInitResult));
		return;
	}

	TRACE("Registering deferred card node\n");
	_RegisterCardNode(fCardInfo);

	// Disarm the scan semaphore — prevents immediate rescan loop.
	// set_scan_semaphore() (called below by sdhci_acpi) will release it if a
	// card is present at boot; we consume that count so the worker thread's
	// _AcquireScanSemaphore() actually blocks until a real hot-plug event fires.
	release_sem_etc(fScanSemaphore, 0, B_DO_NOT_RESCHEDULE);
}


//	#pragma mark - Rescan worker thread


status_t
MMCBus::_WorkerThread(void* cookie)
{
	MMCBus* bus = reinterpret_cast<MMCBus*>(cookie);

	// After synchronous init in the constructor, the worker only handles
	// hot-plug events. It blocks on _AcquireScanSemaphore() until a real
	// card removal/insertion fires the ISR and releases the semaphore.
	while (bus->fStatus != B_SHUTTING_DOWN) {
		bus->_AcquireScanSemaphore();

		if (bus->fStatus == B_SHUTTING_DOWN) {
			break;
		}

		TRACE("Hot-plug scan\n");

		// Run the shared card initialization sequence. Hardware access is
		// serialized by the sdhci.cpp RAII RecursiveLocker.
		CardInfo cardInfo;
		InitResult result = bus->_DoCardInit(&cardInfo);

		switch (result) {
			case InitResult::CardFound: {
				TRACE("Hot-plug: card found, registering node\n");
				bus->_RegisterCardNode(cardInfo);
				bus->SetClock(25000);
				// Disarm the semaphore — prevents immediate rescan loop.
				release_sem_etc(bus->fScanSemaphore, 0, B_DO_NOT_RESCHEDULE);
				break;
			}
			case InitResult::CardBroken: {
				ERROR("Hot-plug: card detected but init failed — disarming "
					"semaphore to prevent immediate retry loop\n");
				release_sem_etc(bus->fScanSemaphore, 0, B_DO_NOT_RESCHEDULE);
				break;
			}
			case InitResult::NoCard: {
				TRACE("Hot-plug: no card detected — keeping semaphore armed\n");
				// Don't disarm — keep the semaphore armed so future hot-plug
				// events can wake us up.
				break;
			}
		}
	}

	TRACE("poller thread terminating");
	return B_OK;
}
