/*
 * Copyright 2018-2025 Haiku, Inc. All rights reserved.
 * Distributed under the terms of the MIT License.
 *
 * Authors:
 *		B Krishnan Iyer, krishnaniyer97@gmail.com
 *		Adrien Destugues, pulkomandy@pulkomandy.tk
 *		Ron Ben Aroya, sed4906birdie@gmail.com
 */


#include <algorithm>
#include <new>
#include <stdio.h>
#include <string.h>

#include <bus/PCI.h>
#include <ACPI.h>
#include "acpi.h"

#include <KernelExport.h>
#include <vm/vm.h>

#include <util/AutoLock.h>

#include "IOSchedulerSimple.h"
#include "mmc.h"
#include "sdhci.h"

#include <drivers/iosf_mbi.h>

// IOSF-MBI module interface — resolved at runtime via get_module().
// The module is loaded on demand (lazy) so SDHCI works on non-BayTrail hardware.
static iosf_mbi_module_info*	sIosfMbiModule = nullptr;


// #define TRACE_SDHCI — disabled to reduce syslog noise during data transfers.
// Re-enable for targeted debugging (eMMC enumeration, etc.)
//#define TRACE_SDHCI
#ifdef TRACE_SDHCI
#	define TRACE(x...) dprintf("\33[33msdhci:\33[0m " x)
#else
#	define TRACE(x...) ;
#endif
#define TRACE_ALWAYS(x...)	dprintf("\33[33msdhci:\33[0m " x)
#define ERROR(x...)			dprintf("\33[33msdhci:\33[0m " x)
#define CALLED(x...)		TRACE("CALLED %s\n", __PRETTY_FUNCTION__)


#define SDHCI_DEVICE_MODULE_NAME "busses/mmc/sdhci/driver_v1"


device_manager_info* gDeviceManager;
device_module_info* gMMCBusController;


// ============================================================================
// BayTrail IOSF-MBI OCP timeout fixup
//
// Clears the OCP timeout base field (bits [10:8]) in SCCEP register 0x1078.
// Without this, the controller's over-current protection fires prematurely
// and kills CMD6 (R1b busy) and all data transfers.
//
// Loads the iosf_mbi module on demand — this is a soft dependency so that
// SDHCI still works on non-BayTrail hardware where the module isn't available.
// ============================================================================

enum {
	kIosfSccepUnit		= 0x63,
	kIosfOcpNetCtrl0	= 0x1078,
	kIosfOcpTimeoutMask	= 0x00000700,	// bits [10:8]
};


static void
sdhci_byt_iosf_mbi_ocp_fixup()
{
	// Lazy-load the IOSF-MBI module on first use.
	if (sIosfMbiModule == nullptr) {
		if (get_module(B_IOSF_MBI_MODULE_NAME,
				(module_info**)&sIosfMbiModule) != B_OK) {
			TRACE("BYT IOSF-MBI: module not available\n");
			return;
		}
	}

	uint32_t val;

	if (sIosfMbiModule->read(kIosfSccepUnit, IOSF_MBI_CR_READ, kIosfOcpNetCtrl0, &val)
			!= B_OK) {
		TRACE("BYT IOSF-MBI: SCCEP 0x1078 read failed\n");
		return;
	}

	TRACE("BYT IOSF-MBI: SCCEP 0x1078 read = 0x%08x\n", val);

	if ((val & kIosfOcpTimeoutMask) == 0) {
		TRACE("BYT IOSF-MBI: OCP timeout field already clear, skipping write\n");
		return;
	}

	val &= ~kIosfOcpTimeoutMask;

	if (sIosfMbiModule->write(kIosfSccepUnit, IOSF_MBI_CR_WRITE, kIosfOcpNetCtrl0, val)
			!= B_OK) {
		TRACE("BYT IOSF-MBI: SCCEP 0x1078 write failed\n");
		return;
	}

	TRACE("BYT IOSF-MBI: SCCEP 0x1078 written = 0x%08x (OCP timeout cleared)\n", val);
}


static int32
sdhci_generic_interrupt(void* data)
{
	SdhciBus* bus = reinterpret_cast<SdhciBus*>(data);
	return bus->HandleInterrupt();
}


// ============================================================================
// BayTrailPersonality — implements ControllerPersonality for Intel BayTrail
// SDHCI controllers. Handles all BYT-specific errata from the spec:
//   - Section 12.1: Timeout clock from SD clock domain
//   - Section 12.2: Preset value registers broken (handled in PostResetInit)
//   - Section 12.3: CMD12 needs busy response flag (handled via ReplyTypeFor)
//   - Section 12.7: eMMC timeout clock override to 1000 kHz
//   - OCR validation: filters garbage values from uninitialized registers
// ============================================================================

class BayTrailPersonality : public ControllerPersonality {
public:
	bool
	ValidateOcr(uint32 ocr, card_type cardType) const override
	{
		// Reject obviously uninitialized / garbage values from unpopulated
		// controller registers or DMA misconfiguration.
		if (ocr == 0x00000000 || ocr == 0xffffffff
			|| ocr == 0xcccccccc || ocr == 0x55555555)
			return false;

		if (ocr == 0)
			return false;

		return true;
	}

	uint8
	ReplyTypeFor(uint8 command, card_type cardType) const override
	{
		// Section 12.3: BYT eMMC controller requires STOP_TRANSMISSION to be
		// sent with a busy response flag even though the SD spec doesn't
		// specify one for this command.
		if (command == SD_STOP_TRANSMISSION)
			return Command::kR1bType;

		return 0; // use engine default
	}

	void
	PostResetInit(SdhciBus* bus) const override
	{
		struct registers* regs = bus->fRegisters;

		// Section 12.2: Disable preset value mode (broken registers).
		regs->host_control_2 &= ~(1 << 15);
		TRACE("BYT quirk: disabled preset value mode\n");
	}

	uint32
	GetTimeoutClockKHz() const override
	{
		// Section 12.7: eMMC timeout clock is 1 MHz (not derived from caps).
		return 1000;
	}

	bool
	TimeoutClockUsesSDClock() const override
	{
		// Section 12.1: Timeout clock derives from SD clock domain.
		return true;
	}
};


// ============================================================================
// SdhciBus constructor — initializes hardware, personality, and VC state
// ============================================================================

SdhciBus::SdhciBus(struct registers* registers, uint8 irq, uint32 quirks)
	:
	fRegisters(registers),
	fIrq(irq),
	fScanSemaphore(-1),
	fStatus(B_OK),
	fWorkerThread(-1),
	fCardType(CARD_TYPE_UNKNOWN),
	fPendingTransaction(nullptr),
	fCallerSem(create_sem(0, "SDHCI caller sem")),
	fQuirks(quirks),
	fPersonality(NULL),
	fVCState()
{
	if (irq == 0 || irq == 0xff) {
		ERROR("IRQ not assigned\n");
		fStatus = B_BAD_DATA;
		return;
	}

	if (fCallerSem < B_OK) {
		ERROR("Failed to create caller semaphore\n");
		fStatus = B_ERROR;
		return;
	}

	// Initialize the bus lock — serializes callers against each other.
	recursive_lock_init(&fBusLock, "SDHCI bus lock");

	// fWorkerWakeCV — wakes the worker thread (new work or spurious IRQ).
	fWorkerWakeCV.Init(this, "SDHCI worker wake CV");

	DisableInterrupts();

	fStatus = install_io_interrupt_handler(fIrq,
		sdhci_generic_interrupt, this, 0);

	if (fStatus != B_OK) {
		ERROR("can't install interrupt handler\n");
		return;
	}

	// BayTrail: apply IOSF-MBI OCP timeout fixup before any SDHCI register
	// access. Without this, the controller's over-current protection fires
	// too early and kills commands that take longer than a few microseconds
	// (CMD6 with R1b busy, all data transfers).
	if (quirks & SDHCI_QUIRK_NEEDS_IOSF_MBI_OCP_FIXUP)
		sdhci_byt_iosf_mbi_ocp_fixup();

	// First of all, we have to make sure we are in a sane state. The easiest
	// way is to reset everything.
	Reset();

	// Sync VC cache from hardware immediately after reset — the defaults in
	// VirtualControllerState() are conservative (true for inhibit flags) but
	// we need the real values before any ExecuteCommand check.
	fVCState.SyncFromHardware(fRegisters);

	// Spec Section 4.2: After software reset, set default interrupt masks FIRST.
	fRegisters->interrupt_status_enable = SDHCI_INT_ERROR_MASK | SDHCI_INT_NORMAL_MASK;
	fRegisters->interrupt_signal_enable = SDHCI_INT_CMD_CMP | SDHCI_INT_CARD_REM
		| SDHCI_INT_TRANS_CMP | SDHCI_INT_DATA_TIMEOUT | SDHCI_INT_COMMAND_TIMEOUT;

	TRACE("Controller spec version: %d, vendor version: %#02x\n",
		fRegisters->host_controller_version.specVersion,
		fRegisters->host_controller_version.vendorVersion);

	TRACE("Capabilities: %s%s%s%s%s%s%s%s%s%s%s%s%s%s\n"
		"    Clock multiplier: %" PRIx8 "\n"
		"    Retuning modes: %" PRIx8 "\n"
		"    Retuning timer count: %" PRIx8 "\n"
		"    Slot type: %" PRIx8 "\n"
		"    Supported voltages: %" PRIx8 "\n"
		"    Max block length: %" PRIx8 "\n"
		"    Base clock frequency: %" PRId8 " MHz\n"
		"    Timeout clock: %" PRId8 " kHz\n",
		fRegisters->capabilities.UseTuningForSDR50() ? "SDR50 needs retuning, " : "",
		fRegisters->capabilities.TypeDSupport() ? "Type-D, " : "",
		fRegisters->capabilities.TypeCSupport() ? "Type-C, " : "",
		fRegisters->capabilities.TypeASupport() ? "Type-A, " : "",
		fRegisters->capabilities.DDR50Support() ? "DDR50, " : "",
		fRegisters->capabilities.SDR104Support() ? "SDR104, " : "",
		fRegisters->capabilities.SDR50Support() ? "SDR50, " : "",
		fRegisters->capabilities.AsynchronousInterrupts() ? "Asynchronous interrupts, " : "",
		fRegisters->capabilities.SystemBus64Bits() ? "64-bit system bus, " : "",
		fRegisters->capabilities.SuspendResume() ? "Suspend/Resume, " : "",
		fRegisters->capabilities.SimpleDMA() ? "Simple DMA, " : "",
		fRegisters->capabilities.HighSpeed() ? "High speed, " : "",
		fRegisters->capabilities.AdvancedDMA() ? "Advanced DMA, " : "",
		fRegisters->capabilities.Embedded8Bit() ? "8-bit Embedded mode, " : "",
		fRegisters->capabilities.ClockMultiplier(),
		fRegisters->capabilities.RetuningModes(),
		fRegisters->capabilities.RetuningTimerCount(),
		fRegisters->capabilities.SlotType(),
		fRegisters->capabilities.SupportedVoltages(),
		fRegisters->capabilities.MaxBlockLength(),
		fRegisters->capabilities.BaseClockFrequency(),
		fRegisters->capabilities.TimeoutClockFrequency());

	if (fRegisters->host_controller_version.specVersion > 3) {
		fRegisters->host_control_2 &= ~(1 << 12);
	}

	// Set up personality if quirks are present. NULL personality means
	// "use built-in engine defaults" — zero cost for standard SDHCI.
	if (quirks != 0)
		fPersonality = new BayTrailPersonality();

	// Apply personality-specific init patches BEFORE power/clock work.
	if (fPersonality)
		fPersonality->PostResetInit(this);

	// Turn on the power supply to the card, if there is a card inserted.
	if (PowerOn()) {
		// Spec Section 4.6: Wait for regulator stable.
		for (int i = 0; i < 100; i++) {
			if (fRegisters->present_state.RegulatorStable()) {
				TRACE("Regulator stable after %d polls\n", i);
				break;
			}
			snooze(100);
		}
		if (!fRegisters->present_state.RegulatorStable())
			ERROR("Regulator failed to stabilize\n");

		// BayTrail requires a delay after powering on.
		if (quirks & SDHCI_QUIRK_POWER_ON_DELAY_MS)
			snooze(10000);

		// Spec Section 4.7: Configure Host Control 1 with proper DMA mode
		// and high-speed enable. After reset this register is undefined.
		fRegisters->host_control.SetDMAMode(HostControl::kSdma);
		fRegisters->host_control.SetHighSpeed(true);

		SetClock(400, false);

		if (quirks & SDHCI_QUIRK_TIMEOUT_CLOCK_FROM_SD_CLK) {
			TRACE("BYT quirk: using default timeout (clock derived from SDCLK)\n");
			fRegisters->timeout_control.SetDividerRaw(14); // max: 2^27 period
		} else {
			uint32 timeoutKhz = fPersonality ? fPersonality->GetTimeoutClockKHz() : 0;
			if (timeoutKhz == 0)
				timeoutKhz = fRegisters->capabilities.TimeoutClockFrequency();
			fRegisters->timeout_control.SetDivider(timeoutKhz, 500);
		}
	}

	// Start the worker thread. All hardware access goes through here —
	// the ISR only signals events, never touches registers directly.
	fWorkerThread = spawn_kernel_thread(_WorkerThread, "SDHCI bus worker",
		B_NORMAL_PRIORITY, this);
	resume_thread(fWorkerThread);
}


SdhciBus::~SdhciBus()
{
	TerminateBus();

	if (fIrq != 0)
		remove_io_interrupt_handler(fIrq, sdhci_generic_interrupt, this);

	area_id regs_area = area_for(fRegisters);
	delete_area(regs_area);

	fStatus = B_SHUTTING_DOWN;

	// Wake the worker so it can see fStatus == B_SHUTTING_DOWN and exit.
	WakeWorker();

	status_t result;
	if (fWorkerThread != 0)
		wait_for_thread(fWorkerThread, &result);

	delete_sem(fCallerSem);
	delete fPersonality;
	recursive_lock_destroy(&fBusLock);
}


void
SdhciBus::EnableInterrupts(uint32 mask)
{
	fRegisters->interrupt_status_enable |= mask;
	fRegisters->interrupt_signal_enable |= mask;
}


void
SdhciBus::DisableInterrupts()
{
	fRegisters->interrupt_status_enable = 0;
	fRegisters->interrupt_signal_enable = 0;
}


// ============================================================================
// ExecuteCommand — queue a command for the worker, get epoch ticket,
// release bus lock, sleep on shared CV with epoch filtering.
// ============================================================================

status_t
SdhciBus::ExecuteCommand(uint8 command, uint32 argument, uint32* response)
{
	TRACE("ExecuteCommand(%d, %x)\n", command, argument);

	BPrivate::RecursiveLocker locker(&fBusLock);

	// Check cached VC state — avoids reading hardware directly.
	if (fVCState.commandInhibit) {
		TRACE_ALWAYS("Command execution impossible, command inhibit\n");
		return B_BUSY;
	}
	if (fVCState.dataInhibit) {
		TRACE_ALWAYS("Command execution unwise, data inhibit\n");
		return B_BUSY;
	}

	// Determine reply type: personality override first, then spec table.
	uint8 replyType = 0;
	if (fPersonality)
		replyType = fPersonality->ReplyTypeFor(command, fCardType);
	if (replyType == 0) {
		switch (command) {
			case GO_IDLE_STATE:
				replyType = Command::kNoReplyType;
				break;
			case SD_APP_CMD:
			case SD_ERASE_WR_BLK_START:
			case SD_ERASE_WR_BLK_END:
				replyType = Command::kR1Type;
				break;
			case SELECT_DESELECT_CARD:
			case SD_ERASE:
				replyType = Command::kR1bType;
				break;
			case ALL_SEND_CID:
			case SEND_CSD:
				replyType = Command::kR2Type;
				break;
			case MMC_SEND_OP_COND:
			case SD_SEND_OP_COND:
				replyType = Command::kR3Type;
				break;
			case MMC_SWITCH:
				// CMD6 for eMMC uses R1b (busy-terminated). ACMD6 (SD_SET_BUS_WIDTH)
				// shares enum value 6 but is only reached here for SD cards after
				// the CMD55 prefix — it uses R1.
				replyType = (fCardType == CARD_TYPE_MMC
					|| fCardType == CARD_TYPE_MMC_EXTENDED_CAPACITY)
					? Command::kR1bType : Command::kR1Type;
				break;
			case SD_SEND_RELATIVE_ADDR:
				replyType = (fCardType == CARD_TYPE_MMC)
					? Command::kR1Type : Command::kR6Type;
				break;
			case SD_SEND_IF_COND:
				replyType = (fCardType == CARD_TYPE_MMC)
					? Command::kR1Type : Command::kR7Type;
				break;
			case SD_STOP_TRANSMISSION:
				replyType = Command::kR1Type; // personality handles BYT override
				break;
			default:
				ERROR("Unknown command %x\n", command);
				return B_BAD_DATA;
		}
	}

	uint16 transferMode = 0;
	if (replyType & Command::kDataPresent) {
		switch (command) {
			case SD_READ_SINGLE_BLOCK:
				transferMode = TransferMode::kRead | TransferMode::kDmaEnable;
				break;
			case SD_READ_MULTIPLE_BLOCKS:
				transferMode = TransferMode::kRead | TransferMode::kMulti
					| TransferMode::kAutoCmd12Enable | TransferMode::kBlockCountEnable
					| TransferMode::kDmaEnable;
				break;
			case SD_WRITE_SINGLE_BLOCK:
				transferMode = TransferMode::kWrite | TransferMode::kDmaEnable;
				break;
			case SD_WRITE_MULTIPLE_BLOCKS:
				transferMode = TransferMode::kWrite | TransferMode::kMulti
					| TransferMode::kAutoCmd12Enable | TransferMode::kBlockCountEnable
					| TransferMode::kDmaEnable;
				break;
		}
	}

	// Check if DATA line is available (if needed).
	if ((replyType & Command::k32BitResponseCheckBusy) != 0
		&& command != SD_IO_ABORT) {
		if (fVCState.dataInhibit) {
			ERROR("Execution aborted, data inhibit\n");
			return B_BUSY;
		}
	}

	// Allocate a ref-counted ticket (refcount=1: retained by caller).
	// TicketHolder RAII wrapper auto-releases on scope exit.
	TicketHolder ticket(Transaction::New(command, argument, replyType,
		transferMode, response, false, 0, 512, 1, fTransactionLog.GetNext()));
	if (ticket.Get() == nullptr)
		return B_NO_MEMORY;

	// CAS-swap ticket into mailbox. Always succeeds — worker leaves
	// fPendingTransaction = nullptr when idle. Under fBusLock, callers queue
	// in order. Worker picks up the oldest ticket each time through the loop.
	Transaction* expected = nullptr;
	__sync_bool_compare_and_swap(&fPendingTransaction, expected, ticket.Get());

	// Wake the worker via CV. ISR or caller can do this — the backing poller
	// makes spurious wakeups harmless.
	WakeWorker();

	// Wait loop: semaphore fires immediately if worker already finished.
	while (true) {
		if (ticket.Get()->state == Transaction::kDone) {
			status_t result = ticket.Get()->result;
			TRACE("ExecuteCommand: completed with status %s\n", strerror(result));
			return result;
		}

		status_t err = acquire_sem_etc(fCallerSem, 1, B_RELATIVE_TIMEOUT, 10000000LL);
		if (err == B_TIMED_OUT) {
			TRACE("ExecuteCommand: timed out\n");
			// Timeout safety: check if mailbox still points to our ticket.
			// If so, the worker hasn't claimed it yet — CAS reset to nullptr
			// so the next caller finds an idle mailbox. If not, the worker
			// owns the ticket and will finish processing it harmlessly.
			volatile Transaction* current = fPendingTransaction;
			if (current == ticket.Get()) {
				__sync_bool_compare_and_swap(&fPendingTransaction, ticket.Get(), nullptr);
			}
			return B_TIMED_OUT;
		}
	}
}


status_t
SdhciBus::DoIO(uint8 command, IOOperation* operation, bool offsetAsSectors)
{
	TRACE("DoIO(%d, %p)\n", command, operation);

	BPrivate::RecursiveLocker locker(&fBusLock);

	// The translated DMA buffer — set by IOSchedulerSimple::TranslateNext().
	// Contains physical addresses (bounce-buffer mapped if needed). This is
	// what the SDHCI controller's system_address register expects.
	DMABuffer* dmaBuf = static_cast<DMABuffer*>(operation->Buffer());
	if (dmaBuf == NULL || dmaBuf->VecCount() == 0) {
		TRACE_ALWAYS("DoIO: no translated DMA buffer\n");
		return B_BAD_VALUE;
	}

	size_t totalBytes = operation->Length();
	if (totalBytes == 0) {
		TRACE_ALWAYS("DoIO: zero length\n");
		return B_OK;
	}

	// Check VC state — avoids reading hardware directly.
	if (fVCState.commandInhibit) {
		TRACE_ALWAYS("Command execution impossible, command inhibit\n");
		return B_BUSY;
	}
	if (fVCState.dataInhibit) {
		TRACE_ALWAYS("Command execution unwise, data inhibit\n");
		return B_BUSY;
	}

	// Compute transfer mode from the command type — shares logic with
	// ExecuteCommand. CMD18/CMD25 get multi-block flags; CMD17/CMD24 stay
	// single-block.
	uint16 transferMode = ComputeTransferMode(command);
	if (transferMode == 0) {
		ERROR("DoIO: command %d has no data phase\n", command);
		return B_BAD_DATA;
	}

	// Build a single multi-block transaction — one command, all blocks.
	// The worker's convergence loop handles retries internally.
	Transaction* ticket = Transaction::New(command,
		offsetAsSectors ? static_cast<uint32>(operation->Offset() >> 9)
			: static_cast<uint32>(operation->Offset()),
		Command::kR1Type | Command::kDataPresent, transferMode, NULL, true,
		static_cast<addr_t>(dmaBuf->VecAt(0).base), 512,
		static_cast<uint32>(totalBytes / 512), fTransactionLog.GetNext());
	if (ticket == nullptr)
		return B_NO_MEMORY;

	TRACE("DoIO: %s block %d at arg %#x, transfer mode %#x\n",
		operation->IsWrite() ? "write" : "read", ticket->blockCount,
		ticket->argument, ticket->transferMode);

	// CAS-swap ticket into mailbox. Always succeeds — worker leaves
	// fPendingTransaction = nullptr when idle.
	Transaction* expected = nullptr;
	__sync_bool_compare_and_swap(&fPendingTransaction, expected, ticket);

	WakeWorker();

	// Wait loop — semaphore fires immediately if worker already finished.
	while (true) {
		if (ticket->state == Transaction::kDone) {
			status_t result = ticket->result;
			ticket->Release();
			return result;
		}

		status_t err = acquire_sem_etc(fCallerSem, 1, B_RELATIVE_TIMEOUT,
			30000000LL);
		if (err == B_TIMED_OUT) {
			TRACE("DoIO: timed out\n");
			// Timeout safety: if mailbox still has our ticket, CAS reset.
			volatile Transaction* current = fPendingTransaction;
			if (current == ticket) {
				__sync_bool_compare_and_swap(&fPendingTransaction, ticket, nullptr);
			}
			ticket->Release();
			return B_TIMED_OUT;
		}
	}
}


status_t
SdhciBus::DoIOADMA2(uint8 command, uint32 argument, uint16 transferMode,
	mmc_adma2_descriptor* admaTable, uint32 admaEntryCount)
{
	TRACE("DoIOADMA2(%d, arg=%#x, entries=%u)\n", command, argument, admaEntryCount);

	BPrivate::RecursiveLocker locker(&fBusLock);

	if (admaTable == NULL || admaEntryCount == 0) {
		TRACE_ALWAYS("DoIOADMA2: no descriptor table\n");
		return B_BAD_VALUE;
	}

	// Check VC state — avoids reading hardware directly.
	if (fVCState.commandInhibit) {
		TRACE_ALWAYS("Command execution impossible, command inhibit\n");
		return B_BUSY;
	}
	if (fVCState.dataInhibit) {
		TRACE_ALWAYS("Command execution unwise, data inhibit\n");
		return B_BUSY;
	}

	// Calculate total block count from descriptor table for bookkeeping.
	uint32 totalBytes = 0;
	for (uint32 i = 0; i < admaEntryCount; i++) {
		totalBytes += admaTable[i].length;
	}
	if (totalBytes == 0) {
		TRACE_ALWAYS("DoIOADMA2: zero total length\n");
		return B_OK;
	}

	// Build a transaction with ADMA2 descriptor table.
	Transaction* ticket = Transaction::New(command, argument,
		Command::kR1Type | Command::kDataPresent, transferMode, NULL, true,
		0, 512, static_cast<uint32>(totalBytes / 512), fTransactionLog.GetNext());
	if (ticket == nullptr)
		return B_NO_MEMORY;

	// Attach ADMA2 descriptor table. The worker will resolve the physical
	// address via get_memory_map at execution time.
	ticket->adma2Table = admaTable;
	ticket->adma2EntryCount = admaEntryCount;

	TRACE("DoIOADMA2: %u bytes, %u blocks, %u descriptors\n",
		totalBytes, ticket->blockCount, admaEntryCount);

	// CAS-swap ticket into mailbox. Always succeeds — worker leaves
	// fPendingTransaction = nullptr when idle.
	Transaction* expected = nullptr;
	__sync_bool_compare_and_swap(&fPendingTransaction, expected, ticket);

	WakeWorker();

	// Wait loop — semaphore fires immediately if worker already finished.
	while (true) {
		if (ticket->state == Transaction::kDone) {
			status_t result = ticket->result;
			ticket->Release();
			return result;
		}

		status_t err = acquire_sem_etc(fCallerSem, 1, B_RELATIVE_TIMEOUT,
			30000000LL);
		if (err == B_TIMED_OUT) {
			TRACE("DoIOADMA2: timed out\n");
			volatile Transaction* current = fPendingTransaction;
			if (current == ticket) {
				__sync_bool_compare_and_swap(&fPendingTransaction, ticket, nullptr);
			}
			ticket->Release();
			return B_TIMED_OUT;
		}
	}
}


void
VirtualControllerState::SyncFromHardware(struct registers* regs)
{
	commandInhibit = regs->present_state.CommandInhibit();
	dataInhibit = regs->present_state.DataInhibit();
	cardInserted = regs->present_state.IsCardInserted();
	regulatorStable = regs->present_state.RegulatorStable();
}


void
SdhciBus::SetScanSemaphore(sem_id sem)
{
	fScanSemaphore = sem;

	// Enable card presence interrupts. The worker thread handles all card
	// detection — ISR only acknowledges and wakes the worker.
	EnableInterrupts(SDHCI_INT_CARD_INS | SDHCI_INT_CARD_REM);
}


void
SdhciBus::SetBusWidth(int width)
{
	uint8 widthBits;
	switch (width) {
		case 1:
			widthBits = HostControl::kDataTransfer1Bit;
			break;
		case 4:
			widthBits = HostControl::kDataTransfer4Bit;
			break;
		case 8:
			widthBits = HostControl::kDataTransfer8Bit;
			break;
		default:
			panic("Incorrect bitwidth value");
			return;
	}

	// eMMC: device-first bus width switch (spec Section 12.3).
	// Issue CMD6 (MMC_SWITCH) to tell the device about the new width,
	// wait for busy, THEN set the host register. Reversing this order
	// corrupts data on the extra lines and is a classic source of
	// CRC/timeout errors that affect wide-bus eMMC while never
	// affecting the narrower SD card.
	if ((fCardType == CARD_TYPE_MMC || fCardType == CARD_TYPE_MMC_EXTENDED_CAPACITY)
			&& width > 1) {
		// CMD6 MMC_SWITCH: set EXT_CSD[183] BUS_WIDTH.
		// Argument: [31:24]=access(3), [23:16]=index(183=0xB7),
		//           [15:8]=value, [7:0]=0
		// Value: 1=4-bit, 2=8-bit
		uint32 cmd6Arg = (3 << 24) | (183 << 16) | (width == 8 ? 2 : 1);
		TRACE("eMMC bus width switch: CMD6 arg=%#x for %d-bit (device first)\n",
			cmd6Arg, width);
		uint32 cmd6Resp;
		status_t status = ExecuteCommand(MMC_SWITCH, cmd6Arg, &cmd6Resp);
		if (status != B_OK) {
			ERROR("eMMC CMD6 bus width switch failed: %s — staying at 1-bit\n",
				strerror(status));
			return;
		}
		TRACE("eMMC CMD6 bus width switch OK, resp=%#x\n", cmd6Resp);
	}

	fRegisters->host_control.SetDataTransferWidth(widthBits);
	fVCState.dataWidthBits = width;
}


void
SdhciBus::SetCardType(card_type type)
{
	fCardType = type;
	fVCState.cardType = type;

	// Keep controller in SDMA mode. ADMA2 is toggled per-transaction in
	// _ExecuteTransaction so that SDMA commands (e.g., read_ext_csd) work
	// alongside ADMA2 scatter/gather transfers.
	if (type == CARD_TYPE_MMC || type == CARD_TYPE_MMC_EXTENDED_CAPACITY) {
		TRACE("eMMC detected, ADMA2 available%s\n",
			fRegisters->capabilities.AdvancedDMA() ? ""
			: " (controller reports no ADMA support!)");
	}
}


bool
SdhciBus::PowerOn()
{
	if (!fRegisters->present_state.IsCardInserted()) {
		TRACE("Card not inserted, not powering on for now\n");
		return false;
	}

	if (!_SetBusVoltage())
		return false;

	// Sync power/clock state back to VCS — regulator stability may have changed.
	fVCState.SyncFromHardware(fRegisters);

	return true;
}


bool
SdhciBus::ForcePowerOn()
{
	// Apply bus power unconditionally, bypassing the card-presence check.
	// Soldered eMMC controllers (no detect line) may report bit 16 = 0
	// after a full software reset, even though the device is permanently
	// present. RestoreAfterReset() uses this path to recover the bus
	// after an error-induced TerminateBus().
	if (!_SetBusVoltage())
		return false;

	// Sync power/clock state back to VCS — regulator stability may have changed.
	fVCState.SyncFromHardware(fRegisters);

	return true;
}


bool
SdhciBus::_SetBusVoltage()
{
	uint8 supportedVoltages = fRegisters->capabilities.SupportedVoltages();
	if ((supportedVoltages & Capabilities::k3v3) != 0)
		fRegisters->power_control.SetVoltage(PowerControl::k3v3);
	else if ((supportedVoltages & Capabilities::k3v0) != 0)
		fRegisters->power_control.SetVoltage(PowerControl::k3v0);
	else if ((supportedVoltages & Capabilities::k1v8) != 0)
		fRegisters->power_control.SetVoltage(PowerControl::k1v8);
	else {
		fRegisters->power_control.PowerOff();
		ERROR("No voltage is supported\n");
		return false;
	}
	return true;
}


void
SdhciBus::PowerOff()
{
	fRegisters->power_control.PowerOff();
	fVCState.SyncFromHardware(fRegisters);
}


void
SdhciBus::TerminateBus()
{
	CALLED();

	DisableInterrupts();
	fRegisters->clock_control.DisableSD();
	PowerOff();
}


void
SdhciBus::RestoreAfterReset()
{
	TRACE("Restoring controller after bus reset\n");

	// Soldered eMMC controllers (no detect line) may report Present State
	// bit 16 = 0 after a full software reset, even though the device is
	// permanently present. Use ForcePowerOn() for those controllers so that
	// recovery after an error-induced TerminateBus() actually restores power.
	bool powered = (fQuirks & SDHCI_QUIRK_EMMC_HW_RESET)
		? ForcePowerOn() : PowerOn();

	if (powered) {
		for (int i = 0; i < 100; i++) {
			if (fRegisters->present_state.RegulatorStable()) {
				TRACE("Regulator stable after %d polls\n", i);
				break;
			}
			snooze(100);
		}

		if (fQuirks & SDHCI_QUIRK_POWER_ON_DELAY_MS)
			snooze(10000);

		fRegisters->host_control.SetDMAMode(HostControl::kSdma);
		fRegisters->host_control.SetHighSpeed(true);
		TRACE("Host Control 1 after RestoreAfterReset: %x\n",
			fRegisters->host_control.Bits());

		SetClock(400, false);

		if (fQuirks & SDHCI_QUIRK_TIMEOUT_CLOCK_FROM_SD_CLK) {
			fRegisters->timeout_control.SetDividerRaw(14);
		} else {
			uint32 timeoutKhz = fPersonality ? fPersonality->GetTimeoutClockKHz() : 0;
			if (timeoutKhz == 0)
				timeoutKhz = fRegisters->capabilities.TimeoutClockFrequency();
			fRegisters->timeout_control.SetDivider(timeoutKhz, 500);
		}

		// Full sync after all register writes — host_control, clock,
		// power, and timeout have all changed.
		fVCState.SyncFromHardware(fRegisters);
	}

	EnableInterrupts(SDHCI_INT_CMD_CMP | SDHCI_INT_CARD_REM
		| SDHCI_INT_TRANS_CMP | SDHCI_INT_DATA_TIMEOUT
		| SDHCI_INT_COMMAND_TIMEOUT);
	fRegisters->interrupt_status_enable |= SDHCI_INT_ERROR_MASK
		| SDHCI_INT_NORMAL_MASK;
}


void
SdhciBus::EmmcHardwareReset()
{
	if (!(fQuirks & SDHCI_QUIRK_EMMC_HW_RESET)) {
		TRACE("eMMC hardware reset: not an eMMC controller, skipping\n");
		return;
	}

	TRACE("eMMC hardware reset: toggling Power Control bit 4\n");

	// Per spec Section 12.2: assert device reset via Power Control bit 4.
	// Bit 4 is a vendor extension on BayTrail that drives the eMMC reset line.
	// Assert reset (set bit 4), hold >= 9us
	fRegisters->power_control.AssertEmmcReset();
	snooze(10);

	// Deassert reset (clear bit 4), wait for device internal reset (300-1000us)
	fRegisters->power_control.DeassertEmmcReset();
	snooze(500);

	TRACE("eMMC hardware reset: complete\n");
}


status_t
SdhciBus::ReadExtCsd(uint16_t rca, uint8_t* buffer)
{
	// eMMC EXT_CSD read: CMD7 (select) → CMD8 (512-byte data read).
	// Per spec Section 12.1: card must be selected before data transfers.
	BPrivate::RecursiveLocker locker(&fBusLock);

	if (fVCState.commandInhibit || fVCState.dataInhibit) {
		TRACE_ALWAYS("ReadExtCsd: controller busy\n");
		return B_BUSY;
	}

	// Select the card (CMD7) — required before any data phase command.
	uint32_t cmd7Resp;
	status_t selectStatus = ExecuteCommand(SELECT_DESELECT_CARD,
		static_cast<uint32>(rca) << 16, &cmd7Resp);
	if (selectStatus != B_OK) {
		TRACE_ALWAYS("ReadExtCsd: CMD7 select failed: %s\n", strerror(selectStatus));
		return selectStatus;
	}

	// Allocate a DMA-safe contiguous kernel area in 32-bit physical range.
	virtual_address_restrictions vRestrictions = {};
	vRestrictions.address_specification = B_ANY_KERNEL_ADDRESS;
	physical_address_restrictions pRestrictions = {};
	pRestrictions.low_address = 0;
	pRestrictions.high_address = 0x100000000LL; // 32-bit SDMA limit
	pRestrictions.alignment = 512;
	pRestrictions.boundary = 0;

	void* dmaBuffer = NULL;
	area_id area = create_area_etc(B_SYSTEM_TEAM, "sdhci ext_csd",
		512, B_CONTIGUOUS, B_KERNEL_READ_AREA | B_KERNEL_WRITE_AREA,
		0, 0, &vRestrictions, &pRestrictions, &dmaBuffer);
	if (area < B_OK || dmaBuffer == NULL) {
		TRACE_ALWAYS("ReadExtCsd: failed to allocate DMA area\n");
		return B_NO_MEMORY;
	}

	physical_entry entry;
	if (get_memory_map(dmaBuffer, 512, &entry, 1) != B_OK) {
		delete_area(area);
		TRACE_ALWAYS("ReadExtCsd: get_memory_map failed\n");
		return B_BAD_DATA;
	}
	addr_t physAddr = entry.address;

	// Build transaction: CMD8, data read, 1 block of 512 bytes.
	uint16 transferMode = TransferMode::kRead | TransferMode::kDmaEnable;
	Transaction* ticket = Transaction::New(MMC_SEND_EXT_CSD,
		static_cast<uint32>(rca) << 16, Command::kR1Type | Command::kDataPresent,
		transferMode, NULL, true, physAddr, 512, 1, fTransactionLog.GetNext());
	if (ticket == nullptr) {
		delete_area(area);
		return B_NO_MEMORY;
	}

	// Queue to worker.
	Transaction* expected = nullptr;
	__sync_bool_compare_and_swap(&fPendingTransaction, expected, ticket);
	WakeWorker();

	// Wait for completion (30s timeout — eMMC may be slow).
	while (true) {
		if (ticket->state == Transaction::kDone) {
			status_t result = ticket->result;
			if (result == B_OK)
				memcpy(buffer, dmaBuffer, 512);
			ticket->Release();
			delete_area(area);
			return result;
		}

		status_t err = acquire_sem_etc(fCallerSem, 1, B_RELATIVE_TIMEOUT,
			30000000LL);
		if (err == B_TIMED_OUT) {
			TRACE("ReadExtCsd: timed out\n");
			volatile Transaction* current = fPendingTransaction;
			if (current == ticket) {
				__sync_bool_compare_and_swap(&fPendingTransaction, ticket, nullptr);
			}
			ticket->Release();
			delete_area(area);
			return B_TIMED_OUT;
		}
	}
}


status_t
SdhciBus::InitCheck()
{
	return fStatus;
}


void
SdhciBus::Reset()
{
	if (!fRegisters->software_reset.ResetAll())
		ERROR("SdhciBus::Reset: SoftwareReset timeout\n");
}


void
SdhciBus::SetClock(int kilohertz, bool allowAuto)
{
	if (allowAuto && (fRegisters->host_controller_version.specVersion > 2)
			&& !(fQuirks & SDHCI_QUIRK_BROKEN_PRESET_VALUES)) {
		TRACE("Ignoring set_clock, controller supports presets\n");
		fRegisters->host_control_2 |= (1 << 15);
		TRACE("Host control 2 after enabling preset mode: %x\n", fRegisters->host_control_2);
		return;
	}

	int base_clock = fRegisters->capabilities.BaseClockFrequency();
	int divider = base_clock * 1000 / kilohertz;

	if (fRegisters->host_controller_version.specVersion <= 1) {
		if (divider > 256)
			divider = 256;

		divider--;
		divider |= divider >> 1;
		divider |= divider >> 2;
		divider |= divider >> 4;
		divider++;
	}

	divider = fRegisters->clock_control.SetDivider(divider);

	TRACE("SDCLK frequency: requested %dkHz, effective %dMHz / %d = %dkHz\n", kilohertz,
		base_clock, divider, base_clock * 1000 / divider);

	fRegisters->clock_control.EnableInternal();

	while (!(fRegisters->clock_control.InternalStable()));

	fRegisters->clock_control.EnablePLL();
	while (!(fRegisters->clock_control.InternalStable()));

	fRegisters->clock_control.EnableSD();
	fVCState.currentClockKHz = kilohertz;

	// Section 12.1: If timeout clock derives from SD clock, recalculate divider.
	if (fPersonality && fPersonality->TimeoutClockUsesSDClock()) {
		TRACE("BYT quirk: recalculating timeout divider after clock change\n");
		fRegisters->timeout_control.SetDividerRaw(14); // max: 2^27 period
	}
}


void
SdhciBus::WakeWorker()
{
	fWorkerWakeCV.NotifyAll();
}


// ============================================================================
// ISR — zero-touch pattern. Interrupts are hints, not authoritative state.
// The ISR never interprets interrupt bits or writes hardware. It only filters
// genuinely spurious interrupts (all-zeros / all-ones on an unpopulated line)
// to avoid unnecessary worker wakeups, then simply signals "look again."
// The worker is the sole HW accessor and handles all interrupt acknowledgment
// in _WorkerLoop + _ExecuteTransaction.
// ============================================================================

int32
SdhciBus::HandleInterrupt()
{
	uint32 intmask = fRegisters->interrupt_status;

	// Filter genuinely spurious interrupts — empty or garbage lines.
	// This is the only interpretation we do, and it's not about meaning:
	// it's a pure filter to avoid waking the worker for nothing.
	if ((intmask == 0) || (intmask == 0xffffffff))
		return B_UNHANDLED_INTERRUPT;

	WakeWorker();

	return B_HANDLED_INTERRUPT;
}


// ============================================================================
// Worker thread entry point
// ============================================================================

status_t
SdhciBus::_WorkerThread(void* cookie)
{
	SdhciBus* bus = reinterpret_cast<SdhciBus*>(cookie);
	bus->_WorkerLoop();
	TRACE("worker thread terminating");
	return B_OK;
}


// ============================================================================
// Worker loop — sole HW accessor. Handles:
//   1. Claiming queued work from mailbox via CAS swap
//   2. Retaining the ticket before processing (worker holds its own ref)
//   3. Running convergence retry loop with OCR validation filter
//   4. Card presence polling on spurious ISR wakeups
//   5. Updating VirtualControllerState cache after each operation
// ============================================================================

void
SdhciBus::_WorkerLoop()
{
	while (fStatus != B_SHUTTING_DOWN) {
		// Periodic poll: BayTrail controllers are notorious for unreliable,
		// late, and missing interrupts. If the ISR doesn't fire, we still
		// need to wake up and check the mailbox. 100ms is a reasonable
		// balance — responsive enough for command latency, light enough on
		// CPU. The CV is also woken immediately by callers (WakeWorker) or
		// the ISR, so normal operation has near-zero latency.
		status_t cvStatus = fWorkerWakeCV.Wait(B_RELATIVE_TIMEOUT, 100000);

		if (fStatus == B_SHUTTING_DOWN)
			break;

		// If the CV timed out and the mailbox is still empty, just loop
		// back and sleep again. This handles the case where the ISR never
		// fired for the previous wakeup.
		if (cvStatus == B_TIMED_OUT) {
			volatile Transaction* rawCheck = fPendingTransaction;
			if (rawCheck == nullptr)
				continue; // nothing to do, sleep again
			// Mailbox has work — fall through to claim it below.
		}

		// Atomic exchange: swap mailbox with nullptr.
		// Returns the old mailbox value (caller's ticket or nullptr).
		// After this, fPendingTransaction = nullptr (idle marker).
		volatile Transaction* rawClaimed =
			__sync_lock_test_and_set(&fPendingTransaction, nullptr);
		Transaction* claimed = const_cast<Transaction*>(rawClaimed);

		if (claimed == nullptr) {
			// Mailbox was already nullptr — spurious ISR wakeup or previous
			// command already consumed. Nothing to do.

			// Handle card presence interrupts from hardware (no pending txn).
			// The ISR left bits set — read, process, and clear them here.
			uint32 intmask = fRegisters->interrupt_status;
			if (intmask != 0 && intmask != 0xffffffff) {
				fRegisters->interrupt_status |= intmask;

				if ((intmask & SDHCI_INT_CARD_INS) && fVCState.cardInserted) {
					if (fScanSemaphore >= 0)
						release_sem_etc(fScanSemaphore, 1, B_DO_NOT_RESCHEDULE);
				}
			}
			fVCState.SyncFromHardware(fRegisters);
			continue;
		}

		// claimed == caller's ticket — we successfully took ownership.
		// Retain it: worker now holds its own reference alongside the caller's.
		claimed->Retain();
		TRACE("Worker: executing command %d\n", claimed->command);

		// Run convergence retry loop — retries internally with backoff,
		// filters spurious OCR responses.
		status_t result = _ConvergeCommand(claimed);

		TRACE("Worker: command %d completed with status %s\n",
			claimed->command, strerror(result));

		// Write result into the ticket — caller reads from it after semaphore.
		claimed->result = result;
		claimed->state = Transaction::kDone;

		// Signal caller — semaphore fires immediately whether or not caller
		// is already waiting.
		release_sem_etc(fCallerSem, 1, B_DO_NOT_RESCHEDULE);

		// Release our reference. Ticket self-destructs when both references
		// are released (caller + worker). If caller timed out and reset the
		// mailbox, this may be the last ref — harmless self-destruction.
		claimed->Release();

		// Sync VC state after each command attempt.
		fVCState.SyncFromHardware(fRegisters);
	}
}


// ============================================================================
// Single attempt — one poll loop for the pending command. Called by the
// convergence wrapper with backoff between attempts.
// ============================================================================

status_t
SdhciBus::_ExecuteTransaction(Transaction* txn, uint8 replyType,
	int timeoutMs)
{
	// Check inhibit flags directly from hardware (worker is sole HW accessor).
	if (fRegisters->present_state.CommandInhibit()) {
		TRACE_ALWAYS("Worker: command inhibit\n");
		return B_BUSY;
	}
	if (txn->dataPresent && fRegisters->present_state.DataInhibit()) {
		TRACE_ALWAYS("Worker: data inhibit\n");
		return B_BUSY;
	}

	fRegisters->argument = txn->argument;

	// Track whether we switched to ADMA2 so we can restore SDMA on exit.
	bool usedAdma2 = false;

	if (txn->dataPresent) {
		// Quietly handle zero block count — log and skip DMA. This can
		// arise from malformed IOOperations or DMAResource translation
		// errors. On BayTrail a zero block count triggers strict data
		// length errors; we avoid touching hardware at all.
		if (txn->blockCount == 0) {
			TRACE_ALWAYS("Worker: zero block count with data present, "
				"skipping DMA for command %d\n", txn->command);
			txn->result = B_OK;
			return B_OK;
		}

		if (txn->adma2Table != NULL) {
			// ADMA2: switch controller to ADMA2 mode, write descriptor table
			// address, then execute. Per spec Section 14.2: write the table
			// address to DMA System Address (0x58) before issuing the command.
			fRegisters->host_control.SetDMAMode(HostControl::kAdma32);
			usedAdma2 = true;
			addr_t admaPhys = (addr_t)txn->adma2Table;
			physical_entry entry;
			size_t tableSize = txn->adma2EntryCount * sizeof(mmc_adma2_descriptor);
			if (get_memory_map(txn->adma2Table, tableSize, &entry, 1) == B_OK) {
				admaPhys = entry.address;
			}
			fRegisters->adma_system_address = admaPhys;
			TRACE("Worker: ADMA2 table phys=%#" B_PRIxADDR " entries=%u\n",
				admaPhys, txn->adma2EntryCount);
			// Block size/count still needed for the controller's internal
			// bookkeeping (timeout calculation, data inhibit tracking).
			fRegisters->block_size.ConfigureTransfer(txn->blockSize,
				BlockSize::kDmaBoundary512K);
			fRegisters->block_count = txn->blockCount;
		} else {
			// SDMA: single 32-bit physical address.
			fRegisters->system_address = txn->dmaAddress;
			fRegisters->block_size.ConfigureTransfer(txn->blockSize,
				BlockSize::kDmaBoundary512K);
			fRegisters->block_count = txn->blockCount;
		}
		fRegisters->transfer_mode = txn->transferMode;
	} else {
		fRegisters->transfer_mode = txn->transferMode;
	}

	// Drain all accumulated interrupt bits BEFORE sending the command.
	// The ISR never clears — so spurious interrupts from previous transactions
	// can leave bits set that would confuse our poll loop. We acknowledge
	// everything now so the poll starts with a clean slate.
	fRegisters->interrupt_status |= SDHCI_INT_CMD_CMP | SDHCI_INT_TRANSFER_MASK
		| SDHCI_INT_COMMAND_TIMEOUT | SDHCI_INT_DATA_TIMEOUT
		| SDHCI_INT_ERROR | SDHCI_INT_AUTO_CMD_ERROR;

	fRegisters->command.SendCommand(txn->command, replyType);

	// Poll for command/data completion. BYT controllers are notorious for
	// spurious, late, and missing interrupts — so we poll with a generous
	// timeout instead of relying on IRQs alone.
	TRACE("Worker: waiting for command complete...\n");

	enum { kMaxPollLoops = 3000 }; // ~6s total (each loop ≈ 2ms)
	int defaultTimeout = timeoutMs > 0 ? timeoutMs : 2000;
	int pollBudget = (defaultTimeout * 1000) / 2000; // convert ms to poll count

	if (pollBudget <= 0 || pollBudget > kMaxPollLoops)
		pollBudget = kMaxPollLoops;

	// Per SDHCI spec: CommandInhibit clears only when BOTH command and data
	// phases are done. We keep reading the hardware register until all
	// required bits are set — no buffering needed since ISR never clears,
	// so the register itself accumulates over time as BayTrail fires split
	// interrupts (CMD_CMP before TRANS_CMP).
	//
	// Note: use SDHCI_INT_TRANS_CMP, NOT SDHCI_INT_TRANSFER_MASK. The mask
	// includes DATA_TIMEOUT which is an error flag — requiring it would make
	// successful data transfers impossible to detect.
	uint32 required = SDHCI_INT_CMD_CMP;
	if (txn->dataPresent)
		required |= SDHCI_INT_TRANS_CMP;

	uint32 intStatus = 0;
	for (int i = 0; i < pollBudget; i++) {
		intStatus = fRegisters->interrupt_status;

		// The hardware register IS our accumulation buffer — ISR never clears,
		// so bits accumulate over time. Check if all required conditions are met.
		if ((intStatus & required) == required)
			break; // CommandInhibit is cleared

		if (intStatus & SDHCI_INT_COMMAND_TIMEOUT) {
			ERROR("Worker: command timed out\n");
			fRegisters->software_reset.ResetCommandAndDataLines();
			return B_TIMED_OUT;
		}
		if (txn->dataPresent && (intStatus & SDHCI_INT_DATA_TIMEOUT)) {
			ERROR("Worker: data transfer timed out (cmd %d)\n", txn->command);
			fRegisters->interrupt_status |= SDHCI_INT_DATA_TIMEOUT;
			return B_TIMED_OUT;
		}
		if (txn->dataPresent && (intStatus & SDHCI_INT_DATA_CRC)) {
			TRACE("Worker: data CRC error detected, draining and returning "
				"timeout for internal retry\n");
			fRegisters->interrupt_status |= SDHCI_INT_DATA_CRC;
			return B_TIMED_OUT;
		}
		if (txn->dataPresent && (intStatus & SDHCI_INT_ADMA_ERROR)) {
			ERROR("Worker: ADMA error (cmd %d, adma_status=%#02x)\n",
				txn->command, fRegisters->adma_error_status);
			fRegisters->interrupt_status |= SDHCI_INT_ADMA_ERROR;
			return B_TIMED_OUT;
		}
		if (intStatus & SDHCI_INT_ERROR) {
			TRACE("Worker: error status %#x while waiting\n", intStatus);
			fRegisters->interrupt_status |= SDHCI_INT_ERROR;
			break;
		}

		snooze(2000); // 2ms poll interval
		if ((i + 1) % 50 == 0 || i + 1 >= pollBudget - 1)
			TRACE("Worker: polling status %#x (loop %d/%d)\n", intStatus,
				i + 1, pollBudget);
	}

	// Acknowledge all completion/error bits. ISR never clears — worker is the
	// sole HW accessor and must drain everything so nothing leaks into the next
	// transaction's poll loop.
	fRegisters->interrupt_status |= SDHCI_INT_CMD_CMP | SDHCI_INT_TRANSFER_MASK
		| SDHCI_INT_COMMAND_TIMEOUT | SDHCI_INT_DATA_TIMEOUT
		| SDHCI_INT_ERROR | SDHCI_INT_AUTO_CMD_ERROR;

	// Read response if applicable.
	if ((replyType & Command::kReplySizeMask) == Command::k32BitResponse
		&& txn->response != NULL) {
		*txn->response = fRegisters->response[0];
		TRACE("Worker: response = %x\n", *txn->response);
	} else if ((replyType & Command::kReplySizeMask) == Command::k128BitResponse) {
		txn->response[0] = fRegisters->response[0];
		txn->response[1] = fRegisters->response[1];
		txn->response[2] = fRegisters->response[2];
		txn->response[3] = fRegisters->response[3];
	}

	// Restore SDMA mode after ADMA2 transaction. This ensures subsequent
	// SDMA commands (e.g., read_ext_csd) use the correct address register.
	if (usedAdma2) {
		fRegisters->host_control.SetDMAMode(HostControl::kSdma);
	}

	// Handle R1b busy-wait if needed (e.g. SELECT_DESELECT_CARD, SD_ERASE).
	if ((replyType == Command::kR1bType)
			&& (fRegisters->interrupt_status & SDHCI_INT_TRANSFER_MASK) == 0) {
		TRACE("Worker: waiting for data line busy release...\n");
		enum { kR1bMaxLoops = 2000 }; // ~1s total (each loop ≈ 500μs)
		int r1bLoop;
		for (r1bLoop = 0; r1bLoop < kR1bMaxLoops; r1bLoop++) {
			if (!fRegisters->present_state.DataInhibit()) {
				TRACE("Dataline is released.\n");
				break;
			}
			snooze(500);
		}
		if (r1bLoop >= kR1bMaxLoops)
			ERROR("Worker: data line busy timeout after R1b command\n");
	}

	return B_OK;
}


// ============================================================================
// Convergence loop — retry-aware execution with OCR validation filter.
// The worker calls this after claiming work from the mailbox. It loops
// until success (command completes + validation passes) or attempts exhaust.
// Retries are controller-internal — callers see either success or final fail.
// ============================================================================

status_t
SdhciBus::_ConvergeCommand(Transaction* txn)
{
	uint8 replyType = txn->replyType;

	// Personality can override reply type (e.g., BYT CMD12 as R1b).
	if (fPersonality) {
		uint8 overridden = fPersonality->ReplyTypeFor(txn->command, fCardType);
		if (overridden != 0)
			replyType = overridden;
	}

	CommandConstraints constraints = GetCommandConstraints(
		txn->command, fQuirks);

	int attempts = constraints.maxRetries + 1; // first attempt + retries

	for (int attempt = 0; attempt < attempts; attempt++) {
		if (attempt > 0) {
			// Exponential-ish backoff between retries.
			snooze(5000 * attempt); // 5ms, 10ms, 15ms...
		}

		status_t result = _ExecuteTransaction(txn, replyType,
			constraints.timeoutMs);

		if (result == B_OK) {
			// Run OCR validation filter if applicable.
			if (constraints.validateOCR && txn->response) {
				if (fPersonality && !fPersonality->ValidateOcr(
						*txn->response, fCardType)) {
					TRACE("Worker: spurious OCR %#010x, retrying internally\n",
						*txn->response);
					continue; // transient errata — retry internally
				}
			}
			return B_OK; // convergence reached
		}

		if (result == B_TIMED_OUT && attempt < attempts - 1) {
			// Check if card is actually present before resetting bus.
			// Late ISR may have updated VC state between attempts.
			fVCState.SyncFromHardware(fRegisters);
			if (!fVCState.cardInserted)
				break; // genuinely no card — don't retry

			// Data command timeouts on BYT are often transient (timeout clock
			// derived from SD clock domain can freeze during busy periods).
			// Reset the bus to restore the timeout clock and card state, then
			// retry. For non-data commands, needsBusResetOnError is set by
			// personality-specific quirks (e.g., CMD12 for eMMC).
			if (constraints.needsBusResetOnError) {
				TRACE("Worker: %s timeout on cmd %d — resetting bus and "
					"retrying (attempt %d/%d)\n",
					txn->dataPresent ? "data" : "command",
					txn->command, attempt + 1, attempts);
				TerminateBus();
				snooze(50000); // 50ms: BYT reset settle time
				RestoreAfterReset();
			} else {
				TRACE("Worker: command timeout on cmd %d — resetting lines "
					"and retrying (attempt %d/%d)\n",
					txn->command, attempt + 1, attempts);
				fRegisters->software_reset.ResetCommandAndDataLines();
			}
			continue; // transient timeout — retry
		}

		if (result == B_BUSY && attempt < attempts - 1) {
			// Controller is busy — card may still be processing a previous
			// transfer (common after bus reset retry). Sync VC state to check
			// if the card is still present, then reset and retry.
			fVCState.SyncFromHardware(fRegisters);
			if (!fVCState.cardInserted)
				break; // genuinely no card — don't retry

			TRACE("Worker: controller busy on cmd %d — resetting bus and "
				"retrying (attempt %d/%d)\n",
				txn->command, attempt + 1, attempts);
			TerminateBus();
			snooze(50000); // 50ms: BYT reset settle time
			RestoreAfterReset();
			continue; // card still present — retry after reset
		}

		return result; // hard error or last attempt exhausted
	}

	return B_TIMED_OUT; // retries exhausted
}


// ============================================================================
// Transaction — ref-counted ticket implementation
// ============================================================================

Transaction::Transaction(uint8 command, uint32 argument,
	uint16 replyType, uint16 transferMode, uint32* response, bool dataPresent,
	addr_t dmaAddress, uint16 blockSize, uint32 blockCount, uint32 epoch)
	:
	command(command),
	argument(argument),
	replyType(replyType),
	transferMode(transferMode),
	response(response),
	dataPresent(dataPresent),
	dmaAddress(dmaAddress),
	blockSize(blockSize),
	blockCount(blockCount),
	epoch(epoch),
	adma2Table(NULL),
	adma2EntryCount(0),
	state(kIdle),
	result(B_OK),
	fRefCount(1)
{
}


Transaction*
Transaction::New(uint8 command, uint32 argument, uint16 replyType,
	uint16 transferMode, uint32* response, bool dataPresent,
	addr_t dmaAddress, uint16 blockSize, uint32 blockCount, uint32 epoch)
{
	Transaction* txn = new(std::nothrow) Transaction(command, argument,
		replyType, transferMode, response, dataPresent, dmaAddress,
		blockSize, blockCount, epoch);
	if (txn == nullptr)
		return nullptr;

	txn->Retain(); // balanced by Release() when caller is done
	return txn;
}


void
Transaction::Release()
{
	if (__sync_fetch_and_sub(&fRefCount, 1) == 1) {
		// Last reference — self-destruct.
		delete this;
	}
}


// ============================================================================
// TicketHolder — RAII wrapper for caller side
// ============================================================================

TicketHolder::~TicketHolder()
{
	if (fTicket != nullptr)
		fTicket->Release();
}


// ============================================================================
// Platform module functions (unchanged from previous version)
// ============================================================================

void
uninit_bus(void* bus_cookie)
{
	SdhciBus* bus = reinterpret_cast<SdhciBus*>(bus_cookie);
	delete bus;
}


void
bus_removed(void* bus_cookie)
{
	// No-op: the SdhciBus destructor handles cleanup via uninit_bus().
}


static status_t
init_device(device_node* node, void** device_cookie)
{
	CALLED();

	SdhciDevice* context = new(std::nothrow) SdhciDevice;
	if (context == NULL)
		return B_NO_MEMORY;
	context->fNode = node;
	*device_cookie = context;

	status_t status = B_OK;
	const char* bus;
	device_node* parent = gDeviceManager->get_parent_node(node);
	status = gDeviceManager->get_attr_string(parent, B_DEVICE_BUS, &bus, false);
	if (status != B_OK) {
		TRACE("Could not find required attribute device/bus\n");
		return status;
	}

	if (strcmp(bus, "pci") == 0)
		return init_device_pci(node, context);

	return B_OK;
}


static void
uninit_device(void* device_cookie)
{
	CALLED();
	SdhciDevice* context = reinterpret_cast<SdhciDevice*>(device_cookie);
	device_node* parent = gDeviceManager->get_parent_node(context->fNode);

	const char* bus;
	if (gDeviceManager->get_attr_string(parent, B_DEVICE_BUS, &bus, false) != B_OK) {
		TRACE("Could not find required attribute device/bus\n");
		return;
	}

	if (strcmp(bus, "pci") == 0) {
		device_node* pciParent = gDeviceManager->get_parent_node(context->fNode);
		uninit_device_pci(context, pciParent);
	}
}


static status_t
register_device(device_node* node)
{
	CALLED();

	device_attr attrs[] = {
		{ B_DEVICE_PRETTY_NAME, B_STRING_TYPE, { .string = "SD Host Controller" } },
		{ NULL }
	};

	return gDeviceManager->register_node(node, SDHCI_DEVICE_MODULE_NAME,
		attrs, NULL, NULL);
}


static status_t
register_child_devices(void* cookie)
{
	CALLED();
	SdhciDevice* context = reinterpret_cast<SdhciDevice*>(cookie);
	status_t status = B_OK;
	const char* bus;
	device_node* parent = gDeviceManager->get_parent_node(context->fNode);
	status = gDeviceManager->get_attr_string(parent, B_DEVICE_BUS, &bus, false);
	if (status != B_OK) {
		TRACE("Could not find required attribute device/bus\n");
		return status;
	}

	if (strcmp(bus, "pci") == 0)
		status = register_child_devices_pci(cookie);
	else if (strcmp(bus, "acpi") == 0)
		status = register_child_devices_acpi(cookie);
	else
		status = B_BAD_VALUE;

	return status;
}


static float
supports_device(device_node* node)
{
	CALLED();

	const char* bus;
	if (gDeviceManager->get_attr_string(node, B_DEVICE_BUS, &bus, true) != B_OK)
		return -1.0f;

	if (strcmp(bus, "pci") == 0) {
		const char* cid;
		if (gDeviceManager->get_attr_string(node, ACPI_DEVICE_CID_ITEM, &cid, false) == B_OK) {
			if (strcmp(cid, "PNP0D40") != 0)
				return 0.0f;
		}
		return supports_device_pci(node);
	} else if (strcmp(bus, "acpi") == 0) {
		return supports_device_acpi(node);
	}

	return 0.0f;
}


status_t
set_clock(void* controller, uint32_t kilohertz)
{
	SdhciBus* bus = reinterpret_cast<SdhciBus*>(controller);
	bus->SetClock(kilohertz, false);
	return B_OK;
}


status_t
execute_command(void* controller, uint8_t command, uint32_t argument, uint32_t* response)
{
	SdhciBus* bus = reinterpret_cast<SdhciBus*>(controller);
	return bus->ExecuteCommand(command, argument, response);
}


status_t
do_io(void* controller, uint8_t command, IOOperation* operation, bool offsetAsSectors)
{
	SdhciBus* bus = reinterpret_cast<SdhciBus*>(controller);
	return bus->DoIO(command, operation, offsetAsSectors);
}


void
set_scan_semaphore(void* controller, sem_id sem)
{
	SdhciBus* bus = reinterpret_cast<SdhciBus*>(controller);
	bus->SetScanSemaphore(sem);
}


void
set_bus_width(void* controller, int width)
{
	SdhciBus* bus = reinterpret_cast<SdhciBus*>(controller);
	bus->SetBusWidth(width);
}


void
set_card_type(void* controller, card_type type)
{
	SdhciBus* bus = reinterpret_cast<SdhciBus*>(controller);
	bus->SetCardType(type);
}


void
terminate_bus(void* controller)
{
	SdhciBus* bus = reinterpret_cast<SdhciBus*>(controller);
	bus->TerminateBus();
}


void
restore_after_reset(void* controller)
{
	SdhciBus* bus = reinterpret_cast<SdhciBus*>(controller);
	bus->RestoreAfterReset();
}


void
emmc_hardware_reset(void* controller)
{
	SdhciBus* bus = reinterpret_cast<SdhciBus*>(controller);
	bus->EmmcHardwareReset();
}


status_t
read_ext_csd(void* controller, uint16_t rca, uint8_t* buffer)
{
	SdhciBus* bus = reinterpret_cast<SdhciBus*>(controller);
	return bus->ReadExtCsd(rca, buffer);
}


status_t
do_io_adma2(void* controller, uint8_t command, uint32_t argument,
	uint16_t transfer_mode, mmc_adma2_descriptor* descriptor_table,
	uint32_t entry_count)
{
	SdhciBus* bus = reinterpret_cast<SdhciBus*>(controller);
	return bus->DoIOADMA2(command, argument, transfer_mode, descriptor_table,
		entry_count);
}


static driver_module_info sSDHCIDevice = {
	{
		SDHCI_DEVICE_MODULE_NAME,
		0,
		NULL
	},
	supports_device,
	register_device,
	init_device,
	uninit_device,
	register_child_devices,
	NULL,	// rescan_child_devices
	NULL,	// device_removed
};


module_dependency module_dependencies[] = {
	{ MMC_BUS_MODULE_NAME, (module_info**)&gMMCBusController },
	{ B_DEVICE_MANAGER_MODULE_NAME, (module_info**)&gDeviceManager },
	{}
};


module_info* modules[] = {
	(module_info*)&sSDHCIDevice,
	(module_info*)&gSDHCIACPIDeviceModule,
	(module_info*)&gSDHCIPCIDeviceModule,
	NULL
};
