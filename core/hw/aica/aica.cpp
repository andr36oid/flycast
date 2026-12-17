#include "aica.h"
#include "aica_if.h"
#include "aica_mem.h"
#include "sgc_if.h"
#include "hw/holly/holly_intc.h"
#include "hw/holly/sb.h"
#include "hw/sh4/sh4_sched.h"
#include "hw/arm7/arm7.h"
#include "hw/arm7/arm_mem.h"
#if defined(FLYCAST_A35_AICA_PROBE) || defined(FLYCAST_A35_AICA_BATCHED)
#include <android/log.h>
#endif
#ifdef FLYCAST_A35_AICA_BATCHED
#ifdef FLYCAST_A35_AICA_DEFERRED
#include "aica_command_queue.h"
#else
#include "aica_batch.h"
#endif
#include "cfg/option.h"
#include "cfg/game_defaults.h"
#include "hw/gdrom/gdromv3.h"
#include <memory>
#endif
#ifdef FLYCAST_A35_AICA_WORKER
#include "oslib/oslib.h"
#include <exception>
#include <memory>
#endif

namespace aica
{

#define SH4_IRQ_BIT (1 << (holly_SPU_IRQ & 31))

#ifdef FLYCAST_A35_AICA_BATCHED
static constexpr u32 Sh4SoftwareIrq = 1u << 5;
#ifdef FLYCAST_A35_AICA_DEFERRED
enum class WorkerMode { SynchronousWrites, DeferredWrites, DeferredNoVblank, DeferredSpin };
static std::unique_ptr<AicaCommandQueue> aicaBatch;
static WorkerMode workerMode;
static bool workerConfigured;
static bool workerEnabled;
static int workerTickBatch;
// aica.Worker 2 (auto): the worker for every game, checked every 2 s of sound: when the emulation thread waited
// for it more than half as long as it worked, it doesn't pay and the game goes on without it (same samples either
// way, the switch is exact).
static bool workerAuto;
static u64 autoWindowSamples;
static u64 autoWindowWaitNs;
static u64 autoWindowBusyNs;
static u64 autoOffAtSample;	// host tests: switch off here (FLYCAST_LR_AICA_OFF_AT)
#else
static std::unique_ptr<AicaBatch> aicaBatch;
#endif
static thread_local bool onBatchWorker;
static std::atomic_bool batchIrqRequested;
static bool batchDisabledForIrq;
static bool batchHasWork;
static u64 batchIrqFallbacks;
static u64 synchronousSamples;
static u64 batchJoins[static_cast<unsigned>(SyncPoint::Count)];
static bool joinBatch();
#ifdef FLYCAST_A35_AICA_DEFERRED
// aica.TickBatch > 1: the SH4 scheduler ticks once per N samples and the
// sample index of each deferred write comes from the guest cycle clock.
static bool sampleClockValid;
static u64 sampleClockCycle;
static void catchUpSamples();
static bool prepareSampleAccess();
#endif
#endif

#ifdef FLYCAST_A35_AICA_PROBE
static u64 syncPoints[static_cast<unsigned>(SyncPoint::Count)];
static u64 aicaTicks;
static u64 aicaIrqRaises;
static u64 aicaIrqEnabled;
static u64 writesOnDistinctTicks;
static u64 lastWriteTick;
static u64 boundariesOnDistinctTicks;
static u64 lastBoundaryTick;
#endif

#if defined(FLYCAST_A35_AICA_PROBE) || defined(FLYCAST_A35_AICA_BATCHED)
void syncPoint(SyncPoint point)
{
#ifdef FLYCAST_A35_AICA_BATCHED
#ifdef FLYCAST_A35_AICA_DEFERRED
	if (point == SyncPoint::Vblank && workerMode >= WorkerMode::DeferredNoVblank)
		return;
#endif
	if (batchHasWork
#ifdef FLYCAST_A35_AICA_DEFERRED
			|| prepareSampleAccess()
#endif
			)
	{
		if (joinBatch())
			++batchJoins[static_cast<unsigned>(point)];
	}
#endif
#ifdef FLYCAST_A35_AICA_PROBE
	++syncPoints[static_cast<unsigned>(point)];
	if (aicaTicks != lastBoundaryTick)
	{
		++boundariesOnDistinctTicks;
		lastBoundaryTick = aicaTicks;
	}
	if (point == SyncPoint::RamWrite && aicaTicks != lastWriteTick)
	{
		++writesOnDistinctTicks;
		lastWriteTick = aicaTicks;
	}
#endif
}

#ifdef FLYCAST_A35_AICA_DEFERRED
bool deferWrite(u32 address, u32 value, u32 width, SyncPoint point)
{
	if (workerMode < WorkerMode::DeferredWrites || (!batchHasWork && !prepareSampleAccess()))
		return false;
	// MCIEB, MCIPD and MCIRE drive the SH4 interrupt line. Apply them on the
	// SH4 thread so raise, ack and enable happen at the emulated time of the
	// write instead of whenever the worker gets to them.
	const u32 reg = address & 0x7FFF;
	if (point == SyncPoint::RegisterWrite && reg < MCIRE_addr + 4 && reg + width > MCIEB_addr)
		return false;
	catchUpSamples();
	aicaBatch->write(point == SyncPoint::RegisterWrite ? AicaCommandQueue::Write::Register : AicaCommandQueue::Write::Ram,
			address, value, width);
	return true;
}
#endif

void logSyncPoints()
{
#ifdef FLYCAST_A35_AICA_PROBE
	const auto count = [](SyncPoint point) { return static_cast<unsigned long long>(syncPoints[static_cast<unsigned>(point)]); };
	__android_log_print(ANDROID_LOG_INFO, "FlycastAica",
			"reg_read=%llu reg_write=%llu ram_read=%llu ram_write=%llu dma=%llu vblank=%llu ticks=%llu irq_raise=%llu irq_enabled_ticks=%llu write_tick=%llu boundary_tick=%llu irq_mask=%u",
			count(SyncPoint::RegisterRead), count(SyncPoint::RegisterWrite), count(SyncPoint::RamRead),
			count(SyncPoint::RamWrite), count(SyncPoint::Dma), count(SyncPoint::Vblank),
			(unsigned long long)aicaTicks, (unsigned long long)aicaIrqRaises, (unsigned long long)aicaIrqEnabled,
			(unsigned long long)writesOnDistinctTicks, (unsigned long long)boundariesOnDistinctTicks, MCIEB->full);
#endif
#ifdef FLYCAST_A35_AICA_BATCHED
	if (aicaBatch != nullptr)
	{
		const auto count = [](SyncPoint point) { return static_cast<unsigned long long>(batchJoins[static_cast<unsigned>(point)]); };
#ifdef FLYCAST_A35_AICA_DEFERRED
		__android_log_print(ANDROID_LOG_INFO, "FlycastAicaBatch",
				"samples=%llu batches=%llu joins=%llu waits=%llu sleeps=%llu direct=%llu irq_fallbacks=%llu read_joins=%llu reg_read_joins=%llu write_joins=%llu reg_write_joins=%llu dma_joins=%llu vblank_joins=%llu writes=%llu wait_ns=%llu work_ns=%llu wake_ns=%llu wakes=%llu pending=%llu emu_nice=%d worker_nice=%d local_samples=%llu local_batches=%llu",
				(unsigned long long)(aicaBatch->sampleCount() - aicaBatch->localSamples), (unsigned long long)aicaBatch->publishedRanges,
				(unsigned long long)aicaBatch->joinsWithWork, (unsigned long long)aicaBatch->blockedJoins,
				(unsigned long long)aicaBatch->sleptJoins,
				(unsigned long long)(synchronousSamples + aicaBatch->localSamples), (unsigned long long)batchIrqFallbacks,
				count(SyncPoint::RamRead), count(SyncPoint::RegisterRead), count(SyncPoint::RamWrite),
				count(SyncPoint::RegisterWrite), count(SyncPoint::Dma), count(SyncPoint::Vblank),
				(unsigned long long)aicaBatch->postedWrites, (unsigned long long)aicaBatch->joinWaitNs,
				(unsigned long long)aicaBatch->workerOverlapNs(), (unsigned long long)aicaBatch->parkedWakeNs(),
				(unsigned long long)aicaBatch->parkedWakes(), (unsigned long long)aicaBatch->backlog(),
				aicaBatch->producerNice, aicaBatch->workerNice(),
				(unsigned long long)aicaBatch->localSamples, (unsigned long long)aicaBatch->localBatches);
#else
		__android_log_print(ANDROID_LOG_INFO, "FlycastAicaBatch",
				"samples=%llu batches=%llu joins=%llu waits=%llu direct=%llu irq_fallbacks=%llu read_joins=%llu write_joins=%llu vblank_joins=%llu",
				(unsigned long long)aicaBatch->postedSamples, (unsigned long long)aicaBatch->postedBatches,
				(unsigned long long)aicaBatch->joinsWithWork, (unsigned long long)aicaBatch->blockedJoins,
				(unsigned long long)synchronousSamples, (unsigned long long)batchIrqFallbacks,
				count(SyncPoint::RamRead), count(SyncPoint::RamWrite), count(SyncPoint::Vblank));
#endif
	}
#endif
}
#endif

std::deque<u8> midiSendBuffer;

//Interrupts
//arm side
static u32 GetL(u32 which)
{
	if (which > 7)
		which = 7; //higher bits share bit 7

	u32 bit = 1 << which;
	u32 rv = 0;

	if (CommonData->SCILV0 & bit)
		rv = 1;

	if (CommonData->SCILV1 & bit)
		rv |= 2;
	
	if (CommonData->SCILV2 & bit)
		rv |= 4;

	return rv;
}

static void update_arm_interrupts()
{
	u32 p_ints=SCIEB->full & SCIPD->full;

	u32 Lval=0;
	if (p_ints)
	{
		u32 bit_value=1;//first bit
		//scan all interrupts , lo to hi bit.I assume low bit ints have higher priority over others
		for (u32 i=0;i<11;i++)
		{
			if (p_ints & bit_value)
			{
				//for the first one , Set the L reg & exit
				Lval=GetL(i);
				break;
			}
			bit_value<<=1; //next bit
		}
	}

	arm::interruptChange(p_ints,Lval);
}

//sh4 side
static bool UpdateSh4Ints()
{
	u32 p_ints = MCIEB->full & MCIPD->full;
#ifdef FLYCAST_A35_AICA_BATCHED
	if (onBatchWorker)
	{
		if (p_ints != 0 || (MCIEB->full & ~Sh4SoftwareIrq) != 0)
			batchIrqRequested.store(true, std::memory_order_release);
		return p_ints != 0;
	}
#endif
	if (p_ints)
	{
		if ((SB_ISTEXT & SH4_IRQ_BIT) == 0)
		{
#ifdef FLYCAST_A35_AICA_PROBE
			++aicaIrqRaises;
#endif
			// if no interrupt is already pending then raise one
			asic_RaiseInterrupt(holly_SPU_IRQ);
		}
		return true;
	}
	else
	{
		if ((SB_ISTEXT & SH4_IRQ_BIT) != 0)
			asic_CancelInterrupt(holly_SPU_IRQ);
		return false;
	}
}

#if defined(FLYCAST_A35_AICA_BATCHED) && defined(FLYCAST_A35_AICA_DEFERRED)
static bool joinBatch();
static void checkWorkerPayoff()
{
	const u64 samples = aicaBatch->sampleCount();
	bool off = autoOffAtSample != 0 && samples >= autoOffAtSample;
	u64 wait = 0, busy = 0;
	if (!off)
	{
		if (samples - autoWindowSamples < 2 * 44100)
			return;
		wait = aicaBatch->joinWaitNs - autoWindowWaitNs;
		busy = aicaBatch->busyNs() - autoWindowBusyNs;
		autoWindowSamples = samples;
		autoWindowWaitNs = aicaBatch->joinWaitNs;
		autoWindowBusyNs = aicaBatch->busyNs();
		off = wait * 2 > busy;
	}
	if (!off)
		return;
	joinBatch();
	workerEnabled = false;
	NOTICE_LOG(AICA, "Sound worker off for this game: the emulation thread waited %llu us for %llu us of its work",
			(unsigned long long)(wait / 1000), (unsigned long long)(busy / 1000));
}
#endif

#ifdef FLYCAST_A35_AICA_BATCHED
// Return true only if this boundary actually consulted the worker queue's join.
static bool joinBatch()
{
	if (!batchHasWork)
		return false;
#ifdef FLYCAST_A35_AICA_DEFERRED
	catchUpSamples();
#endif
	batchHasWork = false;
#ifdef FLYCAST_A35_AICA_DEFERRED
	// Even when executing here, queued samples must leave CDDA reads
	// pending and deliver SH4 interrupts at the same boundary.
	onBatchWorker = true;
	const bool local = aicaBatch->finishLocally();
	onBatchWorker = false;
#else
	const bool local = false;
#endif
	if (!local)
		aicaBatch->join();
	if (batchIrqRequested.load(std::memory_order_acquire))
	{
		batchIrqRequested.store(false, std::memory_order_relaxed);
		// Keep interrupt delivery synchronous once the game produces an SH4 IRQ.
		batchDisabledForIrq = true;
		++batchIrqFallbacks;
		UpdateSh4Ints();
	}
	return !local;
}
#endif

AicaTimer timers[3];
int aica_schid = -1;
constexpr int AICA_TICK = 4535;		// 44.1 KHz

#if defined(FLYCAST_A35_AICA_BATCHED) && defined(FLYCAST_A35_AICA_DEFERRED)
static bool prepareSampleAccess()
{
	if (!sampleClockValid)
		return false;
	batchHasWork = true;
	return true;
}

static void catchUpSamples()
{
	if (!sampleClockValid)
		return;
	const u64 now = sh4_sched_now64();
	u64 n = (now - sampleClockCycle) / AICA_TICK;
	if (now < sampleClockCycle || n > 4096)
	{
		// Clock jump (state load, reset): restart the sample clock here.
		sampleClockCycle = now;
		return;
	}
	if (n == 0)
		return;
	sampleClockCycle += n * AICA_TICK;
	aicaBatch->advanceTo(aicaBatch->sampleCount() + n);
}
#endif

#ifdef FLYCAST_A35_AICA_WORKER
class AicaWorker
{
public:
	AicaWorker() : worker([this] {
		ThreadName name("Flycast-aica");
		for (;;)
		{
			workReady.Wait();
			if (stopping)
				return;
			try {
				arm::run(1);
			} catch (...) {
				failure = std::current_exception();
			}
			workDone.Set();
		}
	}) {}

	~AicaWorker()
	{
		stopping = true;
		workReady.Set();
		worker.join();
	}

	void runSample()
	{
		failure = nullptr;
		workReady.Set();
		// The next SH4 interrupt check observes the ARM7 and AICA changes.
		workDone.Wait();
		if (failure)
			std::rethrow_exception(failure);
	}

private:
	cResetEvent workReady;
	cResetEvent workDone;
	bool stopping = false;
	std::exception_ptr failure;
	std::thread worker;
};

static std::unique_ptr<AicaWorker> aicaWorker;
#endif

static int AicaUpdate(int tag, int cycles, int jitter, void *arg)
{
#ifdef FLYCAST_A35_AICA_PROBE
	++aicaTicks;
	aicaIrqEnabled += MCIEB->full != 0;
#endif
#ifdef FLYCAST_A35_AICA_BATCHED
	if (batchHasWork && batchIrqRequested.load(std::memory_order_acquire))
		joinBatch();
	if (!batchHasWork && (MCIEB->full & ~Sh4SoftwareIrq) != 0)
		batchDisabledForIrq = true;
	// CDDA sector reads and rollback remain on the emulation thread.
#ifdef FLYCAST_A35_AICA_DEFERRED
	if (!workerConfigured && aicaBatch != nullptr)
	{
		// -1 was the default up to 3306 (Dead or Alive 2 only). No menu ever offered it, and Flycast writes every
		// option to emu.cfg when any setting changes, so a saved -1 is that old default, not a choice: follow
		// today's default (auto) instead.
		int policy = config::AicaWorker;
		if (policy < 0)
			policy = 2;
		workerEnabled = policy != 0;
		workerAuto = policy == 2;
		autoWindowSamples = aicaBatch->sampleCount();
		autoWindowWaitNs = aicaBatch->joinWaitNs;
		autoWindowBusyNs = aicaBatch->busyNs();
		autoOffAtSample = 0;
#if defined(LIBRETRO) && defined(NO_REND)
		if (const char *at = getenv("FLYCAST_LR_AICA_OFF_AT"))
			autoOffAtSample = autoWindowSamples + strtoull(at, nullptr, 10);
#endif
		workerMode = static_cast<WorkerMode>(std::clamp<int>(config::AicaWorkerMode, 0, 3));
		workerTickBatch = std::clamp<int>(config::AicaTickBatch, 1, 44);
		aicaBatch->configure(workerMode == WorkerMode::DeferredSpin ? 80 : 0, config::AicaFastJoin);
		workerConfigured = true;
	}
#else
	const bool workerEnabled = settings.content.gameId == "RDC-0140";
#endif
#ifdef FLYCAST_A35_AICA_DEFERRED
	if (workerAuto && workerEnabled && aicaBatch != nullptr)
		checkWorkerPayoff();
#endif
	if (aicaBatch != nullptr && workerEnabled && !batchDisabledForIrq && !config::GGPOEnable && !config::VmuSound
			&& cdda.status != cdda_t::Playing)
	{
		batchHasWork = true;
#ifdef FLYCAST_A35_AICA_DEFERRED
		if (workerTickBatch > 1 && workerMode >= WorkerMode::DeferredWrites)
		{
			if (!sampleClockValid)
			{
				// This tick completes one sample, as in per-sample mode.
				sampleClockCycle = sh4_sched_now64() - AICA_TICK;
				sampleClockValid = true;
			}
			catchUpSamples();
			// The scheduler subtracts the callback's lateness from this.
			return AICA_TICK * workerTickBatch;
		}
		sampleClockValid = false;
#endif
		aicaBatch->addSample();
		return AICA_TICK;
	}
	joinBatch();
#ifdef FLYCAST_A35_AICA_DEFERRED
	sampleClockValid = false;
#endif
	++synchronousSamples;
#endif
#ifdef FLYCAST_A35_AICA_WORKER
	aicaWorker->runSample();
#else
	arm::run(1);
#endif

	return AICA_TICK;
}

//Mainloop

void timeStep()
{
	for (auto& timer : timers)
		timer.StepTimer(1);

	SCIPD->SAMPLE_DONE = 1;
	MCIPD->SAMPLE_DONE = 1;

#ifdef FLYCAST_A35_AICA_BATCHED
	sgc::AICA_Sample(!onBatchWorker);
#else
	sgc::AICA_Sample();
#endif

	//Make sure sh4/arm interrupt system is up to date
	update_arm_interrupts();
	UpdateSh4Ints();	
}

static void AicaInternalDMA()
{
	if (!CommonData->DEXE)
		return;

	// Start dma
	DEBUG_LOG(AICA, "AICA internal DMA: DGATE %d DDIR %d DLG %x", CommonData->DGATE, CommonData->DDIR, CommonData->DLG);
	if (CommonData->DGATE)
	{
		// Clear memory/registers
		if (CommonData->DDIR)
		{
			// to wave mem
			u32 addr = ((CommonData->DMEA_hi << 16) | (CommonData->DMEA_lo << 2)) & ARAM_MASK;
			u32 len = std::min(CommonData->DLG, ARAM_SIZE - addr);
			memset(&aica_ram[addr], 0, len * 4);
		}
		else
		{
			// to regs
			u32 addr = CommonData->DRGA << 2;
			for (u32 i = 0; i < CommonData->DLG; i++, addr += 4)
				writeAicaReg(addr, (u32)0);
		}
	}
	else
	{
		// Data xfer
		u32 waddr = ((CommonData->DMEA_hi << 16) | (CommonData->DMEA_lo << 2)) & ARAM_MASK;
		u32 raddr = CommonData->DRGA << 2;
		u32 len = std::min(CommonData->DLG, ARAM_SIZE - waddr);
		if (CommonData->DDIR)
		{
			// reg to wave mem
			for (u32 i = 0; i < len; i++, waddr += 4, raddr += 4)
				*(u32*)&aica_ram[waddr] = readAicaReg<u32>(raddr);
		}
		else
		{
			// wave mem to regs
			for (u32 i = 0; i < len; i++, waddr += 4, raddr += 4)
				writeAicaReg(raddr, *(u32*)&aica_ram[waddr]);
		}
	}
	CommonData->DEXE = 0;
	MCIPD->DMA_END = 1;
	UpdateSh4Ints();
	SCIPD->DMA_END = 1;
	update_arm_interrupts();
}

//Memory i/o
template<typename T>
void writeTimerAndIntReg(u32 reg, T data)
{
	switch (reg)
	{
	case SCIEB_addr:
		SCIEB->full = data & 0x7ff;
		update_arm_interrupts();
		break;

	case SCIPD_addr:
		// other bits are read-only
		if (data & (1 << 5))
		{
			SCIPD->SCPU = 1;
			update_arm_interrupts();
		}
		break;

	case SCIRE_addr:
		SCIPD->full &= ~data;
		update_arm_interrupts();
		break;

	case MCIEB_addr:
		MCIEB->full = data & 0x7ff;
		if (UpdateSh4Ints())
			arm::avoidRaceCondition();
		break;

	case MCIPD_addr:
		// other bits are read-only
		if (data & (1 << 5))
		{
			MCIPD->SCPU = 1;
			if (UpdateSh4Ints())
				arm::avoidRaceCondition();
		}
		break;

	case MCIRE_addr:
		MCIPD->full &= ~data;
		UpdateSh4Ints();
		break;

	case TIMER_A:
		WriteMemArr(aica_reg, reg, data);
		timers[0].RegisterWrite();
		break;

	case TIMER_B:
		WriteMemArr(aica_reg, reg, data);
		timers[1].RegisterWrite();
		break;

	case TIMER_C:
		WriteMemArr(aica_reg, reg, data);
		timers[2].RegisterWrite();
		break;

	// DEXE, DDIR, DLG
	case 0x288C:
		WriteMemArr(aica_reg, reg, data);
		AicaInternalDMA();
		break;

	default:
		WriteMemArr(aica_reg, reg, data);
		break;
	}
}

template void writeTimerAndIntReg<>(u32 reg, u8 data);
template void writeTimerAndIntReg<>(u32 reg, u16 data);
template void writeTimerAndIntReg<>(u32 reg, u32 data);

void midiSend(u8 data)
{
	midiSendBuffer.push_back(data);
	SCIPD->MIDI_IN = 1;
	update_arm_interrupts();
	MCIPD->MIDI_IN = 1;
	UpdateSh4Ints();
}

void init()
{
	initMem();
	initRtc();

	sgc::init();
	if (aica_schid == -1)
		aica_schid = sh4_sched_register(0, &AicaUpdate);
	arm::init();
#ifdef FLYCAST_A35_AICA_BATCHED
#ifdef FLYCAST_A35_AICA_DEFERRED
	aicaBatch = std::make_unique<AicaCommandQueue>([](u32 samples) {
		onBatchWorker = true;
		arm::run(samples);
	}, [](AicaCommandQueue::Write kind, u32 address, u32 value, u32 width) {
		if (kind == AicaCommandQueue::Write::Register)
		{
			// A local batch may have advanced to this write's sample already.
			onBatchWorker = true;
			switch (width)
			{
			case 1: writeAicaReg(address, static_cast<u8>(value)); break;
			case 2: writeAicaReg(address, static_cast<u16>(value)); break;
			case 4: writeAicaReg(address, value); break;
			}
		}
		else
		{
			address &= ARAM_MASK;
			switch (width)
			{
			case 1: WriteMemArr(&aica_ram[0], address, static_cast<u8>(value)); break;
			case 2: WriteMemArr(&aica_ram[0], address, static_cast<u16>(value)); break;
			case 4: WriteMemArr(&aica_ram[0], address, value); break;
			}
		}
	});
#else
	aicaBatch = std::make_unique<AicaBatch>([](u32 samples) {
		onBatchWorker = true;
		arm::run(samples);
	});
#endif
#endif
#ifdef FLYCAST_A35_AICA_WORKER
	aicaWorker = std::make_unique<AicaWorker>();
#endif
}

void reset(bool hard)
{
#ifdef FLYCAST_A35_AICA_BATCHED
	joinBatch();
	batchDisabledForIrq = false;
#ifdef FLYCAST_A35_AICA_DEFERRED
	workerConfigured = false;
	sampleClockValid = false;
#endif
#endif
	if (hard)
	{
		initMem();
		sgc::term();
		sgc::init();
		sh4_sched_request(aica_schid, AICA_TICK);
	}
	for (std::size_t i = 0; i < std::size(timers); i++)
		timers[i].Init(aica_reg, i);
	resetRtc(hard);
	arm::reset();
}

void term()
{
#ifdef FLYCAST_A35_AICA_BATCHED
	joinBatch();
	aicaBatch.reset();
#endif
#ifdef FLYCAST_A35_AICA_WORKER
	aicaWorker.reset();
#endif
	arm::term();
	sgc::term();
	termMem();
	sh4_sched_unregister(aica_schid);
	aica_schid = -1;
}

} // namespace aica
