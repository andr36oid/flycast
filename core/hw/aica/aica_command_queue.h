#pragma once

#include "aica_batch.h"
#include "oslib/thread_affinity.h"

#include <algorithm>
#include <chrono>
#include <sys/resource.h>
#include <vector>

namespace aica
{

class AicaCommandQueue
{
public:
	enum class Write { Ram, Register };
	using ApplyWrite = void (*)(Write, u32, u32, u32);

	AicaCommandQueue(void (*runSamples)(u32), ApplyWrite apply)
		: worker([this, runSamples, apply] { consume(runSamples, apply); }) {}

	~AicaCommandQueue()
	{
		try { join(); } catch (...) { }
		stopping.store(true, std::memory_order_relaxed);
		published.fetch_add(1, std::memory_order_seq_cst);
		oslib::wakeCursor(published);
		worker.join();
	}

	void configure(u32 spinMicros, bool fastJoin = false)
	{
		spinNs.store(spinMicros * 1000, std::memory_order_relaxed);
		skipWake.store(fastJoin, std::memory_order_relaxed);
		producerNice = getpriority(PRIO_PROCESS, 0);
		requestedNice.store(producerNice, std::memory_order_relaxed);
		affinityRequested.store(config::A35ThreadAffinity, std::memory_order_relaxed);
	}

	void addSample()
	{
		++scheduled;
		if (scheduled - lastAdvance >= BatchSamples)
		{
			stageAdvance();
			publish();
		}
	}

	// Coarse scheduler ticks: account for every sample that has elapsed in
	// guest time. Publishes at the same batch size as addSample().
	void advanceTo(u64 sample)
	{
		if (sample <= scheduled)
			return;
		scheduled = sample;
		if (scheduled - lastAdvance >= BatchSamples)
		{
			stageAdvance();
			publish();
		}
	}

	void write(Write kind, u32 address, u32 value, u32 width)
	{
		stage({scheduled, kind == Write::Register ? Kind::Register : Kind::Ram, address, value, width});
		++postedWrites;
	}

	void join()
	{
		stageAdvance();
		publish();
		if (completed.load(std::memory_order_acquire) == tail && overflow.empty())
		{
			if (failure)
				std::rethrow_exception(failure);
			return;
		}
		const u64 started = now();
		const bool fastJoin = skipWake.load(std::memory_order_relaxed);
		waitingSince.store(started, std::memory_order_release);
		bool blocked = false;
		for (;;)
		{
			const u32 done = completed.load(std::memory_order_acquire);
			if (done == tail && overflow.empty())
				break;
			if (done != tail)
			{
				blocked = true;
				if (fastJoin && now() - started < JoinSpinNs)
				{
					cpuRelax();
					continue;
				}
				if (fastJoin)
				{
					joinParked.store(true, std::memory_order_relaxed);
					std::atomic_thread_fence(std::memory_order_seq_cst);
				}
				if (oslib::waitForCursor(completed, done))
					++sleptJoins;
				if (fastJoin)
					joinParked.store(false, std::memory_order_relaxed);
			}
			publish();
		}
		waitingSince.store(0, std::memory_order_release);
		if (blocked)
		{
			++blockedJoins;
			joinWaitNs += now() - started;
		}
		++joinsWithWork;
		if (failure)
			std::rethrow_exception(failure);
	}

	u64 sampleCount() const { return scheduled; }
	u64 backlog() const { return scheduled - finishedSamples.load(std::memory_order_relaxed); }
	int workerNice() const { return appliedNice.load(std::memory_order_relaxed); }
	u64 workerOverlapNs() const { return processingWhileWaiting.load(std::memory_order_relaxed); }
	u64 parkedWakeNs() const { return wakeDelay.load(std::memory_order_relaxed); }
	u64 parkedWakes() const { return wakeCount.load(std::memory_order_relaxed); }

	u64 publishedRanges = 0;
	u64 postedWrites = 0;
	u64 joinsWithWork = 0;
	u64 blockedJoins = 0;
	u64 sleptJoins = 0;
	u64 joinWaitNs = 0;
	int producerNice = 0;

private:
	enum class Kind { Advance, Ram, Register };
	struct Command
	{
		u64 sampleIndex;
		Kind kind;
		u32 address;
		u32 value;
		u32 width;
	};
	static constexpr u32 BatchSamples = 44;
	static constexpr u64 JoinSpinNs = 300000;

	static void cpuRelax()
	{
#ifdef __aarch64__
		asm volatile("yield");
#else
		std::atomic_signal_fence(std::memory_order_seq_cst);
#endif
	}

	static u64 now()
	{
		return std::chrono::duration_cast<std::chrono::nanoseconds>(
				std::chrono::steady_clock::now().time_since_epoch()).count();
	}

	void stageAdvance()
	{
		if (lastAdvance == scheduled)
			return;
		stage({scheduled, Kind::Advance, 0, 0, 0});
		lastAdvance = scheduled;
	}

	void stage(const Command& command)
	{
		if (tail - reusable == commands.size())
			reusable = completed.load(std::memory_order_acquire);
		if (tail - reusable == commands.size() || !overflow.empty())
		{
			// A large DMA or a descheduled worker can fill the ring. Keep
			// unpublished commands in order without waiting on the producer.
			overflow.push_back(command);
			return;
		}
		commands[tail++ % commands.size()] = command;
	}

	void publish()
	{
		if (!overflow.empty())
		{
			reusable = completed.load(std::memory_order_acquire);
			while (overflowRead < overflow.size() && tail - reusable < commands.size())
				commands[tail++ % commands.size()] = overflow[overflowRead++];
			if (overflowRead == overflow.size())
			{
				overflow.clear();
				overflowRead = 0;
			}
		}
		if (tail == lastPublished)
			return;
		lastPublished = tail;
		++publishedRanges;
		if (parked.load(std::memory_order_acquire))
		{
			u64 unset = 0;
			notifiedAt.compare_exchange_strong(unset, now(), std::memory_order_relaxed);
		}
		published.store(tail, std::memory_order_release);
		if (!skipWake.load(std::memory_order_relaxed))
			oslib::wakeCursor(published);
		else
		{
			std::atomic_thread_fence(std::memory_order_seq_cst);
			if (parked.load(std::memory_order_relaxed))
				oslib::wakeCursor(published);
		}
	}

	void waitForWork(u32 next)
	{
		const u32 spin = spinNs.load(std::memory_order_relaxed);
		if (spin != 0)
		{
			const u64 deadline = now() + spin;
			while (published.load(std::memory_order_acquire) == next && now() < deadline)
			{
#ifdef __aarch64__
				asm volatile("yield");
#else
				std::atomic_signal_fence(std::memory_order_seq_cst);
#endif
			}
			if (published.load(std::memory_order_acquire) != next)
				return;
		}
		notifiedAt.store(0, std::memory_order_relaxed);
		parked.store(true, std::memory_order_relaxed);
		// Pairs with the fence in publish(): either the producer sees parked
		// and wakes us, or the futex sees the new published value.
		std::atomic_thread_fence(std::memory_order_seq_cst);
		const bool slept = oslib::waitForCursor(published, next);
		parked.store(false, std::memory_order_release);
		const u64 notification = notifiedAt.load(std::memory_order_relaxed);
		if (slept && notification != 0)
		{
			wakeDelay.fetch_add(now() - notification, std::memory_order_relaxed);
			wakeCount.fetch_add(1, std::memory_order_relaxed);
		}
	}

	void consume(void (*runSamples)(u32), ApplyWrite apply)
	{
		ThreadName name("Flycast-aica");
		bool affinity = false;
		u32 next = 0;
		u64 sampleIndex = 0;
		int nice = getpriority(PRIO_PROCESS, 0);
		for (;;)
		{
			const u32 end = published.load(std::memory_order_acquire);
			if (stopping.load(std::memory_order_relaxed))
				return;
			if (next == end)
			{
				waitForWork(next);
				continue;
			}
			const bool requested = affinityRequested.load(std::memory_order_relaxed);
			if (affinity != requested)
			{
				if (requested)
					oslib::pinThisThread(oslib::BusyThread::Aica, true);
				else
					oslib::unpinThisThread();
				affinity = requested;
			}
			const int target = requestedNice.load(std::memory_order_relaxed);
			if (nice != target)
			{
				setpriority(PRIO_PROCESS, 0, target);
				nice = getpriority(PRIO_PROCESS, 0);
			}
			appliedNice.store(nice, std::memory_order_relaxed);
			const u64 started = now();
			if (!failure)
			{
				try {
					for (; next != end; ++next)
					{
						const Command& command = commands[next % commands.size()];
						if (command.sampleIndex != sampleIndex)
						{
							runSamples(static_cast<u32>(command.sampleIndex - sampleIndex));
							sampleIndex = command.sampleIndex;
						}
						if (command.kind != Kind::Advance)
							apply(command.kind == Kind::Register ? Write::Register : Write::Ram,
									command.address, command.value, command.width);
					}
				} catch (...) {
					failure = std::current_exception();
				}
			}
			const u64 waiting = waitingSince.load(std::memory_order_acquire);
			if (waiting != 0)
				processingWhileWaiting.fetch_add(now() - std::max(waiting, started), std::memory_order_relaxed);
			next = end;
			finishedSamples.store(sampleIndex, std::memory_order_relaxed);
			completed.store(next, std::memory_order_release);
			if (!skipWake.load(std::memory_order_relaxed))
				oslib::wakeCursor(completed);
			else
			{
				std::atomic_thread_fence(std::memory_order_seq_cst);
				if (joinParked.load(std::memory_order_relaxed))
					oslib::wakeCursor(completed);
			}
		}
	}

	std::array<Command, 16384> commands;
	std::vector<Command> overflow;
	size_t overflowRead = 0;
	u64 scheduled = 0;
	u64 lastAdvance = 0;
	u32 tail = 0;
	u32 lastPublished = 0;
	u32 reusable = 0;
	alignas(64) std::atomic<u32> published{0};
	alignas(64) std::atomic<u32> completed{0};
	std::atomic_bool parked{false};
	alignas(64) std::atomic_bool joinParked{false};
	std::atomic_bool stopping{false};
	std::atomic_bool skipWake{false};
	std::atomic<u32> spinNs{0};
	std::atomic<int> requestedNice{0};
	std::atomic<bool> affinityRequested{false};
	std::atomic<int> appliedNice{0};
	std::atomic<u64> finishedSamples{0};
	std::atomic<u64> waitingSince{0};
	std::atomic<u64> notifiedAt{0};
	std::atomic<u64> processingWhileWaiting{0};
	std::atomic<u64> wakeDelay{0};
	std::atomic<u64> wakeCount{0};
	std::exception_ptr failure;
	std::thread worker;
};

} // namespace aica
