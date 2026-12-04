#pragma once

#include "types.h"
#include "oslib/oslib.h"

#include <array>
#include <atomic>
#include <exception>
#include <thread>
#include <linux/futex.h>
#include <sys/syscall.h>
#include <unistd.h>

namespace aica
{

inline bool waitForAicaCursor(std::atomic<u32>& cursor, u32 previous)
{
	static_assert(sizeof(std::atomic<u32>) == sizeof(u32) && std::atomic<u32>::is_always_lock_free);
	return syscall(SYS_futex, &cursor, FUTEX_WAIT_PRIVATE, previous, nullptr, nullptr, 0) == 0;
}

inline void wakeAicaCursor(std::atomic<u32>& cursor)
{
	syscall(SYS_futex, &cursor, FUTEX_WAKE_PRIVATE, 1, nullptr, nullptr, 0);
}

// There is one producer, the SH4 scheduler, and one consumer. A full ring
// leaves the sample count with the producer until the next publication.
class AicaBatch
{
public:
	explicit AicaBatch(void (*runSamples)(u32)) : worker([this, runSamples] {
		ThreadName name("Flycast-aica");
		u32 next = 0;
		for (;;)
		{
			const u32 end = published.load(std::memory_order_acquire);
			if (stopping.load(std::memory_order_relaxed))
				return;
			if (next == end)
			{
				waitForAicaCursor(published, end);
				continue;
			}
			if (!failure)
			{
				try {
					runSamples(commands[next % commands.size()]);
				} catch (...) {
					failure = std::current_exception();
				}
			}
			completed.store(++next, std::memory_order_release);
			wakeAicaCursor(completed);
		}
	}) {}

	~AicaBatch()
	{
		try { join(); } catch (...) { }
		stopping.store(true, std::memory_order_relaxed);
		published.fetch_add(1, std::memory_order_release);
		wakeAicaCursor(published);
		worker.join();
	}

	void addSample()
	{
		if (++pending >= SamplesPerBatch)
			publish(completed.load(std::memory_order_acquire));
	}

	bool idle() const
	{
		return pending == 0 && completed.load(std::memory_order_acquire) == tail;
	}

	void join()
	{
		u32 done = completed.load(std::memory_order_acquire);
		if (pending == 0 && done == tail)
		{
			if (failure)
				std::rethrow_exception(failure);
			return;
		}
		++joinsWithWork;
		bool blocked = false;
		while (pending != 0 && !publish(done))
		{
			blocked = true;
			waitForAicaCursor(completed, done);
			done = completed.load(std::memory_order_acquire);
		}
		while ((done = completed.load(std::memory_order_acquire)) != tail)
		{
			blocked = true;
			waitForAicaCursor(completed, done);
		}
		blockedJoins += blocked;
		if (failure)
			std::rethrow_exception(failure);
	}

	u64 postedSamples = 0;
	u64 postedBatches = 0;
	u64 joinsWithWork = 0;
	u64 blockedJoins = 0;

private:
#ifdef FLYCAST_A35_AICA_BATCH_SIZE
	static constexpr u32 SamplesPerBatch = FLYCAST_A35_AICA_BATCH_SIZE;
#else
	static constexpr u32 SamplesPerBatch = 44;
#endif
	static_assert(SamplesPerBatch > 0);

	bool publish(u32 done)
	{
		if (tail - done == commands.size())
			return false;
		commands[tail % commands.size()] = pending;
		postedSamples += pending;
		++postedBatches;
		pending = 0;
		published.store(++tail, std::memory_order_release);
		wakeAicaCursor(published);
		return true;
	}

	std::array<u32, 64> commands{};
	alignas(64) std::atomic<u32> published{0};
	alignas(64) std::atomic<u32> completed{0};
	std::atomic_bool stopping{false};
	u32 tail = 0;
	u32 pending = 0;
	std::exception_ptr failure;
	std::thread worker;
};

} // namespace aica
