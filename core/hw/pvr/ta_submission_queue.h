#pragma once

#include "hw/sh4/sh4_if.h"
#include "oslib/oslib.h"
#include "oslib/worker_futex.h"

#include <array>
#include <chrono>
#include <cstring>
#include <thread>

class TaSubmissionQueue
{
public:
	explicit TaSubmissionQueue(void (*consume)(const SQBuffer&, u8*)) : worker([this, consume] {
		ThreadName name("Flycast-ta");
		u32 next = 0;
		for (;;)
		{
			const u32 end = published.load(std::memory_order_acquire);
			if (stopping.load(std::memory_order_relaxed))
				return;
			if (next == end)
			{
				oslib::waitForCursor(published, end);
				continue;
			}
			for (; next != end; ++next)
			{
				const Entry& entry = entries[next % entries.size()];
				consume(entry.packet, entry.destination);
			}
			completed.store(next, std::memory_order_release);
			oslib::wakeCursor(completed);
		}
	}) {}

	~TaSubmissionQueue()
	{
		join();
		stopping.store(true, std::memory_order_relaxed);
		published.fetch_add(1, std::memory_order_release);
		oslib::wakeCursor(published);
		worker.join();
	}

	void append(const void *packet, u8 *destination)
	{
		if (tail - reusable == entries.size())
		{
			reusable = completed.load(std::memory_order_acquire);
			if (tail - reusable == entries.size())
				join();
		}
		Entry& entry = entries[tail++ % entries.size()];
		std::memcpy(&entry.packet, packet, sizeof(SQBuffer));
		entry.destination = destination;
		++packets;
		if (tail - lastPublished >= 128)
			publish();
	}

	void join()
	{
		publish();
		reusable = completed.load(std::memory_order_acquire);
		if (reusable == tail)
			return;
		const auto start = std::chrono::steady_clock::now();
		++waits;
		do {
			oslib::waitForCursor(completed, reusable);
			reusable = completed.load(std::memory_order_acquire);
		} while (reusable != tail);
		waitNs += std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - start).count();
	}

	u64 packets = 0;
	u64 waits = 0;
	u64 waitNs = 0;

private:
	struct Entry { SQBuffer packet; u8 *destination; };

	void publish()
	{
		if (tail == lastPublished)
			return;
		lastPublished = tail;
		published.store(tail, std::memory_order_release);
		oslib::wakeCursor(published);
	}

	std::array<Entry, 8192> entries;
	u32 tail = 0;
	u32 lastPublished = 0;
	u32 reusable = 0;
	alignas(64) std::atomic<u32> completed{0};
	alignas(64) std::atomic<u32> published{0};
	std::atomic_bool stopping{false};
	std::thread worker;
};
