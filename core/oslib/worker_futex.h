#pragma once

#include "types.h"
#include <atomic>
#include <linux/futex.h>
#include <sys/syscall.h>
#include <unistd.h>

namespace oslib
{

inline bool waitForCursor(std::atomic<u32>& cursor, u32 previous)
{
	static_assert(sizeof(std::atomic<u32>) == sizeof(u32) && std::atomic<u32>::is_always_lock_free);
	return syscall(SYS_futex, &cursor, FUTEX_WAIT_PRIVATE, previous, nullptr, nullptr, 0) == 0;
}

inline void wakeCursor(std::atomic<u32>& cursor)
{
	syscall(SYS_futex, &cursor, FUTEX_WAKE_PRIVATE, 1, nullptr, nullptr, 0);
}

} // namespace oslib
