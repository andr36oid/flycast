#pragma once
// Optional one-core placement of Flycast's three busy threads (config A35ThreadAffinity,
// default off). cpu0 is left to device interrupts, audio and the GPU driver.
#include "cfg/option.h"
#if defined(FLYCAST_A35) && defined(__linux__)
#include <sched.h>
#include <unistd.h>
#endif

namespace oslib
{
enum class BusyThread { Render = 1, Aica = 2, Emu = 3 };

#if defined(FLYCAST_A35) && defined(__linux__)
inline thread_local cpu_set_t originalAffinity;
inline thread_local bool affinityPinned = false;
#endif

inline void pinThisThread(BusyThread role, bool enabled)
{
#if defined(FLYCAST_A35) && defined(__linux__)
	const int core = static_cast<int>(role);
	if (affinityPinned || !enabled || sysconf(_SC_NPROCESSORS_CONF) != 4
			|| sched_getaffinity(0, sizeof(originalAffinity), &originalAffinity) != 0
			|| !CPU_ISSET(core, &originalAffinity))
		return;
	cpu_set_t set;
	CPU_ZERO(&set);
	CPU_SET(core, &set);
	affinityPinned = sched_setaffinity(0, sizeof(set), &set) == 0;
#endif
}

inline void pinThisThread(BusyThread role)
{
#if defined(FLYCAST_A35) && defined(__linux__)
	pinThisThread(role, config::A35ThreadAffinity);
#endif
}

// Threads made by a pinned thread inherit its single core; call before creating any.
inline void unpinThisThread()
{
#if defined(FLYCAST_A35) && defined(__linux__)
	if (affinityPinned && sched_setaffinity(0, sizeof(originalAffinity), &originalAffinity) == 0)
		affinityPinned = false;
#endif
}
}
