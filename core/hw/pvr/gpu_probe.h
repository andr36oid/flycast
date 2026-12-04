#pragma once

#include "cfg/option.h"
#include "spg.h"
#include <android/log.h>
#include <chrono>

namespace gpu_probe
{

inline u64 nowUs()
{
	return std::chrono::duration_cast<std::chrono::microseconds>(
			std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct EmuFrames
{
	u64 requested = 0;
	u64 noContext = 0;
	u64 queued = 0;
	u64 rtt = 0;
	u64 manualSkip = 0;
	u64 busySkip = 0;
	u64 disabled = 0;
	u64 waits = 0;
	u64 waitUs = 0;
};

inline EmuFrames emuFrames;

struct RendererWork
{
	u64 descriptorUpdates = 0;
	u64 textureBytes = 0;
	u64 textureUploadUs = 0;
	u32 textureUploads = 0;
	u32 rgbaUploads = 0;
};

inline thread_local RendererWork rendererWork;

inline void logEmu()
{
	const auto& counts = emuFrames;
	__android_log_print(ANDROID_LOG_INFO, "FlycastVulkanQueue",
			"requested=%llu no_context=%llu queued=%llu rtt=%llu manual_skip=%llu busy_skip=%llu disabled=%llu waits=%llu wait_us=%llu fast=%d",
			(unsigned long long)counts.requested, (unsigned long long)counts.noContext, (unsigned long long)counts.queued,
			(unsigned long long)counts.rtt, (unsigned long long)counts.manualSkip, (unsigned long long)counts.busySkip,
			(unsigned long long)counts.disabled, (unsigned long long)counts.waits, (unsigned long long)counts.waitUs, (int)SH4FastEnough);
}

}
