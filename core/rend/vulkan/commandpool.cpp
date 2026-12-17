/*
	Copyright 2023 flyinghead

	This file is part of Flycast.

    Flycast is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 2 of the License, or
    (at your option) any later version.

    Flycast is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with Flycast.  If not, see <https://www.gnu.org/licenses/>.
*/
#include "commandpool.h"
#include "uploadworker.h"
#include "vulkan_context.h"
#ifdef FLYCAST_A35_MALI
#include "hw/pvr/gpu_probe.h"
#endif

void CommandPool::Init(size_t chainSize)
{
	this->chainSize = chainSize;
	device = VulkanContext::Instance()->GetDevice();
	if (commandPools.size() > chainSize)
	{
		commandPools.resize(chainSize);
		fences.resize(chainSize);
	}
	else
	{
		while (commandPools.size() < chainSize)
		{
			commandPools.push_back(device.createCommandPoolUnique(
					vk::CommandPoolCreateInfo(vk::CommandPoolCreateFlagBits::eTransient, VulkanContext::Instance()->GetGraphicsQueueFamilyIndex())));
			fences.push_back(device.createFenceUnique(vk::FenceCreateInfo(vk::FenceCreateFlagBits::eSignaled)));
		}
	}
	freeBuffers.resize(chainSize);
	inFlightBuffers.resize(chainSize);
	inFlightObjects.resize(chainSize);
#ifdef FLYCAST_A35_MALI
	if (config::MaliTiming || config::MaliDynRes)
	{
		const auto context = VulkanContext::Instance();
		const auto physical = context->GetPhysicalDevice();
		const auto families = physical.getQueueFamilyProperties();
		const u32 bits = families[context->GetGraphicsQueueFamilyIndex()].timestampValidBits;
		if (bits != 0 && pendingGpuPass.size() != chainSize)
		{
			gpuQueries = device.createQueryPoolUnique(vk::QueryPoolCreateInfo({}, vk::QueryType::eTimestamp, chainSize * 2));
			pendingGpuPass.assign(chainSize, nullptr);
			gpuTimestampMask = bits >= 64 ? ~0ull : (1ull << bits) - 1;
			gpuNanosecondsPerTick = physical.getProperties().limits.timestampPeriod;
		}
		__android_log_print(ANDROID_LOG_INFO, "FlycastVulkanTiming", "timestamp_bits=%u timestamp_period_ns=%.3f",
				bits, gpuNanosecondsPerTick);
	}
#endif
}

void CommandPool::Term()
{
	if (!fences.empty())
	{
		std::vector<vk::Fence> allFences = vk::uniqueToRaw(fences);
		vk::Result res = device.waitForFences(allFences, true, UINT64_MAX);
		if (res != vk::Result::eSuccess)
			WARN_LOG(RENDERER, "CommandPool::Term: waitForFences failed %d", (int)res);
	}
	inFlightObjects.clear();
	freeBuffers.clear();
	inFlightBuffers.clear();
	fences.clear();
	commandPools.clear();
#ifdef FLYCAST_A35_MALI
	gpuQueries.reset();
	pendingGpuPass.clear();
#endif
}

void CommandPool::BeginFrame()
{
	if (frameStarted)
		return;
	frameStarted = true;
	index = (index + 1) % chainSize;
#ifdef FLYCAST_A35_MALI
	const u64 waitStart = config::MaliTiming ? gpu_probe::nowUs() : 0;
#endif
	vk::Result res = device.waitForFences(fences[index].get(), true, UINT64_MAX);
#ifdef FLYCAST_A35_MALI
	if (waitStart != 0)
		__android_log_print(ANDROID_LOG_INFO, "FlycastVulkanWait", "command_fence_us=%llu",
				(unsigned long long)(gpu_probe::nowUs() - waitStart));
	if (gpuQueries && pendingGpuPass[index] != nullptr)
	{
		std::array<u64, 2> timestamps;
		const vk::Result query = device.getQueryPoolResults(*gpuQueries, index * 2, timestamps.size(),
				sizeof(timestamps), timestamps.data(), sizeof(u64), vk::QueryResultFlagBits::e64);
		if (query == vk::Result::eSuccess)
		{
			const u64 ticks = (timestamps[1] - timestamps[0]) & gpuTimestampMask;
			const double microseconds = ticks * (double)gpuNanosecondsPerTick / 1000;
			if (config::MaliTiming)
				__android_log_print(ANDROID_LOG_INFO, "FlycastVulkanGpu", "pass=%s gpu_us=%.2f", pendingGpuPass[index],
						microseconds);
			// Screen passes are named "screen-clear" and "screen-load"
			if (pendingGpuPass[index][0] == 's' && microseconds < 1000000.0)
			{
				lastScreenPassUs = (u32)microseconds;
				screenPassSerial++;
			}
		}
		pendingGpuPass[index] = nullptr;
	}
#endif
	if (res != vk::Result::eSuccess)
		WARN_LOG(RENDERER, "CommandPool::BeginFrame: waitForFences failed %d", (int)res);
	std::vector<vk::UniqueCommandBuffer>& inFlightBuf = inFlightBuffers[index];
	std::vector<vk::UniqueCommandBuffer>& freeBuf = freeBuffers[index];
	std::move(inFlightBuf.begin(), inFlightBuf.end(), std::back_inserter(freeBuf));
	inFlightBuf.clear();
	device.resetCommandPool(*commandPools[index], vk::CommandPoolResetFlagBits::eReleaseResources);
	inFlightObjects[index].clear();
	lastBuffers.clear();
}

#ifdef FLYCAST_A35_MALI
void CommandPool::StartGpuTimer(vk::CommandBuffer buffer, const char *pass)
{
	if (gpuQueries && (config::MaliTiming || config::MaliDynRes))
	{
		buffer.resetQueryPool(*gpuQueries, index * 2, 2);
		buffer.writeTimestamp(vk::PipelineStageFlagBits::eTopOfPipe, *gpuQueries, index * 2);
		pendingGpuPass[index] = pass;
	}
}

void CommandPool::StopGpuTimer(vk::CommandBuffer buffer)
{
	if (gpuQueries && pendingGpuPass[index] != nullptr)
		buffer.writeTimestamp(vk::PipelineStageFlagBits::eBottomOfPipe, *gpuQueries, index * 2 + 1);
}
#endif

void CommandPool::EndFrame()
{
	if (!frameStarted)
		return;
	frameStarted = false;
	std::vector<vk::CommandBuffer> commandBuffers = vk::uniqueToRaw(inFlightBuffers[index]);
	if (!commandBuffers.empty())
	{
		// sort buffers: !last, last
		size_t len = commandBuffers.size() - 1;
		while (len != 0)
		{
			for (size_t i = 0; i < len; i++)
				if (lastBuffers[i] && !lastBuffers[i + 1]) {
					std::vector<bool>::swap(lastBuffers[i], lastBuffers[i + 1]);
					std::swap(commandBuffers[i], commandBuffers[i + 1]);
				}
			len--;
		}
	}
	deadcast::upload::join();
	device.resetFences(fences[index].get());
	VulkanContext::Instance()->SubmitCommandBuffers(commandBuffers, *fences[index]);
}

vk::CommandBuffer CommandPool::Allocate(bool submitLast)
{
	if (freeBuffers[index].empty())
	{
		inFlightBuffers[index].emplace_back(std::move(
				device.allocateCommandBuffersUnique(vk::CommandBufferAllocateInfo(*commandPools[index], vk::CommandBufferLevel::ePrimary, 1))
				.front()));
	}
	else
	{
		inFlightBuffers[index].emplace_back(std::move(freeBuffers[index].back()));
		freeBuffers[index].pop_back();
	}
	lastBuffers.push_back(submitLast);
	return *inFlightBuffers[index].back();
}

void CommandPool::EndFrameAndWait()
{
	EndFrame();
	vk::Result res = device.waitForFences(fences[index].get(), true, UINT64_MAX);
	if (res != vk::Result::eSuccess)
		WARN_LOG(RENDERER, "CommandPool::waitForCommandCompletion: waitForFences failed %d", (int)res);
	inFlightObjects[index].clear();
}
