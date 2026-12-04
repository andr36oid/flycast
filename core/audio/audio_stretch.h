#pragma once

#include "audiostream.h"

#include <array>
#include <cmath>

// A streaming waveform-similarity overlap/add stretcher for stereo PCM.
// This object is accessed by the audio callback only, after initialization.
class AudioStretch
{
public:
	// Returns output frames that had to be filled with silence.
	u32 read(RingBuffer& ring, void *data, u32 frames)
	{
		const u32 queued = inputFrames + ring.available() / sizeof(Frame);
		// Reading from the ring into input does not affect the total here.
		const int arrived = static_cast<int>(queued) - static_cast<int>(previousQueued) + consumed;
		windowInput += std::max(0, arrived);
		windowOutput += frames;
		previousQueued = queued;
		consumed = 0;
		if (windowOutput >= 4096)
		{
			const float measured = std::clamp(static_cast<float>(windowInput) / windowOutput, MinTempo, 1.f);
			tempo += (measured - tempo) * 0.35f;
			windowInput = windowOutput = 0;
		}

		auto *destination = static_cast<u8 *>(data);
		u32 remaining = frames;
		while (remaining != 0)
		{
			if (outputCursor == Hop && !generate(ring))
			{
				std::memset(destination, 0, remaining * sizeof(Frame));
				return remaining;
			}
			const u32 count = std::min(remaining, Hop - outputCursor);
			std::memcpy(destination, output.data() + outputCursor, count * sizeof(Frame));
			outputCursor += count;
			destination += count * sizeof(Frame);
			remaining -= count;
		}
		return 0;
	}

private:
	struct Frame { s16 left, right; };
	static_assert(sizeof(Frame) == 4);
	static constexpr u32 Hop = 256;
	static constexpr u32 Overlap = 64;
	static constexpr u32 Search = 48;
	static constexpr u32 Window = Hop + Overlap;
	static constexpr u32 TargetQueue = 2 * SAMPLE_COUNT;
	static constexpr float MinTempo = 0.28f;

	bool generate(RingBuffer& ring)
	{
		const u32 copied = std::min<u32>(input.size() - inputFrames, ring.available() / sizeof(Frame));
		if (copied != 0 && ring.read(reinterpret_cast<u8 *>(input.data() + inputFrames), copied * sizeof(Frame)))
			inputFrames += copied;

		u32 advance = 0;
		if (!started)
		{
			if (inputFrames < Window + Hop)
				return false;
		}
		else
		{
			const u32 maxAdvance = inputFrames - Window;
			if (maxAdvance == 0)
				return false;
			const int queued = inputFrames + ring.available() / sizeof(Frame);
			const float correction = static_cast<float>(queued - static_cast<int>(TargetQueue)) / (4 * TargetQueue);
			const float rate = std::clamp(tempo + correction, MinTempo, 1.f);
			const u32 expected = std::min(maxAdvance, static_cast<u32>(Hop * rate + 0.5f));
			advance = expected;
			if (expected < Hop && maxAdvance > Search + 1)
				advance = align(std::max(1u, expected - std::min(expected, Search)), std::min(maxAdvance, expected + Search));
		}

		std::copy_n(input.data() + advance, Hop, output.data());
		if (started)
		{
			for (u32 i = 0; i < Overlap; ++i)
			{
				const int weight = i;
				const int previousWeight = Overlap - weight;
				output[i].left = (previousWeight * tail[i].left + weight * output[i].left) / static_cast<int>(Overlap);
				output[i].right = (previousWeight * tail[i].right + weight * output[i].right) / static_cast<int>(Overlap);
			}
		}
		std::copy_n(input.data() + advance + Hop, Overlap, tail.data());
		inputFrames -= advance;
		consumed += advance;
		std::memmove(input.data(), input.data() + advance, inputFrames * sizeof(Frame));
		outputCursor = 0;
		started = true;
		return true;
	}

	u32 align(u32 first, u32 last) const
	{
		u32 best = (first + last) / 2;
		double bestScore = 0;
		for (u32 start = first; start <= last; ++start)
		{
			s64 dot = 0;
			s64 energy = 0;
			for (u32 i = 0; i < Overlap; i += 2)
			{
				const Frame next = input[start + i];
				dot += static_cast<s64>(tail[i].left) * next.left + static_cast<s64>(tail[i].right) * next.right;
				energy += static_cast<s64>(next.left) * next.left + static_cast<s64>(next.right) * next.right;
			}
			if (dot > 0 && energy != 0)
			{
				const double score = static_cast<double>(dot) / std::sqrt(static_cast<double>(energy));
				if (score > bestScore)
				{
					bestScore = score;
					best = start;
				}
			}
		}
		return best;
	}

	std::array<Frame, TargetQueue> input{};
	std::array<Frame, Hop> output{};
	std::array<Frame, Overlap> tail{};
	u32 inputFrames = 0;
	u32 outputCursor = Hop;
	u32 previousQueued = 0;
	int consumed = 0;
	u32 windowInput = 0;
	u32 windowOutput = 0;
	float tempo = 1.f;
	bool started = false;
};
