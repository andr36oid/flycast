#pragma once

#include "audiostream.h"

#include <array>
#include <cmath>

// A streaming waveform-similarity overlap/add stretcher for stereo PCM.
// This object is accessed by the audio callback only, after initialization.
template<bool Conceal>
class AudioStretchImpl
{
public:
	u64 concealedFrameCount() const { return concealedFrames; }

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
			const float measured = std::clamp(static_cast<float>(windowInput) / windowOutput, MinTempo, MaxTempo);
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
			if (fadeOut)
			{
				// Last segment before silence: ramp it down so the gap starts
				// without a step.
				for (u32 i = outputCursor; i < Hop; ++i)
				{
					const int weight = Hop - 1 - i;
					output[i].left = output[i].left * weight / static_cast<int>(Hop);
					output[i].right = output[i].right * weight / static_cast<int>(Hop);
				}
				fadeOut = false;
				// The completed hop ends at zero, even if input resumes immediately.
				resumeFromSilence = true;
			}
			const u32 count = std::min(remaining, Hop - outputCursor);
			if constexpr (Conceal)
			{
				if (repeats != 0)
					concealedFrames += count;
			}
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
	// 128 frames (2.9 ms) of crossfade and +-96 frames of search. The search
	// costs about 25k multiply-adds per hop, roughly 30 us on an A35.
	static constexpr u32 Overlap = Conceal ? 128 : 64;
	static constexpr u32 Search = Conceal ? 96 : 48;
	static constexpr u32 Window = Hop + Overlap;
	// The emulator pushes 512-frame chunks; keep three of them queued.
	static constexpr u32 TargetQueue = (Conceal ? 3 : 2) * SAMPLE_COUNT;
	static constexpr u32 InputCapacity = Conceal ? 4 * SAMPLE_COUNT : TargetQueue;
	static constexpr float MinTempo = 0.28f;
	// Above 1 only to drain a backlog when the emulator catches up.
	static constexpr float MaxTempo = Conceal ? 1.08f : 1.f;
	// Repeat at most this many hops (about 23 ms) while starved.
	static constexpr u32 MaxRepeats = 4;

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
			{
				if constexpr (!Conceal)
					return false;
				// Starved. Repeat the current segment a few times instead of
				// cutting to silence; a short repeat is far less audible than
				// a gap. Then fade out.
				if (repeats >= MaxRepeats)
				{
					silent = true;
					return false;
				}
				++repeats;
			}
			else
			{
				repeats = 0;
				if (silent)
				{
					// Resume only with a full window of headroom.
					if (inputFrames < Window + Hop)
						return false;
					silent = false;
					resumeFromSilence = true;
				}
			}
			const int queued = inputFrames + ring.available() / sizeof(Frame);
			const float correction = static_cast<float>(queued - static_cast<int>(TargetQueue)) / (4 * TargetQueue);
			const float rate = std::clamp(tempo + correction, MinTempo, MaxTempo);
			const u32 expected = std::min(maxAdvance, static_cast<u32>(Hop * rate + 0.5f));
			advance = expected;
			if ((Conceal ? expected != Hop : expected < Hop) && maxAdvance > Search + 1)
				advance = align(std::max(1u, expected - std::min(expected, Search)), std::min(maxAdvance, expected + Search));
			fadeOut = repeats == MaxRepeats;
		}

		std::copy_n(input.data() + advance, Hop, output.data());
		const bool silentResume = resumeFromSilence;
		resumeFromSilence = false;
		if (silentResume)
		{
			// Coming back from a gap: fade in instead of blending with a
			// stale tail.
			for (u32 i = 0; i < Overlap; ++i)
			{
				output[i].left = output[i].left * static_cast<int>(i) / static_cast<int>(Overlap);
				output[i].right = output[i].right * static_cast<int>(i) / static_cast<int>(Overlap);
			}
		}
		if (started)
		{
			for (u32 i = 0; i < Overlap; ++i)
			{
				const int weight = silentResume ? Overlap : i;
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
			// Mono, every second frame: half the work, same alignment for
			// the low frequencies that make segment joins audible.
			for (u32 i = 0; i < Overlap; i += 2)
			{
				const Frame next = input[start + i];
				if constexpr (Conceal)
				{
					const s32 a = tail[i].left + tail[i].right;
					const s32 b = next.left + next.right;
					dot += static_cast<s64>(a) * b;
					energy += static_cast<s64>(b) * b;
				}
				else
				{
					dot += static_cast<s64>(tail[i].left) * next.left + static_cast<s64>(tail[i].right) * next.right;
					energy += static_cast<s64>(next.left) * next.left + static_cast<s64>(next.right) * next.right;
				}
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

	std::array<Frame, InputCapacity> input{};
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
	u32 repeats = 0;
	bool silent = false;
	bool fadeOut = false;
	bool resumeFromSilence = false;
	u64 concealedFrames = 0;
};

using AudioStretch = AudioStretchImpl<false>;
using ConcealingAudioStretch = AudioStretchImpl<true>;
