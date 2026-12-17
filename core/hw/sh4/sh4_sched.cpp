#include "types.h"
#include "sh4_if.h"
#include "sh4_sched.h"
#include "serialize.h"

#include <algorithm>
#include <vector>

//sh4 scheduler

/*

	register handler
	request callback at time

	single fire events only

	sh4_sched_register(id)
	sh4_sched_request(id, in_cycles)

	sh4_sched_now()

*/
struct sched_list
{
	sh4_sched_callback* cb;
	void *arg;
	int tag;
	int start;
	int end;
};

static u64 sh4_sched_ffb;
static std::vector<sched_list> sch_list;
static int sh4_sched_next_id = -1;
// Lower bound, in cycles from sh4_sched_ffb to any *other* live deadline.
// Zero disables the shortcut. Derived from the list, never serialized.
static u32 nextGap;

static u32 sh4_sched_now();

static u32 sh4_sched_remaining(const sched_list& sched, u32 reference)
{
	if (sched.end != -1)
		return sched.end - reference;
	else
		return -1;
}

template<bool trackGap>
static void findNext()
{
	u32 diff = -1;
	u32 second = 0x7fffffff;
	u32 ranges = 0;
	int slot = -1;
	const u32 now = sh4_sched_now();
	for (const sched_list& sched : sch_list)
	{
		if (sched.end == -1)
			continue;
		const u32 remaining = sched.end - now;
		if (trackGap)
			ranges |= remaining;
		if (remaining < diff)
		{
			if (trackGap)
				second = std::min(second, diff);
			slot = &sched - &sch_list[0];
			diff = remaining;
		}
		else if (trackGap)
			second = std::min(second, remaining);
	}

	// Keep the original unsigned choice even for overdue timers, but do
	// not predict across an ambiguous signed range or equal deadlines.
	nextGap = trackGap && (ranges >> 31) == 0 && slot != -1 ? second - diff : 0;
	sh4_sched_ffb -= Sh4cntx.sh4_sched_next;
	sh4_sched_next_id = slot;
	Sh4cntx.sh4_sched_next = slot != -1 ? diff : SH4_MAIN_CLOCK;
	sh4_sched_ffb += Sh4cntx.sh4_sched_next;
}

void sh4_sched_ffts()
{
	// An explicit request, removal or state load can change any deadline,
	// including from within a callback. Only a completed tick builds the gap.
	findNext<false>();
}

int sh4_sched_register(int tag, sh4_sched_callback* ssc, void *arg)
{
	sched_list t{ ssc, arg, tag, -1, -1};
	for (sched_list& sched : sch_list)
		if (sched.cb == nullptr)
		{
			sched = t;
			return &sched - &sch_list[0];
		}

	sch_list.push_back(t);

	return sch_list.size() - 1;
}

void sh4_sched_unregister(int id)
{
	if (id == -1)
		return;
	verify(id < (int)sch_list.size());
	if (id == (int)sch_list.size() - 1)
		sch_list.resize(sch_list.size() - 1);
	else
	{
		sch_list[id].cb = nullptr;
		sch_list[id].end = -1;
	}
	sh4_sched_ffts();
}

/*
	Return current cycle count, in 32 bits (wraps after 21 dreamcast seconds)
*/
static u32 sh4_sched_now()
{
	return sh4_sched_ffb - Sh4cntx.sh4_sched_next;
}

/*
	Return current cycle count, in 64 bits (effectively never wraps)
*/
u64 sh4_sched_now64()
{
	return sh4_sched_ffb - Sh4cntx.sh4_sched_next;
}

static void set_deadline(sched_list& sched, int cycles, u32 now)
{
	verify(cycles == -1 || (cycles >= 0 && cycles <= SH4_MAIN_CLOCK));

	sched.start = now;

	if (cycles == -1)
	{
		sched.end = -1;
	}
	else
	{
		sched.end = now + cycles;
		if (sched.end == -1)
			sched.end++;
	}

}

void sh4_sched_request(int id, int cycles)
{
	set_deadline(sch_list[id], cycles, sh4_sched_now());
	sh4_sched_ffts();
}

bool sh4_sched_is_scheduled(int id)
{
	return sch_list[id].end != -1;
}

static inline void handle_cb(sched_list& sched, u32 now)
{
	// Both callers checked that the timer is live and due. Take the
	// differences modulo 2^32, including across the signed boundary.
	const int remain = (u32)sched.end - sched.start;
	const int jitter = now - sched.end;
	sched.start = now;
	sched.end = -1;
	int re_sch = sched.cb(sched.tag, remain, jitter, sched.arg);

	if (re_sch > 0)
	{
		// Reuse the slice time only while the cached deadline is valid.
		// On the general path, re-read it after any callback side effects.
		set_deadline(sched, std::max(0, re_sch - jitter), nextGap != 0 ? now : sh4_sched_now());
	}
}

void sh4_sched_tick(int cycles)
{
	if (Sh4cntx.sh4_sched_next >= 0)
		return;

	const u32 now = sh4_sched_now();
	const u32 fztime = now - cycles;
	const u32 late = 0u - Sh4cntx.sh4_sched_next;
	size_t first = 0;
	if (likely(late < nextGap && late <= (u32)cycles))
	{
		// Exactly one deadline in [fztime, now]. Dispatch it at the
		// usual slice boundary, with the original jitter correction.
		first = sh4_sched_next_id;
		sched_list& sched = sch_list[first];
		handle_cb(sched, now);
		if (likely(nextGap != 0))
		{
			// No request from the callback. A repeating timer can keep
			// its place without scanning either the due or future lists.
			const u32 remaining = sched.end - now;
			if (likely(sched.end != -1 && remaining < nextGap - late))
			{
				nextGap -= late + remaining;
				sh4_sched_ffb += late + remaining;
				Sh4cntx.sh4_sched_next = remaining;
				return;
			}
			findNext<true>();
			return;
		}
		// The callback changed the schedule. A later slot may now be
		// due in this same tick. Never revisit this or earlier slots.
		++first;
	}
	if (sh4_sched_next_id != -1 || first != 0)
	{
		for (size_t i = first; i < sch_list.size(); i++)
		{
			sched_list& sched = sch_list[i];
			int remaining = sh4_sched_remaining(sched, fztime);
			if (remaining >= 0 && remaining <= cycles)
				handle_cb(sched, sh4_sched_now());
		}
	}
	findNext<true>();
}

void sh4_sched_reset(bool hard)
{
	if (hard)
	{
		nextGap = 0;
		sh4_sched_ffb = 0;
		sh4_sched_next_id = -1;
		for (sched_list& sched : sch_list)
			sched.start = sched.end = -1;
		Sh4cntx.sh4_sched_next = 0;
	}
}

void sh4_sched_serialize(Serializer& ser, int id)
{
	ser << sch_list[id].tag;
	ser << sch_list[id].start;
	ser << sch_list[id].end;
}

void sh4_sched_deserialize(Deserializer& deser, int id)
{
	nextGap = 0;
	deser >> sch_list[id].tag;
	deser >> sch_list[id].start;
	deser >> sch_list[id].end;
}

// FIXME modules should save their scheduling data so that it doesn't depend on their scheduler id
namespace aica
{
// hw/aica/aica.cpp
extern int aica_schid;
extern int rtc_schid;
// hw/aica/aica_if.cpp
extern int dma_sched_id;
}
// hw/gdrom/gdromv3.cpp
extern int gdrom_schid;
// hw/maple/maple_if.cpp
extern int maple_schid;
// hw/pvr/spg.cpp
extern int render_end_schid;
extern int vblank_schid;
// hw/sh4/modules/tmu.cpp
extern int tmu_sched[3];

void sh4_sched_serialize(Serializer& ser)
{
	ser << sh4_sched_ffb;

	sh4_sched_serialize(ser, aica::aica_schid);
	sh4_sched_serialize(ser, aica::rtc_schid);
	sh4_sched_serialize(ser, gdrom_schid);
	sh4_sched_serialize(ser, maple_schid);
	sh4_sched_serialize(ser, aica::dma_sched_id);
	sh4_sched_serialize(ser, render_end_schid);
	sh4_sched_serialize(ser, vblank_schid);
}

void sh4_sched_deserialize(Deserializer& deser)
{
	deser >> sh4_sched_ffb;

	if (deser.version() >= Deserializer::V19 && deser.version() <= Deserializer::V31)
		deser.skip<u32>();		// sh4_sched_next_id

	sh4_sched_deserialize(deser, aica::aica_schid);
	sh4_sched_deserialize(deser, aica::rtc_schid);
	sh4_sched_deserialize(deser, gdrom_schid);
	sh4_sched_deserialize(deser, maple_schid);
	sh4_sched_deserialize(deser, aica::dma_sched_id);
	if (deser.version() < Deserializer::V58) {
		for (int id : tmu_sched)
			sh4_sched_deserialize(deser, id);
	}
	sh4_sched_deserialize(deser, render_end_schid);
	sh4_sched_deserialize(deser, vblank_schid);
}
