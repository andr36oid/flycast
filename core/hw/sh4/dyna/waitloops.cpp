// Wait-loop skipping (config::WaitLoopSkip), ported from Deadcast's core/deadcast/waitloops.cpp
// (GPL-2.0, tyrannotorus). Sega Rally 2's loop (Windows CE, under the MMU) is left out.
#include "waitloops.h"
#include "blockmanager.h"
#include "hw/sh4/sh4_if.h"
#include "hw/sh4/sh4_sched.h"
#include "hw/sh4/sh4_mem.h"
#include "hw/sh4/modules/mmu.h"

#include <algorithm>
#include <array>

namespace waitloops
{

u32 turnsSkipped;

static bool codeIs(u32 addr, const u16 *code, size_t count)
{
	for (size_t i = 0; i < count; i++)
		if (ReadMem16_nommu(addr + i * 2) != code[i])
			return false;
	return true;
}

// Lets the SH4's time go by as turns of a loop taking `turn` cycles each would, timeslice by timeslice
// as the main loop does it (its intc_sched), until an interrupt is pending, holds() no longer does, or
// maxTurns. The loop runs on by itself from there: an interrupt is taken at the next timeslice, as it
// would have been, a timeslice late at most. And no more than 10 ms of the SH4's time a call, so the
// emulator can stop meanwhile.
// holds() is asked again only after the scheduler ran its events: while the SH4 waits, nothing else
// writes main RAM (DMA and the rest land in those events, and interrupts stop the loop), so it could not
// have changed in between.
template<typename Holds>
static u32 passTurns(u32 turn, u32 maxTurns, Holds holds)
{
	Sh4Context& ctx = Sh4cntx;
	u32 done = 0;
	u32 cycles = 0;
	bool ask = true;
	while (done < maxTurns && cycles < SH4_MAIN_CLOCK / 100 && !ctx.interrupt_pend)
	{
		if (ask)
		{
			if (!holds())
				break;
			ask = false;
		}
		if (ctx.cycle_counter <= 0)
		{
			ctx.cycle_counter += SH4_TIMESLICE;
			ctx.sh4_sched_next -= SH4_TIMESLICE;
			if (ctx.sh4_sched_next < 0)
			{
				sh4_sched_tick(SH4_TIMESLICE);
				ask = true;
			}
			continue;
		}
		// With short turns, every refill leaves a positive balance. Each
		// slice then consumes just enough whole turns to go strictly
		// negative. Combine refills only while the scheduler stays >= 0.
		// The first negative scheduler count still goes through tick above.
		if (turn < SH4_TIMESLICE && ctx.sh4_sched_next >= SH4_TIMESLICE)
		{
			const u32 advance = (ctx.sh4_sched_next / SH4_TIMESLICE) * SH4_TIMESLICE;
			const u32 available = ctx.cycle_counter + advance;
			// A turn or time cap could stop us before the last refill.
			// Fall back to the per-slice path near either limit.
			if (available < SH4_MAIN_CLOCK / 100 - cycles)
			{
				const u32 turns = available / turn + 1;
				if (turns <= maxTurns - done)
				{
					const u32 spent = turns * turn;
					done += turns;
					cycles += spent;
					ctx.cycle_counter = (int)available - (int)spent;
					ctx.sh4_sched_next -= advance;
					continue;
				}
			}
		}
		u32 turns = std::min<u32>(maxTurns - done, ctx.cycle_counter / turn + 1);
		done += turns;
		cycles += turns * turn;
		ctx.cycle_counter -= turns * turn;
	}
	turnsSkipped += done;
	return done;
}

// The SH4's clock, in cycles: the scheduler's, and the main loop's countdown into the timeslice
static u64 sh4Now()
{
	return (u64)((s64)sh4_sched_now64() - Sh4cntx.cycle_counter);
}

// How long a turn of a loop takes, measured from one turn to the next where the loop's hook is
// called each turn: known once two turns in a row took the same time.
struct TurnClock
{
	u64 last = 0;
	u32 lastTurn = 0;
	u32 turn = 0;

	// at the hook: whether the turn just ended took the known time
	bool steady()
	{
		u64 now = sh4Now();
		u64 took = now - last;
		last = now;
		if (turn != 0 && took == turn)
			return true;
		if (took == lastTurn && took < 4096)
			turn = (u32)took;
		lastTurn = (u32)took;
		return false;
	}
	// after turns went by without running: the next turn is measured from here
	void restart() {
		last = sh4Now();
	}
};

// The Katana library's wait for the vblank counter to change (Dead or Alive 2, Tennis 2K2), a timeout
// counter running down, wherever a game has it:
//   jsr @R13 ; mov #7,R4     calls the callback dispatcher for slot 7, a no-op function (rts; nop)
//   mov.l @R15,R3 ; mov.l @R3,R2 ; add #-1,R2 ; mov.l R2,@R3      (*counter)--
//   mov.l @(4,R15),R3 ; mov.l @R3,R2 ; cmp/eq R14,R2 ; bf exit    *flag != R14: done
//   mov.l @R15,R1 ; mov.l @R1,R3 ; tst R3,R3 ; bf <the jsr>        until *counter == 0
// While the flag holds and the callback is the no-op, a turn of the loop only takes a count off the
// counter, and the time its blocks take.
static constexpr std::array<u16, 14> KatanaWaitCode {
	0x4d0b, 0xe407,							// jsr @R13 ; mov #7,R4
	0x63f2, 0x6232, 0x72ff, 0x2322,			// mov.l @R15,R3 ; mov.l @R3,R2 ; add #-1,R2 ; mov.l R2,@R3
	0x53f1, 0x6232, 0x32e0, 0x8b03,			// mov.l @(4,R15),R3 ; mov.l @R3,R2 ; cmp/eq R14,R2 ; bf
	0x61f2, 0x6312, 0x2338, 0x8bf1,			// mov.l @R15,R1 ; mov.l @R1,R3 ; tst R3,R3 ; bf
};
// the dispatcher: calls table[R4].f(table[R4].arg), the table at its literal (mov.l @(0x38,PC),R3)
static constexpr std::array<u16, 17> KatanaDispatcherCode {
	0x4f22, 0x7ff8, 0x6243, 0xd30e, 0x4208, 0x2f42, 0x4200, 0x323c, 0x6423, 0x1f21,
	0x6122, 0x410b, 0x5441, 0x7f08, 0x4f26, 0x000b, 0xe000,
};
static TurnClock katanaClock;

static bool inMainRam(u32 a) {
	return (a & 0x1C000000) == 0x0C000000;
}

static void DYNACALL katanaWaitSkip(u32 vaddr)
{
	Sh4Context& ctx = Sh4cntx;
	const u32 dispatcher = ctx.r[13];
	if (!katanaClock.steady() || !inMainRam(dispatcher) || (dispatcher & 1) != 0
			|| !codeIs(dispatcher, KatanaDispatcherCode.data(), KatanaDispatcherCode.size()))
		return;
	// slot 7 of the dispatcher's table, still the no-op?
	const u32 table = ReadMem32_nommu(((dispatcher + 6) & ~3) + 4 + 0x0e * 4);
	if (!inMainRam(table) || (table & 3) != 0)
		return;
	const u32 noOp = ReadMem32_nommu(table + 7 * 8);
	if (!inMainRam(noOp) || (noOp & 1) != 0 || ReadMem16_nommu(noOp) != 0x000b || ReadMem16_nommu(noOp + 2) != 0x0009)
		return;
	const u32 counterAddr = ReadMem32_nommu(ctx.r[15]);
	const u32 flagAddr = ReadMem32_nommu(ctx.r[15] + 4);
	if (!inMainRam(counterAddr) || !inMainRam(flagAddr) || ((counterAddr | flagAddr) & 3) != 0)
		return;
	u32 counter = ReadMem32_nommu(counterAddr);
	// short of the counter running out: the loop ends then by itself
	if (counter > 1 && ReadMem32_nommu(flagAddr) == ctx.r[14])
	{
		counter -= passTurns(katanaClock.turn, counter - 1, [&] { return ReadMem32_nommu(flagAddr) == ctx.r[14]; });
		WriteMem32_nommu(counterAddr, counter);
		katanaClock.restart();
	}
}

// The Katana library's wait for a flag to clear (Sonic Adventure 2, Crazy Taxi), calling an idle callback
// each turn, with a timeout on a counter, wherever a game has it. v is the loop's head:
//   v+00  mov.l @(a,PC),R3 ; mov.l @R3,R2 ; jsr @R2 ; mov.l @(4,R3),R4         cb.f(cb.arg), cb at a's literal
//   v+08  mov.l @(b,PC),R1 ; mov.l @R1,R3 ; mov.l @(c,PC),R0 ; mov.l @R0,R2 ;
//         mov.l @(d,PC),R1 ; add R3,R2 ; add #1,R2 ; mov.l @R1,R3 ; cmp/hi R2,R3 ; bf v+20
//                                                     *now > *start + *limit + 1 (b, c, d's literals): timed out
//   v+1c  (two instructions: the way out on the timeout)
//   v+20  mov.l @(e,PC),R3 ; mov.l @R3,R2 ; tst R2,R2 ; bf v                    on while *flag != 0 (e's literal)
// While the callback is the no-op (rts; nop), a turn reads RAM and writes only registers, the same values
// each turn; the flag and the counters change by interrupts only, which stop the skip.
struct CodeWord
{
	u16 value;
	u16 mask;
};
static constexpr u16 Exact = 0xffff, PcLiteral = 0xff00;	// mov.l @(disp,PC),Rn: any disp
static constexpr std::array<CodeWord, 20> KatanaCallbackWaitCode {{
	{ 0xd300, PcLiteral }, { 0x6232, Exact }, { 0x420b, Exact }, { 0x5431, Exact },
	{ 0xd100, PcLiteral }, { 0x6312, Exact }, { 0xd000, PcLiteral }, { 0x6202, Exact },
	{ 0xd100, PcLiteral }, { 0x323c, Exact }, { 0x7201, Exact }, { 0x6312, Exact }, { 0x3326, Exact }, { 0x8b01, Exact },
	{ 0, 0 }, { 0, 0 },
	{ 0xd300, PcLiteral }, { 0x6232, Exact }, { 0x2228, Exact }, { 0x8beb, Exact },
}};

static bool isKatanaCallbackWait(u32 v)
{
	for (size_t i = 0; i < KatanaCallbackWaitCode.size(); i++)
		if ((ReadMem16_nommu(v + i * 2) & KatanaCallbackWaitCode[i].mask) != KatanaCallbackWaitCode[i].value)
			return false;
	return true;
}

// what the mov.l @(disp,PC),Rn at pc loads
static u32 pcLiteral(u32 pc)
{
	return ReadMem32_nommu((pc & ~3u) + 4 + (ReadMem16_nommu(pc) & 0xff) * 4);
}

static TurnClock katanaCallbackClock;

static void DYNACALL katanaCallbackWaitSkip(u32 v)
{
	if (!katanaCallbackClock.steady() || Sh4cntx.interrupt_pend)
		return;
	const u32 cb = pcLiteral(v), start = pcLiteral(v + 0x08), limit = pcLiteral(v + 0x0c);
	const u32 now = pcLiteral(v + 0x10), flag = pcLiteral(v + 0x20);
	if (!inMainRam(cb) || !inMainRam(start) || !inMainRam(limit) || !inMainRam(now) || !inMainRam(flag)
			|| ((cb | start | limit | now | flag) & 3) != 0)
		return;
	// the callback, still the no-op?
	const u32 f = ReadMem32_nommu(cb);
	if (!inMainRam(f) || (f & 1) != 0 || ReadMem16_nommu(f) != 0x000b || ReadMem16_nommu(f + 2) != 0x0009)
		return;
	const auto waits = [&] {
		return ReadMem32_nommu(flag) != 0
				&& !(ReadMem32_nommu(now) > ReadMem32_nommu(start) + ReadMem32_nommu(limit) + 1);
	};
	passTurns(katanaCallbackClock.turn, ~0u, waits);
	katanaCallbackClock.restart();
}

// NBA 2K2 (USA), waiting for a frame counter to move on, with a 0.125 s timeout on the SH4's timer:
//   0c237612  [[a0] + 0x34] != 0 and [[a1] + 0x18] == [R12 + 0x28]: waits on
//   0c237624  else [R9 + 0x2c] is 1 or 2 and [[a2] + 0x10] == [R12 + 0x28]: waits on; else done
//   0c23763a  elapsed = time() - R14:R13, made a float bit by bit (most of a turn's time, 0c23dce0),
//             until elapsed > 0.125 s
// (a0, a1, a2: the loop's literals.) Nothing a turn reads changes but by an interrupt or the
// scheduler's events, and a turn writes nothing but below the stack. Its turns are not all alike (the
// conversion takes as long as elapsed has bits), so the last one's time stands for them.
static constexpr u32 Nba2k2Head = 0x0c237612;
static constexpr std::array<u16, 36> Nba2k2Code {
	0xd03b, 0x510d, 0x2118, 0x8904, 0xd03a, 0x5206, 0x51ca, 0x3210, 0x890a, 0x509b,
	0x8801, 0x8902, 0x509b, 0x8802, 0x8b27, 0xd035, 0x51ca, 0x5204, 0x3210, 0x8b22,
	0xd02c, 0xd42c, 0x400b, 0x0009, 0x6403, 0xd031, 0x0008, 0x6513, 0x34da, 0x35ea,
	0x400b, 0x0009, 0xc72f, 0xf108, 0xf015, 0x8bdb,
};
static constexpr u32 Nba2k2A0 = 0x0c237700, Nba2k2A1 = 0x0c237704, Nba2k2A2 = 0x0c237708;
static constexpr u32 Nba2k2Time = 0x0c2376ec, Nba2k2Convert = 0x0c23770c;	// the functions' literals
static constexpr std::array<u16, 40> Nba2k2TimeCode {
	0x5144, 0x2f86, 0x2f96, 0x2118, 0x8905, 0x6142, 0x5241, 0x6013, 0x6123, 0xa019,
	0x0009, 0x6842, 0x5941, 0xd20d, 0xd70d, 0x6322, 0x5176, 0x6617, 0x6122, 0x3310,
	0x8bf9, 0x6133, 0x6233, 0x4200, 0x322a, 0x6213, 0x6363, 0xe100, 0x6413, 0x213b,
	0x0008, 0x224b, 0x318a, 0x329a, 0x6013, 0x6123, 0x69f6, 0x68f6, 0x000b, 0x0009,
};
static constexpr std::array<u16, 21> Nba2k2ConvertCode {
	0x2558, 0x8b00, 0x2448, 0xd209, 0xf08d, 0x890c, 0xe101, 0x2149, 0x2118, 0x8901,
	0xf128, 0xf010, 0x4501, 0x4425, 0x2558, 0x8b00, 0x2448, 0x7204, 0x8bf2, 0x000b, 0x0009,
};

// the word at a, if it is in main RAM: read straight from it, not through the address space's handlers
// (asked many times a second while a game waits)
static bool mainRamWord(u32 a, u32& value)
{
	if ((a & 3) != 0 || (a & 0x1C000000) != 0x0C000000)
		return false;
	value = *(const u32 *)&mem_b[a & RAM_MASK];
	return true;
}

static bool nba2k2Waits()
{
	const Sh4Context& ctx = Sh4cntx;
	u32 target, a, v;
	if (!mainRamWord(ctx.r[12] + 0x28, target))
		return false;
	if (mainRamWord(Nba2k2A0, a) && mainRamWord(a + 0x34, v) && v != 0
			&& mainRamWord(Nba2k2A1, a) && mainRamWord(a + 0x18, v) && v == target)
		return true;
	u32 state;
	return mainRamWord(ctx.r[9] + 0x2c, state) && (state == 1 || state == 2)
			&& mainRamWord(Nba2k2A2, a) && mainRamWord(a + 0x10, v) && v == target;
}

static u64 nba2k2Last;

static void DYNACALL nba2k2Skip(u32 vaddr)
{
	// a turn just went by: the time since the last call here
	const u64 now = sh4Now();
	const u64 took = now - nba2k2Last;
	nba2k2Last = now;
	if (took > 100000 || Sh4cntx.interrupt_pend || !nba2k2Waits())
		return;
	passTurns((u32)took, ~0u, nba2k2Waits);
	nba2k2Last = sh4Now();
}

Hook hookFor(const RuntimeBlockInfo *block)
{
	if (mmu_enabled())
		return nullptr;
	if (block->vaddr == Nba2k2Head && codeIs(Nba2k2Head, Nba2k2Code.data(), Nba2k2Code.size())
			&& codeIs(ReadMem32_nommu(Nba2k2Time), Nba2k2TimeCode.data(), Nba2k2TimeCode.size())
			&& codeIs(ReadMem32_nommu(Nba2k2Convert), Nba2k2ConvertCode.data(), Nba2k2ConvertCode.size()))
	{
		NOTICE_LOG(DYNAREC, "Wait loop at %08x (NBA 2K2): skipped while waiting", block->vaddr);
		return nba2k2Skip;
	}
	if (inMainRam(block->vaddr) && (block->vaddr & 1) == 0
			&& codeIs(block->vaddr, KatanaWaitCode.data(), KatanaWaitCode.size()))
	{
		NOTICE_LOG(DYNAREC, "Wait loop at %08x (the Katana library's vblank wait): skipped while waiting", block->vaddr);
		return katanaWaitSkip;
	}
	if (inMainRam(block->vaddr) && (block->vaddr & 1) == 0 && isKatanaCallbackWait(block->vaddr))
	{
		NOTICE_LOG(DYNAREC, "Wait loop at %08x (the Katana library's callback wait): skipped while waiting", block->vaddr);
		return katanaCallbackWaitSkip;
	}
	return nullptr;
}

}
