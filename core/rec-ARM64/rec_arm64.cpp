/*
	Copyright 2019 flyinghead

	This file is part of reicast.

    reicast is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 2 of the License, or
    (at your option) any later version.

    reicast is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with reicast.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "types.h"

#if FEAT_SHREC == DYNAREC_JIT && HOST_CPU == CPU_ARM64

#ifndef _M_ARM64
#include <unistd.h>
#endif
#include <algorithm>
#include <array>
#include <map>
#include <set>

#include <aarch64/macro-assembler-aarch64.h>
using namespace vixl::aarch64;

//#define NO_BLOCK_LINKING

#include "hw/sh4/sh4_opcode_list.h"

#include "hw/sh4/sh4_mmr.h"
#include "hw/sh4/sh4_interrupts.h"
#include "arm64_unwind.h"
#include "hw/sh4/sh4_core.h"
#include "hw/sh4/dyna/ngen.h"
#include "hw/sh4/sh4_mem.h"
#include "hw/sh4/sh4_rom.h"
#include "arm64_regalloc.h"
#include "hw/mem/addrspace.h"
#include "oslib/virtmem.h"
#include "emulator.h"
#include "stdclass.h"
#include "cfg/option.h"
#include "cfg/game_defaults.h"
#include "hw/sh4/dyna/waitloops.h"

struct DynaRBI : RuntimeBlockInfo
{
	DynaRBI(Sh4Context& sh4ctx, Sh4CodeBuffer& codeBuffer)
	: sh4ctx(sh4ctx), codeBuffer(codeBuffer) {}
	u32 Relink() override;
#ifdef FLYCAST_A35_FIGHT_JIT
	Condition exitFlags = al;
	u8 delayedT = 29; // register tested by the relinkable exit
	bool dynamicLink = false;
	bool inlineDispatch = false;
	bool geometryRegion = false;
	u32 forwardPairEntry = 0;
	// Self-loop block: offsets from the start of the block's code.
	// loopEdgeOffset is the one instruction that is patched when the block
	// is linked to or unlinked from itself. 0 if not a self-loop block.
	u32 loopEdgeOffset = 0;
	u32 loopLeaveOffset = 0;
#endif

private:
	Sh4Context& sh4ctx;
	Sh4CodeBuffer& codeBuffer;
};

static u64 jmp_stack;
static Arm64UnwindInfo unwinder;

// The main loop and all its blocks, including precompiled blocks and
// fault stubs, must agree for the entire lifetime of this code cache.
#ifdef FLYCAST_A35_FIGHT_JIT
static bool pinFr;
static bool pinInt;

// Saving volatile lanes at C calls can cost more than a game's FR
// traffic. Use measured defaults and allow an explicit override.
static bool usePinnedFr()
{
	if (mmu_enabled())
		return false;
	if (config::Sh4PinFr != -1)
		return config::Sh4PinFr == 1;
	return config::defaultPinFr(settings.content.gameId);
}
#else
static constexpr bool pinFr = false;
static constexpr bool pinInt = false;
#endif

#ifdef FLYCAST_A35_FIGHT_JIT
// Self-loop statistics. Blocks are counted when compiled. Iterations are
// counted by generated code when Sh4SelfLoops is 2.
struct SelfLoopStats
{
	u64 candidates;		// blocks whose conditional branch targets their own start
	u64 compiled;		// compiled as in-register loops
	u64 notEligible;	// unprotected page, temp block, cycle count, size
	u64 rejected[6];	// by RegAlloc::LoopPlanResult
	u64 pinnedRegs;		// sum over compiled loop blocks
	u64 iterations;		// back edges taken with registers kept
};
static SelfLoopStats selfLoopStats;

void dumpArm64SelfLoopStats(FILE *file)
{
	const SelfLoopStats& s = selfLoopStats;
	fprintf(file, "selfloops: candidates %llu compiled %llu not_eligible %llu bad_op %llu control_reg %llu"
			" too_many_gregs %llu too_many_fregs %llu pinned_regs %llu iterations %llu\n",
			(unsigned long long)s.candidates, (unsigned long long)s.compiled, (unsigned long long)s.notEligible,
			(unsigned long long)s.rejected[1], (unsigned long long)s.rejected[2], (unsigned long long)s.rejected[3],
			(unsigned long long)s.rejected[4], (unsigned long long)s.pinnedRegs, (unsigned long long)s.iterations);
}
#endif

#ifdef FLYCAST_A35_FIGHT_JIT
namespace
{
constexpr u32 geometryHead = 0x8c101bc4;
constexpr u32 geometryEnd = 0x8c101c7c;
constexpr size_t geometryBlockCount = 18;
constexpr u32 geometryInstructionCount = 126;
constexpr std::array<Sh4RegType, 3> geometryRegisters{ reg_r4, reg_r6, reg_r14 };

bool isGeometryPC(u32 pc)
{
	return pc >= geometryHead && pc < geometryEnd && (pc & 1) == 0;
}

bool geometryOptionsAllowed()
{
	return !mmu_enabled() && usesCycleRegister() && !config::Sh4FollowBranches
			&& !config::Sh4IdleSkip && settings.content.gameId == "RDC-0140";
}

std::array<u32, 2> geometrySuccessors(const RuntimeBlockInfo& block)
{
	if (block.BlockType == BET_StaticJump)
		return { block.BranchBlock, NullAddress };
	if (BET_GET_CLS(block.BlockType) == BET_CLS_COND)
		return { block.BranchBlock, block.NextBlock };
	return { NullAddress, NullAddress };
}

using GeometryBlocks = std::vector<std::unique_ptr<RuntimeBlockInfo>>;

GeometryBlocks decodeGeometryRegion(const RuntimeBlockInfo& entry)
{
	GeometryBlocks blocks;
	std::vector<u32> pending{ geometryHead };
	for (size_t i = 0; i < pending.size(); ++i)
	{
		if (pending.size() > 32)
			return {};
		auto block = std::make_unique<RuntimeBlockInfo>();
		if (!block->Setup(pending[i], entry.fpu_cfg))
			return {};
		// Setup registered this temporary decode on the code page. The real
		// entry keeps that page protected; the temporary object owns no link.
		block->Discard();
		if (!block->read_only || block->vaddr + block->sh4_code_size > geometryEnd)
			continue;
		for (u32 next : geometrySuccessors(*block))
			if (isGeometryPC(next) && std::find(pending.begin(), pending.end(), next) == pending.end())
				pending.push_back(next);
		blocks.push_back(std::move(block));
	}

	// All decoded nodes are reachable from the head. Retain the ones that
	// can also reach the head, leaving the other successors as side exits.
	std::set<u32> returning{ geometryHead };
	size_t previous;
	do
	{
		previous = returning.size();
		for (const auto& block : blocks)
			for (u32 next : geometrySuccessors(*block))
				if (returning.count(next) != 0)
					returning.insert(block->vaddr);
	} while (returning.size() != previous);
	blocks.erase(std::remove_if(blocks.begin(), blocks.end(), [&returning](const auto& block) {
		return returning.count(block->vaddr) == 0;
	}), blocks.end());
	std::sort(blocks.begin(), blocks.end(), [](const auto& a, const auto& b) { return a->vaddr < b->vaddr; });

	u32 instructions = 0;
	for (const auto& block : blocks)
	{
		if (!Arm64RegAlloc::CanPinRegionRegisters(*block, geometryRegisters))
		{
			NOTICE_LOG(DYNAREC, "SH4 geometry region cannot carry registers through %08x", block->vaddr);
			return {};
		}
		instructions += block->guest_opcodes;
	}
	if (blocks.size() != geometryBlockCount || instructions != geometryInstructionCount
			|| blocks.front()->vaddr != geometryHead || blocks.back()->vaddr != geometryEnd - 4)
	{
		NOTICE_LOG(DYNAREC, "SH4 geometry region shape differs: %zu blocks, %u instructions", blocks.size(), instructions);
		return {};
	}
	return blocks;
}

// Fingerprint the architectural registers and store queues. The PC is
// passed explicitly because ordinary links need not keep its memory copy.
u64 guestStateFingerprint(const Sh4Context *ctx)
{
	u64 hash = 14695981039346656037ull;
	const auto mix = [&hash](const void *data, size_t size) {
		const u8 *bytes = static_cast<const u8 *>(data);
		for (size_t i = 0; i < size; ++i)
			hash = (hash ^ bytes[i]) * 1099511628211ull;
	};
	mix(ctx, offsetof(Sh4Context, pc));
	const u32 sr = ctx->sr.getFull();
	mix(&sr, sizeof(sr));
	mix(&ctx->fpscr, sizeof(ctx->fpscr));
	return hash;
}

// Compare separate savestate replays so that each MMIO and FIFO operation
// happens once. The first hot geometry PC is the trigger for both audits.
void auditGeometryBlock(u32 pc, s32 cycles, const Sh4Context *ctx)
{
	constexpr unsigned maxSamples = 256;
	static unsigned sample = 0;
	if (sample == maxSamples || (sample == 0 && pc != geometryHead))
		return;
	NOTICE_LOG(DYNAREC, "SH4 geometry audit %u pc=%08x cycles=%d state=%016llx",
			++sample, pc, cycles, (unsigned long long)guestStateFingerprint(ctx));
}

int forwardPairMode()
{
#ifndef NO_BLOCK_LINKING
	if (usesCycleRegister() && !mmu_enabled() && config::Sh4SelfLoops == 0 && config::Sh4GeometryRegion == 0)
		return config::Sh4ForwardPairs;
#endif
	return 0;
}

void auditForwardPairBlock(u32 pc, s32 cycles, const Sh4Context *ctx, unsigned paired)
{
	struct Checkpoint
	{
		u32 pc;
		s32 cycles;
		u64 state;
		unsigned paired;
	};
	static std::array<Checkpoint, 1024> trace;
	static size_t count = 0;
	if (count == trace.size() || (count == 0 && pc != geometryHead))
		return;
	trace[count++] = { pc, cycles, guestStateFingerprint(ctx), paired };
	if (count != trace.size())
		return;

	// A burst of per-block messages can overrun the Android log socket.
	const std::string path = get_writable_data_path("forward-pair-audit.txt");
	const std::string partial = path + ".part";
	FILE *file = fopen(partial.c_str(), "w");
	if (file != nullptr)
	{
		for (size_t i = 0; i < trace.size(); ++i)
		{
			const auto& row = trace[i];
			fprintf(file, "SH4 forward pair audit %zu pc=%08x cycles=%d state=%016llx paired=%u\n",
					i + 1, row.pc, row.cycles, (unsigned long long)row.state, row.paired);
		}
		if (fclose(file) == 0 && std::rename(partial.c_str(), path.c_str()) == 0)
			return;
	}
	WARN_LOG(DYNAREC, "Could not save forward-pair audit to %s", path.c_str());
}
}
#endif

static void (*mainloop)(void *context);
static void (*handleException)();

struct DynaCode;

static DynaCode *arm64_intc_sched;
static DynaCode *arm64_no_update;
static DynaCode *blockCheckFail;
static DynaCode *checkBlockAddr;
static DynaCode *checkBlockFpu;
static DynaCode *linkBlockGenericStub;
static DynaCode *linkBlockBranchStub;
static DynaCode *linkBlockNextStub;
static DynaCode *writeStoreQueue32;
static DynaCode *writeStoreQueue64;

#ifdef FLYCAST_A35
enum AuditPass { PreloadLiveIns = 1, ColdScheduler = 2, InlineDispatch = 4, SimpleCodegen = 8 };

static bool useAuditJit(AuditPass pass)
{
#ifdef FLYCAST_A35_FIGHT_JIT
	return (config::Sh4AuditJit.get() & pass) != 0;
#else
	return false;
#endif
}

#ifndef STRICT_MODE
static bool useFastVector()
{
#ifdef FLYCAST_A35_FIGHT_JIT
#if defined(LIBRETRO) && defined(NO_REND)
	// host tests: FLYCAST_LR_FAST_VECTOR_ALL for every game
	static const bool allGamesEnv = getenv("FLYCAST_LR_FAST_VECTOR_ALL") != nullptr;
	if (allGamesEnv)
		return config::Sh4FastVector;
#endif
	// single precision fipr/ftrv: not exact, so only where it was measured (DoA2) unless asked for every game
	return config::Sh4FastVector && (config::Sh4FastVectorAllGames || settings.content.gameId == "RDC-0140");
#else
	return false;
#endif
}
#endif

static DynaCode *fastBlockDispatch;
static DynaCode *slowReads[4];
static DynaCode *slowWrites[4];
#endif

#ifdef FLYCAST_A35_FIGHT_JIT
// Index by Rt so a rewritten access can also target a fixed register.
static DynaCode *slowReadToGpr[3][26];
static DynaCode *slowReadToFpr[20];
static DynaCode *slowReadToFprPair[20];
struct QueueStoreStub
{
	DynaCode *fromAddress;  // w0 contains the guest address
	DynaCode *fromShift;    // x7 already contains the area
};
static QueueStoreStub writeStoreQueueFromFpr[2][20];
static QueueStoreStub writeStoreQueueFromGpr[26];
static QueueStoreStub writeStoreQueueChecked[2];
#endif

#ifdef FLYCAST_A35_JIT_MAP
static u32 fastmemFaults[2][32];

void dumpArm64FastmemFaults(FILE *file)
{
	for (unsigned area = 0; area < 32; ++area)
		if (fastmemFaults[0][area] != 0 || fastmemFaults[1][area] != 0)
			fprintf(file, "fastmem: %08X:%u:%u\n", area << 24,
					fastmemFaults[0][area], fastmemFaults[1][area]);
}
#endif

static void jitWriteProtect(Sh4CodeBuffer &codeBuffer, bool enable)
{
#ifdef TARGET_IPHONE
    if (enable)
    	virtmem::region_set_exec(codeBuffer.getBase(), codeBuffer.getSize());
    else
    	virtmem::region_unlock(codeBuffer.getBase(), codeBuffer.getSize());
#else
    JITWriteProtect(enable);
#endif
}

static void interpreter_fallback(Sh4Context *ctx, u16 op, OpCallFP *oph, u32 pc)
{
	try {
		oph(ctx, op);
	} catch (SH4ThrownException& ex) {
		if (pc & 1)
		{
			// Delay slot
			AdjustDelaySlotException(ex);
			pc--;
		}
		Do_Exception(pc, ex.expEvn);
		handleException();
	}
}

static void do_sqw_mmu_no_ex(u32 addr, Sh4Context *ctx, u32 pc)
{
	try {
		ctx->doSqWrite(addr, ctx);
	} catch (SH4ThrownException& ex) {
		if (pc & 1)
		{
			// Delay slot
			AdjustDelaySlotException(ex);
			pc--;
		}
		Do_Exception(pc, ex.expEvn);
		handleException();
	}
}

class Arm64Assembler : public MacroAssembler
{
	typedef void (MacroAssembler::*Arm64Op_RRO)(const Register&, const Register&, const Operand&);
	typedef void (MacroAssembler::*Arm64Op_RROF)(const Register&, const Register&, const Operand&, enum FlagsUpdate);
	typedef void (MacroAssembler::*Arm64Fop_RRR)(const VRegister&, const VRegister&, const VRegister&);

public:
	Arm64Assembler(Sh4Context& sh4ctx, Sh4CodeBuffer& codeBuffer)
	: Arm64Assembler(sh4ctx, codeBuffer, codeBuffer.get()) { }

	Arm64Assembler(Sh4Context& sh4ctx, Sh4CodeBuffer& codeBuffer, void *buffer)
	: MacroAssembler((u8 *)buffer, codeBuffer.getFreeSpace()), regalloc(this), sh4ctx(sh4ctx), codeBuffer(codeBuffer)
	{
		call_regs.push_back((const WRegister*)&w0);
		call_regs.push_back((const WRegister*)&w1);
		call_regs.push_back((const WRegister*)&w2);
		call_regs.push_back((const WRegister*)&w3);
		call_regs.push_back((const WRegister*)&w4);
		call_regs.push_back((const WRegister*)&w5);
		call_regs.push_back((const WRegister*)&w6);
		call_regs.push_back((const WRegister*)&w7);

		call_regs64.push_back((const XRegister*)&x0);
		call_regs64.push_back((const XRegister*)&x1);
		call_regs64.push_back((const XRegister*)&x2);
		call_regs64.push_back((const XRegister*)&x3);
		call_regs64.push_back((const XRegister*)&x4);
		call_regs64.push_back((const XRegister*)&x5);
		call_regs64.push_back((const XRegister*)&x6);
		call_regs64.push_back((const XRegister*)&x7);

		call_fregs.push_back(&s0);
		call_fregs.push_back(&s1);
		call_fregs.push_back(&s2);
		call_fregs.push_back(&s3);
		call_fregs.push_back(&s4);
		call_fregs.push_back(&s5);
		call_fregs.push_back(&s6);
		call_fregs.push_back(&s7);
	}

	void binaryOp_RRO(shil_opcode* op, Arm64Op_RRO arm_op, Arm64Op_RROF arm_op2)
	{
		Operand op3 = Operand(0);
		if (op->rs2.is_imm())
		{
			op3 = Operand(op->rs2._imm);
		}
		else if (op->rs2.is_r32i())
		{
			op3 = Operand(regalloc.MapRegister(op->rs2));
		}
		if (arm_op != NULL)
			((*this).*arm_op)(regalloc.MapRegister(op->rd), regalloc.MapRegister(op->rs1), op3);
		else
			((*this).*arm_op2)(regalloc.MapRegister(op->rd), regalloc.MapRegister(op->rs1), op3, LeaveFlags);
	}

	void binaryFop(shil_opcode* op, Arm64Fop_RRR arm_op)
	{
		VRegister reg1;
		VRegister reg2;
		if (op->rs1.is_imm())
		{
			Fmov(s0, reinterpret_cast<f32&>(op->rs1._imm));
			reg1 = s0;
		}
		else
		{
			reg1 = regalloc.MapVRegister(op->rs1);
		}
		if (op->rs2.is_imm())
		{
			Fmov(s1, reinterpret_cast<f32&>(op->rs2._imm));
			reg2 = s1;
		}
		else
		{
			reg2 = regalloc.MapVRegister(op->rs2);
		}
		((*this).*arm_op)(regalloc.MapVRegister(op->rd), reg1, reg2);
	}

	// Integer source operand: the allocated host register, or the
	// immediate materialised in the given scratch register.
	Register intOperand(const shil_param& param, const Register& scratch)
	{
		if (param.is_imm())
		{
			Mov(scratch, param.imm_value());
			return scratch;
		}
		return regalloc.MapRegister(param);
	}

	const Register& GenMemAddr(const shil_opcode& op, const Register* raddr = NULL)
	{
		const Register* ret_reg = raddr == NULL ? &w0 : raddr;

		if (op.rs3.is_imm())
		{
			if (regalloc.IsAllocg(op.rs1))
				Add(*ret_reg, regalloc.MapRegister(op.rs1), op.rs3._imm);
			else
			{
				Ldr(*ret_reg, sh4_context_mem_operand(op.rs1._reg));
				Add(*ret_reg, *ret_reg, op.rs3._imm);
			}
		}
		else if (op.rs3.is_r32i())
		{
			if (regalloc.IsAllocg(op.rs1) && regalloc.IsAllocg(op.rs3))
				Add(*ret_reg, regalloc.MapRegister(op.rs1), regalloc.MapRegister(op.rs3));
			else
			{
				Ldr(*ret_reg, sh4_context_mem_operand(op.rs1._reg));
				Ldr(w7, sh4_context_mem_operand(op.rs3._reg));
				Add(*ret_reg, *ret_reg, w7);
			}
		}
		else if (!op.rs3.is_null())
		{
			die("invalid rs3");
		}
		else if (op.rs1.is_reg())
		{
			if (regalloc.IsAllocg(op.rs1))
			{
				if (raddr == NULL)
					ret_reg = &regalloc.MapRegister(op.rs1);
				else
					Mov(*ret_reg, regalloc.MapRegister(op.rs1));
			}
			else
			{
				Ldr(*ret_reg, sh4_context_mem_operand(op.rs1._reg));
			}
		}
		else
		{
			verify(op.rs1.is_imm());
			Mov(*ret_reg, op.rs1._imm);
		}

		return *ret_reg;
	}

#if defined(FLYCAST_A35) && !defined(STRICT_MODE)
	static VRegister frLane(const shil_param& vector, unsigned i)
	{
		verify(vector._reg >= reg_fr_0 && vector._reg + 3 <= reg_fr_15);
		return VRegister(S8 + vector._reg - reg_fr_0 + i, 32);
	}

	void loadFrVector(const shil_param& vector, const VRegister& dest)
	{
		// Deadcast's two independent pairs, then concatenate.
		Zip1(dest.V2S(), frLane(vector, 0).V2S(), frLane(vector, 1).V2S());
		Zip1(v7.V2S(), frLane(vector, 2).V2S(), frLane(vector, 3).V2S());
		Ins(dest.V2D(), 1, v7.V2D(), 0);
	}

	bool gatherVector(const shil_param& param, const VRegister& result)
	{
		std::array<VRegister, 4> lanes{NoVReg, NoVReg, NoVReg, NoVReg};
		unsigned cached = 0;
		for (unsigned i = 0; i < lanes.size(); ++i)
		{
			eFReg host;
			if (regalloc.cachedFloat(static_cast<Sh4RegType>(param._reg + i), param.version[i], host))
			{
				lanes[i] = VRegister(host, 32);
				++cached;
			}
		}
		if (cached < 2)
			return false;

		unsigned first = 1;
		if (!lanes[0].IsValid() && !lanes[1].IsValid())
		{
			Ldr(result.D(), sh4_context_mem_operand(param._reg));
			first = 2;
		}
		else if (lanes[0].IsValid())
			Fmov(result.S(), lanes[0]);
		else
			Ldr(result.S(), sh4_context_mem_operand(param._reg));

		for (unsigned i = first; i < lanes.size(); ++i)
		{
			if (!lanes[i].IsValid())
			{
				Ldr(s2, sh4_context_mem_operand(static_cast<Sh4RegType>(param._reg + i)));
				lanes[i] = s2;
			}
			Ins(result.V4S(), i, lanes[i].V4S(), 0);
		}
		return true;
	}
#endif

	void emitBlockOps(RuntimeBlockInfo *block, bool optimise, bool keepBranchState, bool region)
	{
		for (size_t i = 0; i < block->oplist.size(); i++)
		{
			shil_opcode& op  = block->oplist[i];
#ifdef FLYCAST_A35_FIGHT_JIT
			// Memory handlers and host faults may need the architectural state.
			if (region && (op.op == shop_readm || op.op == shop_writem || op.op == shop_pref))
				regalloc.LoopWriteback();
#endif
#ifdef FLYCAST_A35_JIT_MAP
			op.host_offs = GetBuffer()->GetCursorOffset();
#endif
#if defined(FLYCAST_A35) && !defined(STRICT_MODE)
			bool vectorInput0 = false;
			bool vectorInput1 = false;
#ifdef FLYCAST_A35_FIGHT_JIT
			if (pinFr && op.op == shop_fipr)
			{
				loadFrVector(op.rs1, v0);
				vectorInput0 = true;
				if (op.rs1._reg != op.rs2._reg)
				{
					loadFrVector(op.rs2, v1);
					vectorInput1 = true;
				}
			}
			else if (!pinFr && config::Sh4VectorLanes && !mmu_enabled())
			{
				// Wide destinations flush their scalar mappings at OpBegin, so
				// gather any live inputs while those mappings are still valid.
				if (op.op == shop_fipr || op.op == shop_ftrv)
					vectorInput0 = gatherVector(op.rs1, v0);
				if (op.op == shop_fipr && op.rs1._reg != op.rs2._reg)
					vectorInput1 = gatherVector(op.rs2, v1);
			}
#endif
#endif
#ifdef FLYCAST_A35_FIGHT_JIT
			const bool writeBranchRegister = keepBranchState && (op.op == shop_jcond || op.op == shop_jdyn);
			regalloc.OpBegin(&op, i, !writeBranchRegister);
#else
			regalloc.OpBegin(&op, i);
#endif

			switch (op.op)
			{
			case shop_ifb:	// Interpreter fallback
				if (op.rs1._imm)	// if NeedPC()
				{
					Mov(w2, op.rs2._imm);
					Str(w2, sh4_context_mem_operand(&sh4ctx.pc));
				}

				Mov(x0, x28);
				Mov(w1, op.rs3._imm);
				if (!mmu_enabled())
				{
					GenCallRuntime(OpDesc[op.rs3._imm]->oph);
				}
				else
				{
					Mov(x2, reinterpret_cast<uintptr_t>(*OpDesc[op.rs3._imm]->oph));	// op handler
					Mov(w3, block->vaddr + op.guest_offs - (op.delay_slot ? 1 : 0));	// pc

					GenCallRuntime(interpreter_fallback);
				}

				break;

			case shop_jcond:
			case shop_jdyn:
				{
#ifdef FLYCAST_A35_FIGHT_JIT
					if (writeBranchRegister)
					{
						if (op.op == shop_jcond && !region && op.rs1.is_r32i()
								&& op.rs1._reg == reg_sr_T && op.rs2.is_null() && regalloc.PinDelayedT())
							static_cast<DynaRBI *>(block)->delayedT = regalloc.MapRegister(op.rs1).GetCode();
						else if (op.rs2.is_imm())
							Add(w29, regalloc.MapRegister(op.rs1), op.rs2._imm);
						else
							Mov(w29, regalloc.MapRegister(op.rs1));
						break;
					}
#endif
					const Register rd = regalloc.MapRegister(op.rd);
					if (op.rs2.is_imm())
						Add(rd, regalloc.MapRegister(op.rs1), op.rs2._imm);
					else
						Mov(rd, regalloc.MapRegister(op.rs1));
					// Save it for the branching at the end of the block
					Mov(w29, rd);
				}
				break;

			case shop_mov32:
				verify(op.rd.is_reg());
				verify(op.rs1.is_reg() || op.rs1.is_imm());

#ifdef FLYCAST_A35_FIGHT_JIT
				if ((op.rs1.is_reg() || op.rs1._imm == 0) && regalloc.CanStoreResult(op.rd))
				{
					const auto slot = sh4_context_mem_operand(op.rd._reg);
					if (op.rs1.is_imm())
						Str(wzr, slot);
					else if (regalloc.IsAllocf(op.rs1))
						Str(regalloc.MapVRegister(op.rs1), slot);
					else
						Str(regalloc.MapRegister(op.rs1), slot);
					regalloc.StoredResult(op.rd);
					break;
				}
#endif
				if (regalloc.IsAllocf(op.rd))
				{
					const VRegister rd = regalloc.MapVRegister(op.rd);
					if (op.rs1.is_imm())
						Fmov(rd, reinterpret_cast<f32&>(op.rs1._imm));
					else if (regalloc.IsAllocf(op.rs1))
						Fmov(rd, regalloc.MapVRegister(op.rs1));
					else
						Fmov(rd, regalloc.MapRegister(op.rs1));
				}
				else
				{
					const Register rd = regalloc.MapRegister(op.rd);
					if (op.rs1.is_imm())
						Mov(rd, op.rs1._imm);
					else if (regalloc.IsAllocg(op.rs1))
						Mov(rd, regalloc.MapRegister(op.rs1));
					else
						Fmov(rd, regalloc.MapVRegister(op.rs1));
				}
				break;

			case shop_mov64:
				{
					verify(op.rd.is_reg());
					verify(op.rs1.is_reg() || op.rs1.is_imm());

#ifdef FLYCAST_A35_FIGHT_JIT
					if (regalloc.IsAllocf(op.rs1) && regalloc.CanStoreResult(op.rd))
					{
						// DR/XD lanes are consecutive 32-bit slots within STP range.
						Stp(regalloc.MapVRegister(op.rs1, 0), regalloc.MapVRegister(op.rs1, 1),
								sh4_context_mem_operand(op.rd._reg));
						regalloc.StoredResult(op.rd);
						break;
					}
#endif
					if (!regalloc.IsAllocf(op.rd))
					{
						verify(!regalloc.IsAllocf(op.rs1));
						shil_param_to_host_reg(op.rs1, x6);
						host_reg_to_shil_param(op.rd, x6);
					}
					else
					{
						const VRegister& rd0 = regalloc.MapVRegister(op.rd, 0);
						const VRegister& rs0 = regalloc.MapVRegister(op.rs1, 0);
						const VRegister& rd1 = regalloc.MapVRegister(op.rd, 1);
						const VRegister& rs1 = regalloc.MapVRegister(op.rs1, 1);
						if (rd0.Is(rs1))
						{
							Fmov(w0, rd0);
							Fmov(rd0, rs0);
							Fmov(rd1, w0);
						}
						else
						{
							if (!rd0.Is(rs0))
								Fmov(rd0, rs0);
							if (!rd1.Is(rs1))
								Fmov(rd1, rs1);
						}
					}
				}
				break;

			case shop_readm:
				GenReadMemory(op, i, optimise);
				break;

			case shop_writem:
				GenWriteMemory(op, i, optimise);
				break;

			case shop_sync_sr:
#ifdef FLYCAST_A35_FIGHT_JIT
				if (settings.platform.isArcade() && !mmu_enabled())
				{
					emitSyncSr();
					break;
				}
#endif
				GenCallRuntime(UpdateSR, FrCall::Light);
				break;
			case shop_sync_fpscr:
#ifdef FLYCAST_A35_FIGHT_JIT
				if (settings.platform.isArcade() && !mmu_enabled())
				{
					emitSyncFpscr();
					break;
				}
#endif
				Mov(x0, x28);
				GenCallRuntime(Sh4Context::UpdateFPSCR);
				break;

			case shop_swaplb:
				{
					const Register rs1 = regalloc.MapRegister(op.rs1);
					const Register rd = regalloc.MapRegister(op.rd);
					Mov(w1, Operand(rs1, LSR, 16));
					Rev16(rd, rs1);
					Bfi(rd, w1, 16, 16);
				}
				break;

			case shop_neg:
				Neg(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1));
				break;
			case shop_not:
				Mvn(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1));
				break;

			case shop_and:
				binaryOp_RRO(&op, &MacroAssembler::And, NULL);
				break;
			case shop_or:
				binaryOp_RRO(&op, &MacroAssembler::Orr, NULL);
				break;
			case shop_xor:
				binaryOp_RRO(&op, &MacroAssembler::Eor, NULL);
				break;
			case shop_add:
#ifdef FLYCAST_A35
				if (op.rs2.is_imm() && static_cast<s32>(op.rs2._imm) < 0)
				{
					Sub(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1),
							-static_cast<s64>(static_cast<s32>(op.rs2._imm)));
					break;
				}
#endif
				binaryOp_RRO(&op, NULL, &MacroAssembler::Add);
				break;
			case shop_sub:
				binaryOp_RRO(&op, NULL, &MacroAssembler::Sub);
				break;
			case shop_shl:
				if (op.rs2.is_imm())
					Lsl(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1), op.rs2._imm);
				else if (op.rs2.is_reg())
					Lsl(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1), regalloc.MapRegister(op.rs2));
				break;
			case shop_shr:
				if (op.rs2.is_imm())
					Lsr(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1), op.rs2._imm);
				else if (op.rs2.is_reg())
					Lsr(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1), regalloc.MapRegister(op.rs2));
				break;
			case shop_sar:
				if (op.rs2.is_imm())
					Asr(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1), op.rs2._imm);
				else if (op.rs2.is_reg())
					Asr(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1), regalloc.MapRegister(op.rs2));
				break;
			case shop_ror:
				if (op.rs2.is_imm())
					Ror(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1), op.rs2._imm);
				else if (op.rs2.is_reg())
					Ror(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1), regalloc.MapRegister(op.rs2));
				break;

			case shop_adc:
				{
					Register reg1;
					Operand op2 = Operand(0);
					Register reg3;
					if (op.rs1.is_imm())
					{
						Mov(w0, op.rs1.imm_value());
						reg1 = w0;
					}
					else
					{
						reg1 = regalloc.MapRegister(op.rs1);
					}
					if (op.rs2.is_imm())
						op2 = Operand(op.rs2.imm_value());
					else
						op2 = regalloc.MapRegister(op.rs2);
					if (op.rs3.is_imm())
					{
						Mov(w1, op.rs3.imm_value());
						reg3 = w1;
					}
					else
					{
						reg3 = regalloc.MapRegister(op.rs3);
					}
					Cmp(reg3, 1);	// C = rs3
					Adcs(regalloc.MapRegister(op.rd), reg1, op2); // (C,rd)=rs1+rs2+rs3(C)
					Cset(regalloc.MapRegister(op.rd2), cs);	// rd2 = C
				}
				break;
			case shop_sbc:
				{
					Register reg1;
					Operand op2 = Operand(0);
					Operand op3 = Operand(0);
					if (op.rs1.is_imm())
					{
						Mov(w0, op.rs1.imm_value());
						reg1 = w0;
					}
					else
					{
						reg1 = regalloc.MapRegister(op.rs1);
					}
					if (op.rs2.is_imm())
						op2 = Operand(op.rs2.imm_value());
					else
						op2 = regalloc.MapRegister(op.rs2);
					if (op.rs3.is_imm())
						op3 = Operand(op.rs3.imm_value());
					else
						op3 = regalloc.MapRegister(op.rs3);
					Cmp(wzr, op3);	// C = ~rs3
					Sbcs(regalloc.MapRegister(op.rd), reg1, op2); // (C,rd) = rs1 - rs2 - ~rs3(C)
					Cset(regalloc.MapRegister(op.rd2), cc);	// rd2 = ~C
				}
				break;
			case shop_negc:
				{
					Operand op1 = Operand(0);
					Operand op2 = Operand(0);
					if (op.rs1.is_imm())
						op1 = Operand(op.rs1.imm_value());
					else
						op1 = regalloc.MapRegister(op.rs1);
					if (op.rs2.is_imm())
						op2 = Operand(op.rs2.imm_value());
					else
						op2 = regalloc.MapRegister(op.rs2);
					Cmp(wzr, op2);	// C = ~rs2
					Sbcs(regalloc.MapRegister(op.rd), wzr, op1);	// (C,rd) = 0 - rs1 - ~rs2(C)
					Cset(regalloc.MapRegister(op.rd2), cc);			// rd2 = ~C
				}
				break;

			case shop_rocr:
				{
					Register reg1;
					Register reg2;
					if (op.rs1.is_imm())
					{
						Mov(w1, op.rs1.imm_value());
						reg1 = w1;
					}
					else
					{
						reg1 = regalloc.MapRegister(op.rs1);
					}
					if (op.rs2.is_imm())
					{
						Mov(w2, op.rs2.imm_value());
						reg2 = w2;
					}
					else
					{
						reg2 = regalloc.MapRegister(op.rs2);
					}
					Ubfx(w0, reg1, 0, 1);										// w0 = rs1[0] (new C)
					const Register rd = regalloc.MapRegister(op.rd);
					Mov(rd, Operand(reg1, LSR, 1));	// rd = rs1 >> 1
					Bfi(rd, reg2, 31, 1);				// rd |= C << 31
					Mov(regalloc.MapRegister(op.rd2), w0);						// rd2 = w0 (new C)
				}
				break;
			case shop_rocl:
				{
					Register reg1;
					Register reg2;
					if (op.rs1.is_imm())
					{
						Mov(w0, op.rs1.imm_value());
						reg1 = w0;
					}
					else
					{
						reg1 = regalloc.MapRegister(op.rs1);
					}
					if (op.rs2.is_imm())
					{
						Mov(w1, op.rs2.imm_value());
						reg2 = w1;
					}
					else
					{
						reg2 = regalloc.MapRegister(op.rs2);
					}
					Tst(reg1, 0x80000000);						// Z = ~rs1[31]
					Orr(regalloc.MapRegister(op.rd), reg2, Operand(reg1, LSL, 1)); // rd = rs1 << 1 | rs2(C)
					Cset(regalloc.MapRegister(op.rd2), ne);		// rd2 = ~Z(C)
				}
				break;

			case shop_shld:
			case shop_shad:
				{
					Register reg1;
					if (op.rs1.is_imm())
					{
						Mov(w0, op.rs1.imm_value());
						reg1 = w0;
					}
					else
					{
						reg1 = regalloc.MapRegister(op.rs1);
					}
#ifdef FLYCAST_A35
					if (useAuditJit(SimpleCodegen))
					{
						// Branch-free. A negative amount n gives a right shift by
						// (~n & 31) + 1, which is 1..32: shift by 1, then by ~n & 31.
						const Register rs2 = regalloc.MapRegister(op.rs2);
						Lsl(w1, reg1, rs2);				// uses rs2 & 31
						Mvn(w2, rs2);
						if (op.op == shop_shld)
						{
							Lsr(w3, reg1, 1);
							Lsr(w3, w3, w2);
						}
						else
						{
							Asr(w3, reg1, 1);
							Asr(w3, w3, w2);
						}
						Tst(rs2, 0x80000000);
						Csel(regalloc.MapRegister(op.rd), w3, w1, ne);
						break;
					}
#endif
					Label positive_shift, negative_shift, end;
					const Register rs2 = regalloc.MapRegister(op.rs2);
					Tbz(rs2, 31, &positive_shift);
					Cmn(rs2, 32);
					B(&negative_shift, ne);
					const Register rd = regalloc.MapRegister(op.rd);
					// rs2 == -32 => rd = 0 (logical) or 0/-1 (arith)
					if (op.op == shop_shld)
						// Logical shift
						//Lsr(rd, reg1, 31);
						Mov(rd, wzr);
					else
						// Arithmetic shift
						Asr(rd, reg1, 31);
					B(&end);

					Bind(&positive_shift);
					// rs2 >= 0 => left shift
					Lsl(rd, reg1, rs2);
					B(&end);

					Bind(&negative_shift);
					// rs2 < 0 => right shift
					Neg(w1, rs2);
					if (op.op == shop_shld)
						// Logical shift
						Lsr(rd, reg1, w1);
					else
						// Arithmetic shift
						Asr(rd, reg1, w1);
					Bind(&end);
				}
				break;

			case shop_test:
			case shop_seteq:
			case shop_setge:
			case shop_setgt:
			case shop_setae:
			case shop_setab:
				{
					const Register rs1 = regalloc.MapRegister(op.rs1);
					if (op.op == shop_test)
					{
						if (op.rs2.is_imm())
							Tst(rs1, op.rs2._imm);
						else
							Tst(rs1, regalloc.MapRegister(op.rs2));
					}
					else
					{
						if (op.rs2.is_imm())
							Cmp(rs1, op.rs2._imm);
						else
							Cmp(rs1, regalloc.MapRegister(op.rs2));
					}

					static const Condition shop_conditions[] = { eq, eq, ge, gt, hs, hi };

					Cset(regalloc.MapRegister(op.rd), shop_conditions[op.op - shop_test]);
				}
				break;
			case shop_setpeq:
				{
					Register reg1;
					Register reg2;
					if (op.rs1.is_imm())
					{
						Mov(w0, op.rs1.imm_value());
						reg1 = w0;
					}
					else
					{
						reg1 = regalloc.MapRegister(op.rs1);
					}
					if (op.rs2.is_imm())
					{
						Mov(w1, op.rs2.imm_value());
						reg2 = w1;
					}
					else
					{
						reg2 = regalloc.MapRegister(op.rs2);
					}
					Eor(w1, reg1, reg2);
					const Register rd = regalloc.MapRegister(op.rd);
					Mov(rd, wzr);
					Mov(w2, wzr);	// wzr not supported by csinc (?!)
					Tst(w1, 0xFF000000);
					Csinc(rd, rd, w2, ne);
					Tst(w1, 0x00FF0000);
					Csinc(rd, rd, w2, ne);
					Tst(w1, 0x0000FF00);
					Csinc(rd, rd, w2, ne);
					Tst(w1, 0x000000FF);
					Csinc(rd, rd, w2, ne);
				}
				break;

			case shop_mul_u16:
				{
					Register reg2;
					if (op.rs2.is_imm())
					{
						Mov(w0, op.rs2.imm_value());
						reg2 = w0;
					}
					else
					{
						reg2 = regalloc.MapRegister(op.rs2);
					}
					Uxth(w2, regalloc.MapRegister(op.rs1));
					Uxth(w3, reg2);
					Mul(regalloc.MapRegister(op.rd), w2, w3);
				}
				break;
			case shop_mul_s16:
				{
					Register reg2;
					if (op.rs2.is_imm())
					{
						Mov(w0, op.rs2.imm_value());
						reg2 = w0;
					}
					else
					{
						reg2 = regalloc.MapRegister(op.rs2);
					}
					Sxth(w2, regalloc.MapRegister(op.rs1));
					Sxth(w3, reg2);
					Mul(regalloc.MapRegister(op.rd), w2, w3);
				}
				break;
			case shop_mul_i32:
				{
					Register reg2;
					if (op.rs2.is_imm())
					{
						Mov(w0, op.rs2.imm_value());
						reg2 = w0;
					}
					else
					{
						reg2 = regalloc.MapRegister(op.rs2);
					}
					Mul(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1), reg2);
				}
				break;
			case shop_mul_u64:
			case shop_mul_s64:
				{
					Register reg2;
					if (op.rs2.is_imm())
					{
						Mov(w0, op.rs2.imm_value());
						reg2 = w0;
					}
					else
					{
						reg2 = regalloc.MapRegister(op.rs2);
					}
					const Register& rd_xreg = regalloc.MapRegister(op.rd).X();
					if (op.op == shop_mul_u64)
						Umull(rd_xreg, regalloc.MapRegister(op.rs1), reg2);
					else
						Smull(rd_xreg, regalloc.MapRegister(op.rs1), reg2);
					const Register& rd2_xreg = regalloc.MapRegister(op.rd2).X();
					Lsr(rd2_xreg, rd_xreg, 32);
				}
				break;

#ifdef FLYCAST_A35
			// DIV0U/DIV0S followed by 32 DIV1/ROTCL pairs. The C helpers cost a
			// call per division. udiv and sdiv return 0 for a zero divisor,
			// which matches the helpers, so no branch is needed.
			case shop_div32u:
				{
					if (!useAuditJit(SimpleCodegen))
					{
						shil_chf[op.op](&op);
						break;
					}
					const Register r1 = intOperand(op.rs1, w1);
					const Register r2 = intOperand(op.rs2, w2);
					const Register r3 = intOperand(op.rs3, w3);
					Mov(w4, r1);					// x4 = r3:r1
					Bfi(x4, r3.X(), 32, 32);
					Mov(w5, r2);					// zero-extended divisor
					Udiv(x6, x4, x5);
					Msub(x7, x6, x5, x4);		// remainder
					Mov(regalloc.MapRegister(op.rd), w6);
					Mov(regalloc.MapRegister(op.rd2), w7);
				}
				break;

			case shop_div32s:
				{
					if (!useAuditJit(SimpleCodegen))
					{
						shil_chf[op.op](&op);
						break;
					}
					const Register r1 = intOperand(op.rs1, w1);
					const Register r2 = intOperand(op.rs2, w2);
					const Register r3 = intOperand(op.rs3, w3);
					Mov(w4, r1);					// x4 = r3:r1
					Bfi(x4, r3.X(), 32, 32);
					Cmp(x4, 0);					// 1's complement -> 2's complement
					Cinc(x4, x4, lt);
					Sxtw(x5, r2);
					Sdiv(x6, x4, x5);			// quotient, low 32 bits used
					Msub(w7, w6, w5, w4);		// remainder = dividend - quo * r2
					// 2's complement -> 1's complement
					Eor(w0, r3, r2);				// signs differ: quo--
					Sub(w1, w6, 1);
					Tst(w0, 0x80000000);
					Csel(w6, w1, w6, ne);
					And(w0, r3, r2);				// both negative: rem--
					Sub(w1, w7, 1);
					Tst(w0, 0x80000000);
					Csel(w7, w1, w7, ne);
					Mov(regalloc.MapRegister(op.rd), w6);
					Mov(regalloc.MapRegister(op.rd2), w7);
				}
				break;

			case shop_div32p2:
				{
					if (!useAuditJit(SimpleCodegen))
					{
						shil_chf[op.op](&op);
						break;
					}
					const Register a = intOperand(op.rs1, w1);
					const Register b = intOperand(op.rs2, w2);
					const Register t = intOperand(op.rs3, w3);
					// Positive quotient: T & 1 ? a : a - b
					Sub(w4, a, b);
					Tst(t, 1);
					Csel(w4, a, w4, ne);
					// Negative quotient: a' = b > 0 ? a - 1 : a, then T & 1 ? a' + b : a'
					Sub(w5, a, 1);
					Cmp(b, 0);
					Csel(w5, w5, a, gt);
					Add(w6, w5, b);
					Tst(t, 1);
					Csel(w5, w6, w5, ne);
					Tst(t, 0x80000000);
					Csel(regalloc.MapRegister(op.rd), w5, w4, ne);
				}
				break;
#endif

			case shop_pref:
				{
					Label not_sqw;
					if (op.rs1.is_imm())
						Mov(w0, op.rs1._imm);
					else
					{
						if (regalloc.IsAllocg(op.rs1))
							Lsr(w1, regalloc.MapRegister(op.rs1), 26);
						else
						{
							Ldr(w0, sh4_context_mem_operand(op.rs1._reg));
							Lsr(w1, w0, 26);
						}
						Cmp(w1, 0x38);
						B(&not_sqw, ne);
						if (regalloc.IsAllocg(op.rs1))
							Mov(w0, regalloc.MapRegister(op.rs1));
					}

					Mov(x1, x28);
					if (mmu_enabled())
					{
						Mov(w2, block->vaddr + op.guest_offs - (op.delay_slot ? 1 : 0));	// pc
						GenCallRuntime(do_sqw_mmu_no_ex);
					}
					else
					{
						Ldr(x2, sh4_context_mem_operand(&sh4ctx.doSqWrite));
						syncInt(false, true);
						preserveFloats(false, FrCall::Light);
						if (usesCycleRegister())
							StoreCycleCounter(w26);
						Blr(x2);
						preserveFloats(true, FrCall::Light);
						syncInt(true, true);
						if (usesCycleRegister())
							LoadCycleCounter(w26);
					}
					Bind(&not_sqw);
				}
				break;

			case shop_ext_s8:
				Sxtb(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1));
				break;
			case shop_ext_s16:
				Sxth(regalloc.MapRegister(op.rd), regalloc.MapRegister(op.rs1));
				break;

			case shop_xtrct:
				{
					const Register rd = regalloc.MapRegister(op.rd);
					Register rs1;
					if (op.rs1.is_imm()) {
						rs1 = w1;
						Mov(rs1, op.rs1._imm);
					}
					else
					{
						rs1 = regalloc.MapRegister(op.rs1);
					}
					Register rs2;
					if (op.rs2.is_imm()) {
						rs2 = w2;
						Mov(rs2, op.rs2._imm);
					}
					else
					{
						rs2 = regalloc.MapRegister(op.rs2);
					}
					if (rd.Is(rs1))
					{
						verify(!rd.Is(rs2));
						Lsr(rd, rs1, 16);
						Lsl(w0, rs2, 16);
					}
					else
					{
						Lsl(rd, rs2, 16);
						Lsr(w0, rs1, 16);
					}
					Orr(rd, rd, w0);
				}
				break;

			//
			// FPU
			//

			case shop_fadd:
				binaryFop(&op, &MacroAssembler::Fadd);
				break;
			case shop_fsub:
				binaryFop(&op, &MacroAssembler::Fsub);
				break;
			case shop_fmul:
				binaryFop(&op, &MacroAssembler::Fmul);
				break;
			case shop_fdiv:
				binaryFop(&op, &MacroAssembler::Fdiv);
				break;

			case shop_fabs:
				Fabs(regalloc.MapVRegister(op.rd), regalloc.MapVRegister(op.rs1));
				break;
			case shop_fneg:
				Fneg(regalloc.MapVRegister(op.rd), regalloc.MapVRegister(op.rs1));
				break;
			case shop_fsqrt:
				Fsqrt(regalloc.MapVRegister(op.rd), regalloc.MapVRegister(op.rs1));
				break;

			case shop_fmac:
				Fmadd(regalloc.MapVRegister(op.rd), regalloc.MapVRegister(op.rs3), regalloc.MapVRegister(op.rs2), regalloc.MapVRegister(op.rs1));
				break;

			case shop_fsrra:
				Fsqrt(s0, regalloc.MapVRegister(op.rs1));
				Fmov(s1, 1.f);
				Fdiv(regalloc.MapVRegister(op.rd), s1, s0);
				break;

			case shop_fsetgt:
			case shop_fseteq:
				Fcmp(regalloc.MapVRegister(op.rs1), regalloc.MapVRegister(op.rs2));
				Cset(regalloc.MapRegister(op.rd), op.op == shop_fsetgt ? gt : eq);
				break;

			case shop_fsca:
#ifdef FLYCAST_A35
				if (op.rs1.is_reg())
				{
					Ldr(x1, reinterpret_cast<uintptr_t>(sin_table));
					Add(x1, x1, Operand(regalloc.MapRegister(op.rs1), UXTH, 3));
				}
				else
				{
					Ldr(x1, reinterpret_cast<uintptr_t>(&sin_table[static_cast<u16>(op.rs1.imm_value())]));
				}
#else
				Mov(x1, reinterpret_cast<uintptr_t>(&sin_table));
				if (op.rs1.is_reg())
					Add(x1, x1, Operand(regalloc.MapRegister(op.rs1), UXTH, 3));
				else
					Add(x1, x1, Operand(op.rs1.imm_value() << 3));
#endif
				if (regalloc.IsAllocf(op.rd))
				{
					Ldp(regalloc.MapVRegister(op.rd, 0), regalloc.MapVRegister(op.rd, 1), MemOperand(x1));
				}
				else
				{
					Ldr(x2, MemOperand(x1));
					Str(x2, sh4_context_mem_operand(op.rd._reg));
				}
				break;

#if defined(FLYCAST_A35) && !defined(STRICT_MODE)
			// Match the canonical operations' double precision and addition order.
			// When pinned, gather inputs before overwriting any result lane.
			case shop_fipr:
			{
				if (useFastVector())
				{
					if (!vectorInput0)
						Ldr(q0, sh4_context_mem_operand(op.rs1._reg));
					if (op.rs1._reg == op.rs2._reg)
						Fmul(v0.V4S(), v0.V4S(), v0.V4S());
					else
					{
						if (!vectorInput1)
							Ldr(q1, sh4_context_mem_operand(op.rs2._reg));
						Fmul(v0.V4S(), v0.V4S(), v1.V4S());
					}
					Faddp(v0.V4S(), v0.V4S(), v0.V4S());
					Faddp(regalloc.MapVRegister(op.rd), v0.V2S());
					break;
				}
				if (!vectorInput0)
					Ldr(q0, sh4_context_mem_operand(op.rs1._reg));
				Fcvtl(v2.V2D(), v0.V2S());
				Fcvtl2(v4.V2D(), v0.V4S());
				if (op.rs1._reg == op.rs2._reg)
				{
					Fmul(v2.V2D(), v2.V2D(), v2.V2D());
					Fmul(v4.V2D(), v4.V2D(), v4.V2D());
				}
				else
				{
					if (!vectorInput1)
						Ldr(q1, sh4_context_mem_operand(op.rs2._reg));
					Fcvtl(v3.V2D(), v1.V2S());
					Fcvtl2(v5.V2D(), v1.V4S());
					Fmul(v2.V2D(), v2.V2D(), v3.V2D());
					Fmul(v4.V2D(), v4.V2D(), v5.V2D());
				}
				Dup(d3, v2.V2D(), 1);
				Dup(d5, v4.V2D(), 1);
				Fadd(d2, d2, d3);
				Fadd(d2, d2, d4);
				Fadd(d2, d2, d5);
				Fcvt(regalloc.MapVRegister(op.rd), d2);
				break;
			}

			case shop_ftrv:
				if (!pinFr && !vectorInput0)
					Ldr(q0, sh4_context_mem_operand(op.rs1._reg));
				// Both XF matrix pairs fit the scaled LDP displacement.
				Ldp(q1, q2, MemOperand(x28, op.rs2.reg_offset()));
				Ldp(q3, q4, MemOperand(x28, op.rs2.reg_offset() + 32));
				if (useFastVector())
				{
					// The scalar multipliers already occupy lane zero.
					// FV groups are aligned. If src == dest the first FMUL
					// consumes lane zero before replacing that host register.
					const VRegister result = pinFr ? frLane(op.rd, 0).V4S() : v5.V4S();
					Fmul(result, v1.V4S(), pinFr ? frLane(op.rs1, 0) : s0, 0);
					Fmla(result, v2.V4S(), pinFr ? frLane(op.rs1, 1) : s0, pinFr ? 0 : 1);
					Fmla(result, v3.V4S(), pinFr ? frLane(op.rs1, 2) : s0, pinFr ? 0 : 2);
					Fmla(result, v4.V4S(), pinFr ? frLane(op.rs1, 3) : s0, pinFr ? 0 : 3);
					if (pinFr)
						for (unsigned i = 1; i < 4; ++i)
							Dup(frLane(op.rd, i), result, i);
					else
						Str(q5, sh4_context_mem_operand(op.rd._reg));
					break;
				}
				if (pinFr)
				{
					Zip1(v5.V2S(), frLane(op.rs1, 0).V2S(), frLane(op.rs1, 1).V2S());
					Zip1(v6.V2S(), frLane(op.rs1, 2).V2S(), frLane(op.rs1, 3).V2S());
					Fcvtl(v5.V2D(), v5.V2S());
					Fcvtl(v6.V2D(), v6.V2S());
				}
				else
				{
					Fcvtl(v5.V2D(), v0.V2S());
					Fcvtl2(v6.V2D(), v0.V4S());
				}
				Fcvtl(v7.V2D(), v1.V2S());
				Fcvtl2(v28.V2D(), v1.V4S());
				Fmul(v7.V2D(), v7.V2D(), d5, 0);
				Fmul(v28.V2D(), v28.V2D(), d5, 0);
				Fcvtl(v29.V2D(), v2.V2S());
				Fcvtl2(v30.V2D(), v2.V4S());
				Fmla(v7.V2D(), v29.V2D(), d5, 1);
				Fmla(v28.V2D(), v30.V2D(), d5, 1);
				Fcvtl(v29.V2D(), v3.V2S());
				Fcvtl2(v30.V2D(), v3.V4S());
				Fmla(v7.V2D(), v29.V2D(), d6, 0);
				Fmla(v28.V2D(), v30.V2D(), d6, 0);
				Fcvtl(v29.V2D(), v4.V2S());
				Fcvtl2(v30.V2D(), v4.V4S());
				Fmla(v7.V2D(), v29.V2D(), d6, 1);
				Fmla(v28.V2D(), v30.V2D(), d6, 1);
				if (pinFr)
				{
					const VRegister lo = frLane(op.rd, 0).V2S();
					const VRegister hi = frLane(op.rd, 2).V2S();
					Fcvtn(lo, v7.V2D());
					Fcvtn(hi, v28.V2D());
					Dup(frLane(op.rd, 1), lo, 1);
					Dup(frLane(op.rd, 3), hi, 1);
				}
				else
				{
					Fcvtn(v0.V2S(), v7.V2D());
					Fcvtn2(v0.V4S(), v28.V2D());
					Str(q0, sh4_context_mem_operand(op.rd._reg));
				}
				break;
#endif

			case shop_frswap:
				syncFr(false);
				Add(x1, x28, op.rs1.reg_offset());
				Add(x2, x28, op.rd.reg_offset());
				Ld4(v0.V2D(), v1.V2D(), v2.V2D(), v3.V2D(), MemOperand(x1));
				Ld4(v4.V2D(), v5.V2D(), v6.V2D(), v7.V2D(), MemOperand(x2));
				St4(v4.V2D(), v5.V2D(), v6.V2D(), v7.V2D(), MemOperand(x1));
				St4(v0.V2D(), v1.V2D(), v2.V2D(), v3.V2D(), MemOperand(x2));
				syncFr(true);
				break;

			case shop_cvt_f2i_t:
				{
					const VRegister& from = regalloc.MapVRegister(op.rs1);
					const Register& to = regalloc.MapRegister(op.rd);
					Fcvtzs(to, from);
#ifdef FLYCAST_A35
					if (!useAuditJit(SimpleCodegen))
#endif
					{
					// fcvtzs already saturates: every float above 2147483520.0f
					// is >= 2^31 and converts to 0x7FFFFFFF.
						Mov(w0, 0x7FFFFF80);
						Cmp(to, w0);
						Mov(w0, 0x7FFFFFFF);
						Csel(to, w0, to, gt);
					}
					Fcmp(from, from);
					Mov(w0, 0x80000000);
					Csel(to, to, w0, vc);
				}
				break;

			case shop_cvt_i2f_n:
			case shop_cvt_i2f_z:
				Scvtf(regalloc.MapVRegister(op.rd), regalloc.MapRegister(op.rs1));
				break;

			default:
				shil_chf[op.op](&op);
				break;
			}
			regalloc.OpEnd(&op);
		}
	}

	void compileBlock(RuntimeBlockInfo* block, bool force_checks, bool optimise)
	{
		//printf("REC-ARM64 compiling %08x\n", block->addr);
		jitWriteProtect(codeBuffer, false);
		this->block = block;
		CheckBlock(force_checks, block);

		// run register allocator
		regalloc.DoAlloc(block, pinFr, pinInt);

#ifdef FLYCAST_A35_FIGHT_JIT
		// A block that branches back to its own start can iterate with its
		// guest registers left in host registers. Not for blocks that compare
		// their guest code at entry (the back edge would skip the compare).
		bool selfLoop = false;
		if (config::Sh4SelfLoops != 0 && block->self_loop && !mmu_enabled())
		{
			selfLoopStats.candidates++;
			if (!optimise || force_checks || !usesCycleRegister() || block->temp_block
					|| block->guest_cycles >= 4096 || block->oplist.size() > 96)
				selfLoopStats.notEligible++;
			else
			{
				const auto plan = regalloc.PlanLoop();
				selfLoopStats.rejected[plan]++;
				selfLoop = plan == Arm64RegAlloc::LoopOk;
				if (selfLoop)
				{
					selfLoopStats.compiled++;
					selfLoopStats.pinnedRegs += regalloc.PinnedCount();
				}
			}
		}
		Label loopHead;
#endif

		// scheduler
		const Register& cycles = usesCycleRegister() ? w26 : w1;
		if (!usesCycleRegister())
			LoadCycleCounter(w1);
		Label cycles_remaining;
#ifdef FLYCAST_A35
		// Keep the common path free of taken branches: the scheduler call is
		// placed after the block's exit code. tbnz reaches 32 KB, so long
		// blocks use a compare and b.lt instead.
		Label cycles_exhausted;
		const bool coldSchedulerCall = useAuditJit(ColdScheduler) && !mmu_enabled();
		if (coldSchedulerCall)
		{
			if (block->oplist.size() <= 100)
				Tbnz(cycles, 31, &cycles_exhausted);
			else
			{
				Cmp(cycles, 0);
				B(&cycles_exhausted, lt);
			}
		}
		else
#endif
		{
			Tbz(cycles, 31, &cycles_remaining);
			Mov(w0, block->vaddr);
			if (usesCycleRegister())
				Mov(w1, cycles);
			GenCall(arm64_intc_sched);
			Mov(cycles, w0);
		}
		Bind(&cycles_remaining);
#ifdef FLYCAST_A35_FIGHT_JIT
		const int regionMode = config::Sh4GeometryRegion;
		// Region audit also visits ordinary blocks after a cycle-budget exit.
		if ((regionMode == 2 || regionMode == 3) && isGeometryPC(block->vaddr) && geometryOptionsAllowed())
			emitGeometryAudit(block->vaddr);
		const int pairMode = forwardPairMode();
		const bool pairEntry = (pairMode == 1 || pairMode == 3) && !force_checks && optimise && !block->temp_block;
		if (pairMode == 2 || pairMode == 3)
			emitForwardPairAudit(*static_cast<DynaRBI *>(block), pairEntry);
		else if (pairEntry)
			static_cast<DynaRBI *>(block)->forwardPairEntry = GetBuffer()->GetCursorOffset();
#endif

		Sub(cycles, cycles, block->guest_cycles);
		if (!usesCycleRegister())
			StoreCycleCounter(w1);
		// config::WaitLoopSkip: a known wait loop goes by without running while nothing changes
		// (waitloops.cpp). The hook moves the cycle counter in memory: GenCallRuntime stores the cycle
		// register there before the call and loads it back after.
		if (config::WaitLoopSkip != 0)
			if (waitloops::Hook hook = waitloops::hookFor(block))
			{
				Mov(w0, block->vaddr);
				GenCallRuntime(hook, FrCall::Light);
			}
#ifdef FLYCAST_A35
		// Issue the block's first guest register loads back to back so the
		// in-order pipeline overlaps their latency.
#ifdef FLYCAST_A35_FIGHT_JIT
		if (selfLoop)
		{
			// Entry only: the back edge jumps to loopHead with these loaded
			regalloc.LoopPreload();
			Bind(&loopHead);
		}
		else
#endif
		if (optimise && useAuditJit(PreloadLiveIns))
			regalloc.PreloadLiveIns(8, 2, 2);
#endif

#ifdef FLYCAST_A35_FIGHT_JIT
		// A self-loop always keeps the delayed branch condition in w29: the
		// synthetic pc_dyn register is then never allocated or stored.
		const bool keepBranchState = (config::Sh4BranchState || selfLoop) && !mmu_enabled();
		auto& armBlock = *static_cast<DynaRBI *>(block);
		armBlock.delayedT = 29;
		armBlock.dynamicLink = config::Sh4DynamicLink && !mmu_enabled();
		block->twoEntryDispatch = armBlock.dynamicLink && config::Sh4TwoEntryDispatch;
		armBlock.inlineDispatch = useAuditJit(InlineDispatch) && !mmu_enabled();
		// In a non-delayed conditional block the final comparison can feed
		// the exit directly. The allocator still writes the architectural T bit.
		if (keepBranchState && BET_GET_CLS(block->BlockType) == BET_CLS_COND
				&& !block->has_jcond && !block->oplist.empty())
		{
			const shil_opcode& last = block->oplist.back();
			if (last.rd.is_reg() && last.rd._reg == reg_sr_T)
			{
				static const Condition conditions[] = { eq, eq, ge, gt, hs, hi };
				auto& flags = armBlock.exitFlags;
				if (last.op >= shop_test && last.op <= shop_setab)
					flags = conditions[last.op - shop_test];
				else if (last.op == shop_fsetgt || last.op == shop_fseteq)
					flags = last.op == shop_fsetgt ? gt : eq;
			}
		}
#else
		const bool keepBranchState = false;
#endif
		emitBlockOps(block, optimise, keepBranchState, false);
#ifdef FLYCAST_A35_FIGHT_JIT
		if (selfLoop)
			genLoopBackEdge(armBlock, loopHead);
#endif
		regalloc.Cleanup();

		block->relink_offset = (u32)GetBuffer()->GetCursorOffset();
		block->relink_data = 0;

		RelinkBlock(block);
#ifdef FLYCAST_A35
		// The exit code above keeps the same size when relinked, so code
		// placed after it is never overwritten.
		if (coldSchedulerCall)
		{
			Bind(&cycles_exhausted);
			Mov(w0, block->vaddr);
			if (usesCycleRegister())
				Mov(w1, cycles);
			GenCall(arm64_intc_sched);
			Mov(cycles, w0);
			B(&cycles_remaining);
		}
#endif

		Finalize();
		jitWriteProtect(codeBuffer, true);
	}

#ifdef FLYCAST_A35_FIGHT_JIT
	void emitForwardPairAudit(DynaRBI& block, bool pairEntry)
	{
		Mov(w3, 0);
		if (pairEntry)
		{
			Label audit;
			B(&audit);
			block.forwardPairEntry = GetBuffer()->GetCursorOffset();
			Mov(w3, 1);
			Bind(&audit);
		}
		Mov(w0, block.vaddr);
		Mov(w1, w26);
		Mov(x2, x28);
		GenCallRuntime(auditForwardPairBlock);
	}

	void emitGeometryAudit(u32 pc)
	{
		Mov(w0, pc);
		Mov(w1, w26);
		Mov(x2, x28);
		GenCallRuntime(auditGeometryBlock);
	}

	bool compileGeometryRegion(DynaRBI *entry, bool forceChecks, bool optimise)
	{
		const int mode = config::Sh4GeometryRegion;
		if ((mode != 1 && mode != 3) || entry->vaddr != geometryHead || !geometryOptionsAllowed()
				|| forceChecks || !optimise || entry->temp_block || !sh4ctx.CpuRunning)
			return false;
		GeometryBlocks blocks = decodeGeometryRegion(*entry);
		if (blocks.empty())
			return false;

		jitWriteProtect(codeBuffer, false);
		std::array<Label, geometryBlockCount> bodyLabels;
		Label budgetReady;
		Tbz(w26, 31, &budgetReady);
		Mov(w0, entry->vaddr);
		Mov(w1, w26);
		GenCall(arm64_intc_sched);
		Mov(w26, w0);
		Bind(&budgetReady);

		// The region spans one protected guest page. If a guest write
		// invalidates it, leave through the normal dispatcher before running
		// any further in-region block.
		extern bool *unprotected_pages;
		const bool *writable = &unprotected_pages[(entry->addr & RAM_MASK) / PAGE_SIZE];
		const auto emitEdge = [&](u32 next) {
			const auto successor = std::find_if(blocks.begin(), blocks.end(), [next](const auto& block) {
				return block->vaddr == next;
			});
			if (successor != blocks.end())
			{
				Label dispatch;
				Tbnz(w26, 31, &dispatch);
				Ldr(x1, reinterpret_cast<uintptr_t>(writable));
				Ldrb(w1, MemOperand(x1));
				Cbz(w1, &bodyLabels[successor - blocks.begin()]);
				Bind(&dispatch);
			}
			regalloc.LoopWriteback();
			Mov(w29, next);
			Str(w29, sh4_context_mem_operand(&sh4ctx.pc));
			GenBranch(arm64_no_update);
		};

		for (size_t i = 0; i < blocks.size(); ++i)
		{
			this->block = blocks[i].get();
			regalloc.DoAlloc(block, pinFr, pinInt);
			regalloc.PinRegionRegisters(geometryRegisters);
			if (i == 0)
				regalloc.LoopPreload();
			Bind(&bodyLabels[i]);
			if (mode == 3)
			{
				regalloc.LoopWriteback();
				emitGeometryAudit(block->vaddr);
			}
			Sub(w26, w26, block->guest_cycles);
			emitBlockOps(block, optimise, true, true);

			if (BET_GET_CLS(block->BlockType) == BET_CLS_COND)
			{
				Label notTaken;
				const Register& condition = block->has_jcond ? w29 : w3;
				if (!block->has_jcond)
					Ldr(w3, sh4_context_mem_operand(&sh4ctx.sr.T));
				if (block->BlockType == BET_Cond_1)
					Tbz(condition, 0, &notTaken);
				else
					Tbnz(condition, 0, &notTaken);
				emitEdge(block->BranchBlock);
				Bind(&notTaken);
				emitEdge(block->NextBlock);
			}
			else
				emitEdge(block->BranchBlock);

			regalloc.Cleanup();
		}

		this->block = entry;
		entry->sh4_code_size = geometryEnd - geometryHead;
		entry->guest_opcodes = geometryInstructionCount;
		entry->geometryRegion = true;
		entry->relink_offset = (u32)GetBuffer()->GetCursorOffset();
		Finalize();
		jitWriteProtect(codeBuffer, true);
		NOTICE_LOG(DYNAREC, "SH4 geometry region %08x: %zu blocks, %u instructions, %u host bytes",
				entry->vaddr, blocks.size(), entry->guest_opcodes, entry->host_code_size);
		return true;
	}

	// End of a self-loop block's body. Flags and w29 still hold the branch
	// condition. Layout:
	//     branch not taken        -> leave
	//     cycle budget used up    -> leave
	//   edge:
	//     sub w26, w26, #cycles      (b leave while not linked to itself)
	//     b loopHead
	//   leave:
	//     store the pinned registers
	//     (the normal, relinkable exit code follows and tests the condition again)
	// Nothing here changes the flags or w29, so the exit code sees them as usual.
	// The budget test and the subtraction are the block entry's own: guest
	// time advances exactly as it does when the block is entered each time.
	void genLoopBackEdge(DynaRBI& armBlock, Label& loopHead)
	{
		Label leave;
		const bool takenWhenSet = (block->BlockType & 1) != 0;
		if (armBlock.exitFlags != al)
			B(&leave, takenWhenSet ? InvertCondition(armBlock.exitFlags) : armBlock.exitFlags);
		else
		{
			Register condition = w29;
			if (!block->has_jcond)
			{
				eReg host;
				if (pinInt)
					condition = w19;
				else if (regalloc.PinnedHostReg(reg_sr_T, host))
					condition = Register(host, 32);
				else
				{
					// T is not touched by this block, or only through the context
					condition = w3;
					Ldr(condition, sh4_context_mem_operand(&sh4ctx.sr.T));
				}
			}
			if (takenWhenSet)
				Tbz(condition, 0, &leave);
			else
				Tbnz(condition, 0, &leave);
		}
		Tbnz(w26, 31, &leave);

		armBlock.loopEdgeOffset = (u32)GetBuffer()->GetCursorOffset();
		auto *edge = GetCursorAddress<Instruction *>();
		// Not linked yet: the first taken exit goes through the link stub,
		// which sets pBranchBlock and calls Relink(), which patches this.
		B(&leave);
		EnsureCodeSize(edge, 1);
		if (config::Sh4SelfLoops == 2)
		{
			Mov(x1, reinterpret_cast<uintptr_t>(&selfLoopStats.iterations));
			Ldr(x2, MemOperand(x1));
			Add(x2, x2, 1);
			Str(x2, MemOperand(x1));
		}
		B(&loopHead);

		Bind(&leave);
		armBlock.loopLeaveOffset = (u32)GetBuffer()->GetCursorOffset();
		regalloc.LoopWriteback();
	}

public:
	// Rewrite the back edge instruction of a self-loop block. The loop only
	// runs in registers while the block is linked to itself, so discarding
	// the block (code page written, cache flush) ends it at the next back
	// edge, the same point where a linked block stops being re-entered.
	void PatchLoopEdge(DynaRBI *rbi)
	{
		auto *edge = GetCursorAddress<Instruction *>();
		if (rbi->pBranchBlock == rbi)
			Sub(w26, w26, rbi->guest_cycles);
		else
		{
			Label leave;
			BindToOffset(&leave, (ptrdiff_t)rbi->loopLeaveOffset - (ptrdiff_t)rbi->loopEdgeOffset);
			B(&leave);
		}
		EnsureCodeSize(edge, 1);
	}
#endif

	void canonStart(const shil_opcode *op)
	{
		CC_pars.clear();
	}

	void canonParam(const shil_opcode& op, const shil_param *prm, CanonicalParamType tp)
	{
		switch (tp)
		{

		case CPT_u32:
		case CPT_ptr:
		case CPT_f32:
		case CPT_sh4ctx:
		{
			CC_PS t = { tp, prm };
			CC_pars.push_back(t);
		}
		break;

		case CPT_u64rvL:
		case CPT_u32rv:
			host_reg_to_shil_param(*prm, w0);
			break;

		case CPT_u64rvH:
			Lsr(x2, x0, 32);
			host_reg_to_shil_param(*prm, w2);
			break;

		case CPT_f32rv:
			host_reg_to_shil_param(*prm, s0);
			break;
		}
	}

	void canonCall(const shil_opcode *op, void *function)
	{
		int regused = 0;
		int fregused = 0;

		// Args are pushed in reverse order by shil_canonical
		for (int i = CC_pars.size(); i-- > 0;)
		{
			verify(fregused < (int)call_fregs.size() && regused < (int)call_regs.size());
			const shil_param& prm = *CC_pars[i].prm;
			switch (CC_pars[i].type)
			{
			// push the params
			case CPT_u32:
				shil_param_to_host_reg(prm, *call_regs[regused++]);
				break;

			case CPT_f32:
				if (prm.is_reg())
					Fmov(*call_fregs[fregused], regalloc.MapVRegister(prm));
				else if (prm.is_imm())
					Fmov(*call_fregs[fregused], reinterpret_cast<const f32&>(prm._imm));
				else
					verify(prm.is_null());
				fregused++;
				break;

			case CPT_ptr:
				verify(prm.is_reg());
				// push the ptr itself
#ifdef FLYCAST_A35
				// x28 holds the context: one add instead of a 64-bit immediate
			if (useAuditJit(SimpleCodegen))
			{
				Add(*call_regs64[regused++], x28, prm.reg_offset());
				break;
			}
#endif
				Mov(*call_regs64[regused++], reinterpret_cast<uintptr_t>(prm.reg_ptr(sh4ctx)));
				break;

			case CPT_sh4ctx:
#ifdef FLYCAST_A35
			if (useAuditJit(SimpleCodegen))
			{
				Mov(*call_regs64[regused++], x28);
				break;
			}
#endif
				Mov(*call_regs64[regused++], reinterpret_cast<uintptr_t>(&sh4ctx));
				break;

			case CPT_u32rv:
			case CPT_u64rvL:
			case CPT_u64rvH:
			case CPT_f32rv:
				// return values are handled in canonParam()
				break;
			}
		}
		GenCallRuntime((void (*)())function);
		for (const CC_PS& ccParam : CC_pars)
		{
			const shil_param& prm = *ccParam.prm;
			if (ccParam.type == CPT_ptr && prm.count() == 2 && regalloc.IsAllocf(prm) && (op->rd._reg == prm._reg || op->rd2._reg == prm._reg))
			{
				// fsca rd param is a pointer to a 64-bit reg so reload the regs if allocated
				Ldr(regalloc.MapVRegister(prm, 0), sh4_context_mem_operand(prm._reg));
				Ldr(regalloc.MapVRegister(prm, 1), sh4_context_mem_operand((Sh4RegType)(prm._reg + 1)));
			}
		}
	}

	MemOperand sh4_context_mem_operand(void *p)
	{
		u32 offset = (u8*)p - (u8*)&sh4ctx;
		verify((offset & 3) == 0 && offset <= 16380);	// FIXME 64-bit regs need multiple of 8 up to 32760
		return MemOperand(x28, offset);
	}
	MemOperand sh4_context_mem_operand(Sh4RegType reg)
	{
		u32 offset = getRegOffset(reg);
		verify((offset & 3) == 0 && offset <= 16380);	// FIXME 64-bit regs need multiple of 8 up to 32760
		return MemOperand(x28, offset);
	}

	void GenReadMemorySlow(u32 size)
	{
		Instruction *start_instruction = GetCursorAddress<Instruction *>();
#if defined(FLYCAST_A35_REGISTER_CYCLES) || defined(FLYCAST_A35_FIGHT_JIT)
		if (usesCycleRegister() || pinFr)
		{
			GenCall(slowReads[31 - __builtin_clz(size)]);
			EnsureCodeSize(start_instruction, read_memory_rewrite_size);
			return;
		}
#endif

		switch (size)
		{
		case 1:
			GenCallRuntime(addrspace::read8SX32);
			break;

		case 2:
			GenCallRuntime(addrspace::read16SX32);
			break;

		case 4:
			GenCallRuntime(addrspace::read32);
			break;

		case 8:
			GenCallRuntime(addrspace::read64);
			break;

		default:
			die("1..8 bytes");
			break;
		}
		EnsureCodeSize(start_instruction, read_memory_rewrite_size);
	}

	void GenWriteMemorySlow(u32 size)
	{
		Instruction *start_instruction = GetCursorAddress<Instruction *>();
#if defined(FLYCAST_A35_REGISTER_CYCLES) || defined(FLYCAST_A35_FIGHT_JIT)
		if (usesCycleRegister() || pinFr)
		{
			GenCall(slowWrites[31 - __builtin_clz(size)]);
			EnsureCodeSize(start_instruction, write_memory_rewrite_size);
			return;
		}
#endif

		switch (size)
		{
		case 1:
			Uxtb(w1, w1);
			GenCallRuntime(addrspace::write8);
			break;

		case 2:
			Uxth(w1, w1);
			GenCallRuntime(addrspace::write16);
			break;

		case 4:
			GenCallRuntime(addrspace::write32);
			break;

		case 8:
			GenCallRuntime(addrspace::write64);
			break;

		default:
			die("1..8 bytes");
			break;
		}
		EnsureCodeSize(start_instruction, write_memory_rewrite_size);
	}

#ifdef FLYCAST_A35
	void RewriteCompactMemoryAccess(bool read, u32 size, bool storeQueue, unsigned addressRegister,
			unsigned operandRegister, bool floatOperand)
	{
		// The faulting instruction and its address mask give us two slots.
		const u32 index = 31 - __builtin_clz(size);
		auto *target = read ? slowReads[index] : slowWrites[index];
#ifdef FLYCAST_A35_FIGHT_JIT
		// x0 at the fault is unrelated to a direct register address.
		// Recover Rn from the mask, then check the full address on every
		// execution. Both entries keep the original two-slot patch site.
		if (!read && usesCycleRegister() && (addressRegister != 0 || storeQueue))
		{
			verify(size == 4 || size == 8);
			const QueueStoreStub& stub = floatOperand ? writeStoreQueueFromFpr[size == 8][operandRegister - 8]
					: operandRegister != 1 ? writeStoreQueueFromGpr[operandRegister]
					: writeStoreQueueChecked[size == 8];
			if (addressRegister != 0)
			{
				Mov(w0, Register(addressRegister, 32));
				GenCall(stub.fromAddress);
			}
			else
			{
				Lsr(x7, x0, 26);
				GenCall(stub.fromShift);
			}
			return;
		}
		if (!read && floatOperand)
		{
			Fmov(size == 8 ? x1 : w1, VRegister(operandRegister, size * 8));
			GenCall(slowWrites[index]);
			return;
		}
		if (read && floatOperand)
			target = size == 8 ? slowReadToFprPair[operandRegister - 8] : slowReadToFpr[operandRegister - 8];
		else if (read && operandRegister != 0)
			target = slowReadToGpr[index][operandRegister];
#endif
		if (storeQueue)
			target = size == 4 ? writeStoreQueue32 : writeStoreQueue64;
		verify(target != nullptr);
#ifdef FLYCAST_A35_FIGHT_JIT
		if (!read && operandRegister != 1)
		{
			// Store emitted from an allocated register: the handlers take
			// the value in w1. The address is still in w0 for writes.
			verify(addressRegister == 0);
			Mov(w1, Register(operandRegister, 32));
			GenCall(target);
			return;
		}
#endif
		if (addressRegister == 0)
		{
			GenCall(target);
			Nop();
		}
		else
		{
			Mov(w0, Register(addressRegister, 32));
			GenCall(target);
		}
	}
#endif

	void Mov_2ops(const Register& rd, uint64_t imm)
	{
		int ops = MoveImmediateHelper(this, rd, imm);
		verify(ops == 1 || ops == 2);
		if (ops == 1)
			Nop();
	}

#if defined(FLYCAST_A35_FIGHT_JIT) && !defined(NO_BLOCK_LINKING)
	bool relinkForwardPair(RuntimeBlockInfo *block, const Register& condition, Condition exitFlags)
	{
		const int mode = forwardPairMode();
		if ((mode != 1 && mode != 3) || block->temp_block || !block->read_only
				|| block->BranchBlock <= block->vaddr)
			return false;

		// Use the T=0 edge, which is the common path in the profiled fight.
		// The alternate edge and a depleted budget retain normal entry.
		const bool takenWhenSet = (block->BlockType & 1) != 0;
		const auto *zero = static_cast<const DynaRBI *>(takenWhenSet ? block->pNextBlock : block->pBranchBlock);
		const auto *one = static_cast<const DynaRBI *>(takenWhenSet ? block->pBranchBlock : block->pNextBlock);
		if (zero->forwardPairEntry == 0 || one->temp_block)
			return false;
		const auto *pairedEntry = reinterpret_cast<const u8 *>(zero->code) + zero->forwardPairEntry;
		const auto *from = GetCursorAddress<const u8 *>();
		// CBZ and B.cond reach ±1 MiB. Leave room for the guard instruction too.
		const ptrdiff_t distance = pairedEntry - from;
		if (distance <= -1024 * 1024 + 8 || distance >= 1024 * 1024 - 8)
			return false;

		auto *start = GetCursorAddress<Instruction *>();
		Label paired, tOne;
		BindToOffset(&paired, pairedEntry - GetBuffer()->GetStartAddress<const u8 *>());
		if (exitFlags == al)
		{
			// Shift the live counter's sign into bit zero and fold it into T.
			// Only T=0 with nonnegative remaining cycles can take the shortcut.
			Orr(w1, condition, Operand(w26, LSR, 31));
			Cbz(w1, &paired);
			Tbnz(condition, 0, &tOne);
		}
		else
		{
			// If T was clear, compare the live budget with zero. Otherwise
			// the injected N flag prevents the branch around the scheduler.
			Ccmp(w26, 0, NFlag, InvertCondition(exitFlags));
			B(&paired, pl);
			if (!pinInt)
				Ldr(w3, sh4_context_mem_operand(&sh4ctx.sr.T));
			Tbnz(pinInt ? w19 : w3, 0, &tOne);
		}
		GenBranch((DynaCode *)zero->code);
		Bind(&tOne);
		GenBranch((DynaCode *)one->code);
		// Preserve the patch slot and its normal block invalidation protocol.
		EnsureCodeSize(start, 9);
		return true;
	}
#endif

	u32 RelinkBlock(RuntimeBlockInfo *block)
	{
		ptrdiff_t start_offset = GetBuffer()->GetCursorOffset();
		// The CpuRunning tests are needed when transitioning to disabled mmu
		switch (block->BlockType)
		{

		case BET_StaticJump:
		case BET_StaticCall:
			// next_pc = block->BranchBlock;
#ifndef NO_BLOCK_LINKING
			if (block->pBranchBlock != NULL)
			{
				GenBranch((DynaCode *)block->pBranchBlock->code);
				Nop();
				Nop();
				Nop();
			}
			else
			{
				if (!mmu_enabled() && sh4ctx.CpuRunning)
				{
					GenCall(linkBlockGenericStub);
					Nop();
					Nop();
					Nop();
				}
				else
#else
			{
#endif
				{
					Mov_2ops(w29, block->BranchBlock);
					Str(w29, sh4_context_mem_operand(&sh4ctx.pc));
					GenBranch(arm64_no_update);
				}
			}
			break;

		case BET_Cond_0:
		case BET_Cond_1:
			{
				// next_pc = next_pc_value;
				// if (*jdyn == 0)
				//   next_pc = branch_pc_value;

			Label branch_not_taken;
#ifdef FLYCAST_A35
			// A delayed branch snapshots T before the delay slot, either
			// by pinning its callee-saved register or copying it to w29.
#ifdef FLYCAST_A35_FIGHT_JIT
			const auto& armBlock = *static_cast<DynaRBI *>(block);
			const Register condition(block->has_jcond ? armBlock.delayedT : (pinInt ? 19 : 3), 32);
			const Condition exitFlags = armBlock.exitFlags;
#else
			const Register& condition = block->has_jcond ? w29 : w3;
			const Condition exitFlags = al;
#endif
			if (!block->has_jcond && exitFlags == al && !pinInt)
				Ldr(condition, sh4_context_mem_operand(&sh4ctx.sr.T));
			const auto branchOnT = [&](Label& label, bool whenSet) {
				if (exitFlags != al)
					B(&label, whenSet ? exitFlags : InvertCondition(exitFlags));
				else if (whenSet)
					Tbnz(condition, 0, &label);
				else
					Tbz(condition, 0, &label);
			};
#if defined(FLYCAST_A35_FIGHT_JIT) && !defined(NO_BLOCK_LINKING)
			if (block->pBranchBlock != nullptr && block->pNextBlock != nullptr)
			{
				if (relinkForwardPair(block, condition, exitFlags))
					break;
				const ptrdiff_t from = GetBuffer()->GetCursorOffset();
				const ptrdiff_t to = reinterpret_cast<const u8 *>(block->pBranchBlock->code)
						- GetBuffer()->GetStartAddress<const u8 *>();
				const ptrdiff_t range = exitFlags == al ? 32768 : 1024 * 1024;
				if (to - from >= -range && to - from < range)
				{
					auto *start = GetCursorAddress<Instruction *>();
					Label target;
					BindToOffset(&target, to);
					branchOnT(target, (block->BlockType & 1) != 0);
					GenBranch((DynaCode *)block->pNextBlock->code);
					// Keep the full patch site available if a successor is invalidated.
					EnsureCodeSize(start, 9);
					break;
				}
			}
#endif
			branchOnT(branch_not_taken, (block->BlockType & 1) == 0);
#else
			if (block->has_jcond)
					Ldr(w3, sh4_context_mem_operand(&sh4ctx.jdyn));
				else
					Ldr(w3, sh4_context_mem_operand(&sh4ctx.sr.T));

				Cmp(w3, block->BlockType & 1);

				B(ne, &branch_not_taken);
#endif
#ifndef NO_BLOCK_LINKING
				if (block->pBranchBlock != NULL)
				{
					GenBranch((DynaCode *)block->pBranchBlock->code);
					Nop();
					Nop();
					Nop();
				}
				else
				{
					if (!mmu_enabled() && sh4ctx.CpuRunning)
					{
						GenCall(linkBlockBranchStub);
						Nop();
						Nop();
						Nop();
					}
					else
#else
				{
#endif
					{
						Mov_2ops(w29, block->BranchBlock);
						Str(w29, sh4_context_mem_operand(&sh4ctx.pc));
						GenBranch(arm64_no_update);
					}
				}

				Bind(&branch_not_taken);

#ifndef NO_BLOCK_LINKING
				if (block->pNextBlock != NULL)
				{
					GenBranch((DynaCode *)block->pNextBlock->code);
					Nop();
					Nop();
					Nop();
				}
				else
				{
					if (!mmu_enabled() && sh4ctx.CpuRunning)
					{
						GenCall(linkBlockNextStub);
						Nop();
						Nop();
						Nop();
					}
					else
#else
				{
#endif
					{
						Mov_2ops(w29, block->NextBlock);
						Str(w29, sh4_context_mem_operand(&sh4ctx.pc));
						GenBranch(arm64_no_update);
					}
				}
			}
			break;

		case BET_DynamicJump:
		case BET_DynamicCall:
		case BET_DynamicRet:
#if defined(FLYCAST_A35_FIGHT_JIT) && !defined(NO_BLOCK_LINKING)
			if (static_cast<DynaRBI *>(block)->dynamicLink)
			{
				const bool perSite = block->twoEntryDispatch || static_cast<DynaRBI *>(block)->inlineDispatch;
				auto *start = GetCursorAddress<Instruction *>();
				if (sh4ctx.CpuRunning && block->relink_data == 0)
				{
					RuntimeBlockInfo *second = block->twoEntryDispatch ? block->pNextBlock : nullptr;
					for (RuntimeBlockInfo *target : { block->pBranchBlock, second })
					{
						if (target == nullptr)
							continue;
						Label miss;
						Mov(w0, target->vaddr);
						Cmp(w29, w0);
						B(&miss, ne);
						GenBranch((DynaCode *)target->code);
						Bind(&miss);
					}
					GenCall(linkBlockGenericStub);
				}
				else if (sh4ctx.CpuRunning && perSite)
					GenInlineDispatch();
				else
				{
					Str(w29, sh4_context_mem_operand(&sh4ctx.pc));
					GenBranch(sh4ctx.CpuRunning ? fastBlockDispatch : arm64_no_update);
				}
				// Leave room for a guarded target after the first visit, or for
				// the inline dispatch once the site is polymorphic.
				const int exitSize = block->twoEntryDispatch ? 12 : (perSite ? dynamicExitSize : 6);
				EnsureCodeSize(start, exitSize);
				break;
			}
#endif
#ifdef FLYCAST_A35
#ifdef FLYCAST_A35_FIGHT_JIT
			if (static_cast<DynaRBI *>(block)->inlineDispatch)
			{
				auto *start = GetCursorAddress<Instruction *>();
				if (sh4ctx.CpuRunning)
					GenInlineDispatch();
				else
				{
					Str(w29, sh4_context_mem_operand(&sh4ctx.pc));
					GenBranch(arm64_no_update);
				}
				EnsureCodeSize(start, dynamicExitSize);
				break;
			}
#endif
			Str(w29, sh4_context_mem_operand(&sh4ctx.pc));
			GenBranch(!mmu_enabled() && sh4ctx.CpuRunning ? fastBlockDispatch : arm64_no_update);
#else
			Str(w29, sh4_context_mem_operand(&sh4ctx.pc));
			if (!mmu_enabled() && sh4ctx.CpuRunning)
			{
				ptrdiff_t start = GetBuffer()->GetCursorOffset();
				// TODO Call no_update instead (and check CpuRunning less frequently?)
				Sub(x2, x28, offsetof(Sh4RCB, cntx));	// 3 ops
				if (RAM_SIZE == 32_MB)
					Ubfx(w1, w29, 1, 24);
				else
					Ubfx(w1, w29, 1, 23);
				Ldr(x7, MemOperand(x2, x1, LSL, 3));	// Get block entry point
				Br(x7);
				// sadly no any easy way to check this at compile time
				verify(GetBuffer()->GetCursorOffset() - start == 6 * 4);
			}
			else
			{
				GenBranch(arm64_no_update);
				for (int i = 0 ; i < 5; i++)
					Nop();
			}
#endif

			break;

		case BET_DynamicIntr:
		case BET_StaticIntr:
			if (block->BlockType == BET_StaticIntr)
				// next_pc = next_pc_value;
				Mov(w29, block->NextBlock);
			// else next_pc = *jdyn (already in w29)

			Str(w29, sh4_context_mem_operand(&sh4ctx.pc));

			{
				Label done;
#ifdef FLYCAST_A35_FIGHT_JIT
				// Check after the delay slot, just like UpdateINTC. An
				// interrupt can already be pending before the SR write.
				if (settings.platform.isArcade())
				{
					Ldr(w0, sh4_context_mem_operand(&sh4ctx.interrupt_pend));
					Cbz(w0, &done);
				}
#endif
				GenCallRuntime(UpdateINTC, FrCall::Light);
				Ldr(w29, sh4_context_mem_operand(&sh4ctx.pc));
				Bind(&done);
			}
			GenBranch(arm64_no_update);

			break;

		default:
			die("Invalid block end type");
		}

		return GetBuffer()->GetCursorOffset() - start_offset;
	}

#ifdef FLYCAST_A35
	// Every dynamic exit gets its own indirect branch. A single shared
	// dispatch branch gives the predictor one target for all guest exits.
	void GenInlineDispatch()
	{
		Str(w29, sh4_context_mem_operand(&sh4ctx.pc));
		Sub(x2, x28, offsetof(Sh4RCB, cntx));
		if (RAM_SIZE == 32_MB)
			Ubfx(w1, w29, 1, 24);
		else
			Ubfx(w1, w29, 1, 23);
		Ldr(x0, MemOperand(x2, x1, LSL, 3));
		Br(x0);
	}
	static constexpr int dynamicExitSize = 8;
#endif

	void Finalize(bool rewrite = false)
	{
		Label code_end;
		Bind(&code_end);

		FinalizeCode();

		if (!rewrite)
		{
			block->code = GetBuffer()->GetStartAddress<DynarecCodeEntryPtr>();
			block->host_code_size = GetBuffer()->GetSizeInBytes();
			block->host_opcodes = GetLabelAddress<u32*>(&code_end) - GetBuffer()->GetStartAddress<u32*>();

			codeBuffer.advance(block->host_code_size);
		}

		// Flush and invalidate caches
		virtmem::flush_cache(
			CC_RW2RX(GetBuffer()->GetStartAddress<void*>()), CC_RW2RX(GetBuffer()->GetEndAddress<void*>()),
			GetBuffer()->GetStartAddress<void*>(), GetBuffer()->GetEndAddress<void*>());
#if 0
		if (rewrite && block != NULL)
		{
			INFO_LOG(DYNAREC, "BLOCK %08x", block->vaddr);
			Instruction* instr_start = (Instruction*)block->code;
//			Instruction* instr_end = GetLabelAddress<Instruction*>(&code_end);
			Instruction* instr_end = (Instruction*)((u8 *)block->code + block->host_code_size);
			Decoder decoder;
			Disassembler disasm;
			decoder.AppendVisitor(&disasm);
			Instruction* instr;
			for (instr = instr_start; instr < instr_end; instr += kInstructionSize) {
				decoder.Decode(instr);
				INFO_LOG(DYNAREC, "VIXL  %p:  %s",
						   reinterpret_cast<void*>(instr),
						   disasm.GetOutput());
			}
		}
#endif
	}

	void GenMainloop()
	{
#ifdef FLYCAST_A35_FIGHT_JIT
		cacheFullMmu = mmu_enabled();
		pinFr = usePinnedFr();
		// usesCycleRegister() excludes full MMU for this cache.
		// Geometry audit has its own cross-block integer convention.
		pinInt = usesCycleRegister() && settings.platform.isConsole()
				&& config::Sh4GeometryRegion == 0;
#endif
		const int callLinkOffset = 160;
		const int extraFrameSize = pinFr ? 32 : usesCycleRegister() ? 16 : 0;
		const int stackFrameSize = callLinkOffset + extraFrameSize;
		Label no_update;
		Label intc_sched;
		Label end_mainloop;

		// int arm64_intc_sched(u32 pc, int cycle_counter)
		arm64_intc_sched = GetCursorAddress<DynaCode *>();
		verify((void *)arm64_intc_sched == codeBuffer.getBase());
		B(&intc_sched);

		// Not yet compiled block stub
		// WARNING: this function must be at a fixed address, or transitioning to mmu will fail (switch)
#ifdef FLYCAST_A35_FIGHT_JIT
		verify((uintptr_t)ngen_FailedToFindBlock == (uintptr_t)CC_RW2RX(GetCursorAddress<uintptr_t>()));
#else
		rdv_SetFailedToFindBlockHandler((void (*)())CC_RW2RX(GetCursorAddress<uintptr_t>()));
#endif
		if (mmu_enabled())
		{
			GenCallRuntime(rdv_FailedToFindBlock_pc);
		}
		else
		{
			Mov(w0, w29);
			GenCallRuntime(rdv_FailedToFindBlock);
		}
		Br(x0);

		//
		// void mainloop(void *context)
		//
		mainloop = (void (*)(void *))CC_RW2RX(GetCursorAddress<uintptr_t>());
		// For stack unwinding purposes, we pretend that the entire code block is just one function, with the same
		// unwinding instructions everywhere. This isn't true until the end of the following prolog, but exceptions
		// can only be thrown by called functions so this is good enough.
		unwinder.start(codeBuffer.getBase());

		// Save registers
		Stp(x19, x20, MemOperand(sp, -stackFrameSize, PreIndex));
		unwinder.allocStack(0, stackFrameSize);
		unwinder.saveReg(0, x19, extraFrameSize + 160);
		unwinder.saveReg(0, x20, extraFrameSize + 152);
		Stp(x21, x22, MemOperand(sp, 16));
		unwinder.saveReg(0, x21, extraFrameSize + 144);
		unwinder.saveReg(0, x22, extraFrameSize + 136);
		Stp(x23, x24, MemOperand(sp, 32));
		unwinder.saveReg(0, x23, extraFrameSize + 128);
		unwinder.saveReg(0, x24, extraFrameSize + 120);
		Stp(x25, x26, MemOperand(sp, 48));
		unwinder.saveReg(0, x25, extraFrameSize + 112);
		unwinder.saveReg(0, x26, extraFrameSize + 104);
		Stp(x27, x28, MemOperand(sp, 64));
		unwinder.saveReg(0, x27, extraFrameSize + 96);
		unwinder.saveReg(0, x28, extraFrameSize + 88);
		Stp(d14, d15, MemOperand(sp, 80));
		unwinder.saveReg(0, d14, extraFrameSize + 80);
		unwinder.saveReg(0, d15, extraFrameSize + 72);
		Stp(d8, d9, MemOperand(sp, 96));
		unwinder.saveReg(0, d8, extraFrameSize + 64);
		unwinder.saveReg(0, d9, extraFrameSize + 56);
		Stp(d10, d11, MemOperand(sp, 112));
		unwinder.saveReg(0, d10, extraFrameSize + 48);
		unwinder.saveReg(0, d11, extraFrameSize + 40);
		Stp(d12, d13, MemOperand(sp, 128));
		unwinder.saveReg(0, d12, extraFrameSize + 32);
		unwinder.saveReg(0, d13, extraFrameSize + 24);
		Stp(x29, x30, MemOperand(sp, 144));
		unwinder.saveReg(0, x29, extraFrameSize + 16);
		unwinder.saveReg(0, x30, extraFrameSize + 8);

		Sub(x0, x0, sizeof(Sh4Context));
		Label reenterLabel;
		if (mmu_enabled())
		{
			// Push context
			Stp(x0, x1, MemOperand(sp, -16, PreIndex));
			unwinder.allocStack(0, 16);

			Ldr(x0, reinterpret_cast<uintptr_t>(&jmp_stack));
			Mov(x1, sp);
			Str(x1, MemOperand(x0));

			Bind(&reenterLabel);
			Ldr(x28, MemOperand(sp));	// Set context
			Mov(x27, reinterpret_cast<uintptr_t>(mmuAddressLUT));
		}
		else
		{
			// Use x28 as sh4 context pointer
			Mov(x28, x0);
#ifdef FLYCAST_A35
			Add(x27, x28, sizeof(Sh4Context)); // base of the flat guest memory mapping
#endif
			if (usesCycleRegister())
				LoadCycleCounter(w26);
		}
		syncInt(true);
		syncFr(true);
		Label do_interrupts;

		// w29 is next_pc
		Ldr(w29, MemOperand(x28, offsetof(Sh4Context, pc)));

		//
		// void arm64_no_update()
		//
		Bind(&no_update);				// next_pc _MUST_ be on w29

		Ldr(w0, MemOperand(x28, offsetof(Sh4Context, CpuRunning)));
		Cbz(w0, &end_mainloop);
#ifdef FLYCAST_A35
		fastBlockDispatch = GetCursorAddress<DynaCode *>();
#endif
		if (!mmu_enabled())
		{
#ifdef FLYCAST_A35
			Ldr(x2, reinterpret_cast<uintptr_t>(&sh4ctx) - offsetof(Sh4RCB, cntx));
#else
			Sub(x2, x28, offsetof(Sh4RCB, cntx));
#endif
			if (RAM_SIZE == 32_MB)
				Ubfx(w1, w29, 1, 24);	// 24+1 bits: 32 MB
			else if (RAM_SIZE == 16_MB)
				Ubfx(w1, w29, 1, 23);	// 23+1 bits: 16 MB
			else
				die("Unsupported RAM_SIZE");
			Ldr(x0, MemOperand(x2, x1, LSL, 3));
		}
		else
		{
			Mov(w0, w29);
			GenCallRuntime(bm_GetCodeByVAddr);
		}
		Br(x0);

		Bind(&end_mainloop);
		syncInt(false);
		syncFr(false);
		if (usesCycleRegister())
			StoreCycleCounter(w26);
		if (mmu_enabled())
			// Pop context
			Add(sp, sp, 16);
		// Restore registers
		Ldp(x29, x30, MemOperand(sp, 144));
		Ldp(d12, d13, MemOperand(sp, 128));
		Ldp(d10, d11, MemOperand(sp, 112));
		Ldp(d8, d9, MemOperand(sp, 96));
		Ldp(d14, d15, MemOperand(sp, 80));
		Ldp(x27, x28, MemOperand(sp, 64));
		Ldp(x25, x26, MemOperand(sp, 48));
		Ldp(x23, x24, MemOperand(sp, 32));
		Ldp(x21, x22, MemOperand(sp, 16));
		Ldp(x19, x20, MemOperand(sp, stackFrameSize, PostIndex));
		Ret();

		//
		// int arm64_intc_sched(u32 pc, u32 cycle_counter)
		//
		Bind(&intc_sched);	// w0 is pc, w1 is cycle_counter

		Str(w0, sh4_context_mem_operand(&sh4ctx.pc));
		// Add timeslice to cycle counter
		Add(w1, w1, SH4_TIMESLICE);
		if (usesCycleRegister())
			Mov(w26, w1);
		else
			StoreCycleCounter(w1);
		Ldr(w0, sh4_context_mem_operand(&sh4ctx.CpuRunning));
		Cbz(w0, &end_mainloop);
#ifdef FLYCAST_A35
		// Most slices have neither a due event nor a pending interrupt. In
		// that case UpdateSystem_INTC only subtracts the slice from the timer.
		Label updateInterrupts;
		Ldr(w2, sh4_context_mem_operand(&sh4ctx.sh4_sched_next));
		Subs(w2, w2, SH4_TIMESLICE);
		B(mi, &updateInterrupts);
		Ldr(w3, sh4_context_mem_operand(&sh4ctx.interrupt_pend));
		Cbnz(w3, &updateInterrupts);
		Str(w2, sh4_context_mem_operand(&sh4ctx.sh4_sched_next));
		Mov(w0, w1);
		Ret();
		Bind(&updateInterrupts);
#endif
		Mov(x29, lr);				// Save link register in case we return
		GenCallRuntime(UpdateSystem_INTC);
		Cbnz(w0, &do_interrupts);
		Mov(lr, x29);
		if (usesCycleRegister())
			Mov(w0, w26);
		else
			LoadCycleCounter(w0);
		Ret();

		Bind(&do_interrupts);
		Ldr(w29, sh4_context_mem_operand(&sh4ctx.pc));
		B(&no_update);

		//
		// Exception handler
		//
		Label handleExceptionLabel;
		Bind(&handleExceptionLabel);
		if (mmu_enabled())
		{
			Ldr(x0, reinterpret_cast<uintptr_t>(&jmp_stack));
			Ldr(x1, MemOperand(x0));
			Mov(sp, x1);
			B(&reenterLabel);
		}

		// MMU Block check: SR.FD == 1 (FPU enabled)
		// w0: vaddr
		checkBlockFpu = GetCursorAddress<DynaCode *>();
		Label fpu_enabled;
		Ldr(w2, sh4_context_mem_operand(&sh4ctx.sr.status));
		Tbz(w2, 15, &fpu_enabled);			// test SR.FD bit

		Mov(w1, Sh4Ex_FpuDisabled);	// exception code
		GenCallRuntime(Do_Exception);
		Ldr(w29, sh4_context_mem_operand(&sh4ctx.pc));
		B(&no_update);
		Bind(&fpu_enabled);
		Ret();

		// MMU Block check: pc == vaddr
		// w0: vaddr, w1: addr
		checkBlockAddr = GetCursorAddress<DynaCode *>();
		Ldr(w2, sh4_context_mem_operand(&sh4ctx.pc));
		Cmp(w2, w0);
		Mov(w0, w1);
		Label blockCheckFailLabel;
		B(&blockCheckFailLabel, ne);
		Ret();

		// Block check fail
		// w0: addr
		Bind(&blockCheckFailLabel);
		GenCallRuntime(rdv_BlockCheckFail);
		if (mmu_enabled())
		{
			Label jumpblockLabel;
			Cbnz(x0, &jumpblockLabel);
			Ldr(w0, sh4_context_mem_operand(&sh4ctx.pc));
			GenCallRuntime(bm_GetCodeByVAddr);
			Bind(&jumpblockLabel);
		}
		Br(x0);

		// Block linking stubs
		linkBlockBranchStub = GetCursorAddress<DynaCode *>();
		Label linkBlockShared;
		Mov(w1, 1);
		B(&linkBlockShared);

		linkBlockNextStub = GetCursorAddress<DynaCode *>();
		Mov(w1, 0);
		B(&linkBlockShared);

		linkBlockGenericStub = GetCursorAddress<DynaCode *>();
		Mov(w1, w29);	// djump/pc -> in case we need it ..

		Bind(&linkBlockShared);
		Sub(x0, lr, 4);	// go before the call
		GenCallRuntime(rdv_LinkBlock);	// returns an RX addr
		Br(x0);

		// Store Queue write handlers
		Label writeMemory32;
		Label writeMemory64;
		Label writeStoreQueue32Label;
		Bind(&writeStoreQueue32Label);
		Lsr(x7, x0, 26);
#ifdef FLYCAST_A35_FIGHT_JIT
		writeStoreQueueChecked[0] = { GetLabelAddress<DynaCode *>(&writeStoreQueue32Label), GetCursorAddress<DynaCode *>() };
#endif
		Cmp(x7, 0x38);
		if (usesCycleRegister() || pinFr)
			B(ne, &writeMemory32);
		else
			GenBranchRuntime(addrspace::write32, Condition::ne);
		And(x0, x0, 0x3f);
		Str(w1, MemOperand(x28, x0));
		Ret();

		Label writeStoreQueue64Label;
		Bind(&writeStoreQueue64Label);
		Lsr(x7, x0, 26);
#ifdef FLYCAST_A35_FIGHT_JIT
		writeStoreQueueChecked[1] = { GetLabelAddress<DynaCode *>(&writeStoreQueue64Label), GetCursorAddress<DynaCode *>() };
#endif
		Cmp(x7, 0x38);
		if (usesCycleRegister() || pinFr)
			B(ne, &writeMemory64);
		else
			GenBranchRuntime(addrspace::write64, Condition::ne);
		And(x0, x0, 0x3f);
		Str(x1, MemOperand(x28, x0));
		Ret();

#ifdef FLYCAST_A35
		const auto memoryStub = [this, callLinkOffset](auto handler, u32 narrowTo = 0,
			const Register& gpr = vixl::aarch64::NoReg, const VRegister& fpr = NoVReg)
		{
			auto *stub = GetCursorAddress<DynaCode *>();
			if (narrowTo == 8)
				Uxtb(w1, w1);
			else if (narrowTo == 16)
				Uxth(w1, w1);
			if (usesCycleRegister() || pinFr)
			{
				Str(lr, MemOperand(sp, callLinkOffset));
				GenCallRuntime(handler, FrCall::Memory);
				if (gpr.IsValid())
					Mov(gpr, w0);
				if (fpr.IsValid())
					Fmov(fpr, fpr.Is64Bits() ? x0 : w0);
				Ldr(lr, MemOperand(sp, callLinkOffset));
				Ret();
			}
			else
				GenBranchRuntime(handler);
			return stub;
		};
		slowReads[0] = memoryStub(addrspace::read8SX32);
		slowReads[1] = memoryStub(addrspace::read16SX32);
		slowReads[2] = memoryStub(addrspace::read32);
		slowReads[3] = memoryStub(addrspace::read64);
		slowWrites[0] = memoryStub(addrspace::write8, 8);
		slowWrites[1] = memoryStub(addrspace::write16, 16);
		Bind(&writeMemory32);
		slowWrites[2] = memoryStub(addrspace::write32);
		Bind(&writeMemory64);
		slowWrites[3] = memoryStub(addrspace::write64);
#ifdef FLYCAST_A35_FIGHT_JIT
		if (usesCycleRegister())
		{
			// A site that hit a store queue once may later address ordinary
			// memory. Only the fallback needs the ABI copy into w1 or x1.
			const auto queueStub = [this](const CPURegister& value) {
				QueueStoreStub stub;
				stub.fromAddress = GetCursorAddress<DynaCode *>();
				Lsr(x7, x0, 26);
				stub.fromShift = GetCursorAddress<DynaCode *>();
				Label other;
				Cmp(x7, 0x38);
				B(&other, ne);
				And(x0, x0, 0x3f);
				Str(value, MemOperand(x28, x0));
				Ret();
				Bind(&other);
				if (value.IsRegister())
					Mov(w1, value.W());
				else
					Fmov(value.Is64Bits() ? x1 : w1, VRegister(value.GetCode(), value.GetSizeInBits()));
				GenBranch(slowWrites[value.Is64Bits() ? 3 : 2]);
				return stub;
			};
			for (unsigned i = pinInt ? 8 : 19; i <= 25; ++i)
			{
				if (i >= 16 && i < 19)
					continue;
				const Register result(i, 32);
				writeStoreQueueFromGpr[i] = queueStub(result);
				slowReadToGpr[0][i] = memoryStub(addrspace::read8SX32, 0, result);
				slowReadToGpr[1][i] = memoryStub(addrspace::read16SX32, 0, result);
				slowReadToGpr[2][i] = memoryStub(addrspace::read32, 0, result);
			}
			for (unsigned i = 0; i < (pinFr ? 20u : 8u); ++i)
			{
				slowReadToFpr[i] = memoryStub(addrspace::read32, 0, vixl::aarch64::NoReg, VRegister(8 + i, 32));
				// Generate unconditionally: blocks read the options at compile time,
				// which may be later than this stub table was built.
				slowReadToFprPair[i] = memoryStub(addrspace::read64, 0, vixl::aarch64::NoReg, VRegister(8 + i, 64));
				writeStoreQueueFromFpr[0][i] = queueStub(VRegister(8 + i, 32));
				writeStoreQueueFromFpr[1][i] = queueStub(VRegister(8 + i, 64));
			}
		}
#endif
#endif
		FinalizeCode();
		codeBuffer.advance(GetBuffer()->GetSizeInBytes());

		size_t unwindSize = unwinder.end(codeBuffer.getSize() - 128, (ptrdiff_t)CC_RW2RX(0));
		verify(unwindSize <= 128);

		arm64_no_update = GetLabelAddress<DynaCode *>(&no_update);
		handleException = (void (*)())CC_RW2RX(GetLabelAddress<uintptr_t>(&handleExceptionLabel));
		blockCheckFail = GetLabelAddress<DynaCode *>(&blockCheckFailLabel);
		writeStoreQueue32 = GetLabelAddress<DynaCode *>(&writeStoreQueue32Label);
		writeStoreQueue64 = GetLabelAddress<DynaCode *>(&writeStoreQueue64Label);

		// Flush and invalidate caches
		virtmem::flush_cache(
			CC_RW2RX(GetBuffer()->GetStartAddress<void*>()), CC_RW2RX(GetBuffer()->GetEndAddress<void*>()),
			GetBuffer()->GetStartAddress<void*>(), GetBuffer()->GetEndAddress<void*>());
	}

	void GenWriteStoreQueue(u32 size)
	{
		Instruction *start_instruction = GetCursorAddress<Instruction *>();

		if (size == 4)
			GenCall(writeStoreQueue32);
		else
			GenCall(writeStoreQueue64);
		EnsureCodeSize(start_instruction, write_memory_rewrite_size);
	}

private:
	void LoadCycleCounter(const Register& to)
	{
		Ldr(to, sh4_context_mem_operand(&sh4ctx.cycle_counter));
	}

	void StoreCycleCounter(const Register& from)
	{
		Str(from, sh4_context_mem_operand(&sh4ctx.cycle_counter));
	}

	// Runtime branches/calls need to be adjusted if rx space is different to rw space.
	// Therefore can't mix GenBranch with GenBranchRuntime!

#ifdef FLYCAST_A35_FIGHT_JIT
	// OpBegin has published the new SR and flushed both R0-R7 banks.
	// In privileged mode the effective RB is the actual RB bit. Leave
	// bank changes and user mode (effective RB = 0) to UpdateSR.
	void emitSyncSr()
	{
		Label slow, done;
		Ldr(w0, sh4_context_mem_operand(&sh4ctx.sr.status));
		Ldr(w1, sh4_context_mem_operand(&sh4ctx.old_sr.status));
		Tbz(w0, 30, &slow);
		Eor(w1, w1, w0);
		Tbnz(w1, 29, &slow);
		Str(w0, sh4_context_mem_operand(&sh4ctx.old_sr.status));

		// SRdecode: BL blocks every source, otherwise the interrupt
		// controller supplies the current mask for this IMASK level.
		static_assert(offsetof(Sh4InterruptMasks, level) == 0);
		static_assert(offsetof(Sh4InterruptMasks, enabled) == offsetof(Sh4InterruptMasks, pending) + 4);
		Ldr(x2, reinterpret_cast<uintptr_t>(&sh4InterruptMasks));
		Ubfx(w1, w0, 4, 4);
		Ldp(w3, w4, MemOperand(x2, offsetof(Sh4InterruptMasks, pending)));
		Ldr(w1, MemOperand(x2, x1, LSL, 2));
		Tst(w0, 1u << 28);
		And(w3, w3, w4);
		Csinv(w1, wzr, w1, ne);
		Str(w1, MemOperand(x2, offsetof(Sh4InterruptMasks, decoded)));
		And(w3, w3, w1);
		Str(w3, sh4_context_mem_operand(&sh4ctx.interrupt_pend));
		B(&done);
		Bind(&slow);
		GenCallRuntime(UpdateSR, FrCall::Light);
		Bind(&done);
	}

	// Arcade context switches repeatedly write an unchanged FPSCR
	// or toggle FR to save and restore the two banks. OpBegin flushed
	// all local float mappings. Pinned FR must use the full call on a
	// swap so both banks are current before UpdateFPSCR exchanges them.
	void emitSyncFpscr()
	{
		Label slow, commit, done;
		Ldr(w0, sh4_context_mem_operand(reg_fpscr));
		Ldr(w1, sh4_context_mem_operand(reg_old_fpscr));
		Bic(w0, w0, 0x3f000); // clear CAUSE even on the unchanged path
		Eor(w1, w1, w0);
		Str(w0, sh4_context_mem_operand(reg_fpscr));
		Cbz(w1, &done);
		Tst(w1, 3); // RM
		B(ne, &slow);
		Tbnz(w1, 18, &slow); // DN
		if (pinFr)
			Tbnz(w1, 21, &slow);
		else
		{
			Tbz(w1, 21, &commit);
			Ldp(q0, q1, sh4_context_mem_operand(reg_fr_0));
			Ldp(q2, q3, sh4_context_mem_operand(reg_fr_8));
			Ldp(q4, q5, sh4_context_mem_operand(reg_xf_0));
			Ldp(q6, q7, sh4_context_mem_operand(reg_xf_8));
			Stp(q4, q5, sh4_context_mem_operand(reg_fr_0));
			Stp(q6, q7, sh4_context_mem_operand(reg_fr_8));
			Stp(q0, q1, sh4_context_mem_operand(reg_xf_0));
			Stp(q2, q3, sh4_context_mem_operand(reg_xf_8));
		}
		Bind(&commit);
		Str(w0, sh4_context_mem_operand(reg_old_fpscr));
		B(&done);
		Bind(&slow);
		Mov(x0, x28);
		GenCallRuntime(Sh4Context::UpdateFPSCR);
		Bind(&done);
	}
#endif

	// R0-R7 are caller-saved. Publish the active bank before
	// entering C++ and pick up changes such as an SR bank switch on return.
	// A direct PREF handler cannot change R14 or T and the ABI saves
	// their registers. All other calls see the entire pinned set.
	void syncInt(bool load, bool queue = false)
	{
		if (!pinInt)
			return;
		for (unsigned i = 0; i < 8; i += 2)
		{
			const Register a(8 + i, 32), b(9 + i, 32);
			const auto slot = sh4_context_mem_operand(&sh4ctx.r[i]);
			if (load)
				Ldp(a, b, slot);
			else
				Stp(a, b, slot);
		}
		if (!queue)
		{
			if (load)
			{
				Ldr(w19, sh4_context_mem_operand(&sh4ctx.sr.T));
				Ldr(w20, sh4_context_mem_operand(&sh4ctx.r[14]));
			}
			else
			{
				Str(w19, sh4_context_mem_operand(&sh4ctx.sr.T));
				Str(w20, sh4_context_mem_operand(&sh4ctx.r[14]));
			}
		}
	}

	void syncFr(bool load, unsigned first = 0)
	{
		if (!pinFr)
			return;
		for (unsigned i = first; i < 16; i += 2)
		{
			const VRegister a(S8 + i, 32), b(S8 + i + 1, 32);
			const auto slot = sh4_context_mem_operand((Sh4RegType)(reg_fr_0 + i));
			if (load)
				Ldp(a, b, slot);
			else
				Stp(a, b, slot);
		}
	}

	// Full calls may read or replace architectural state (including
	// fallback, canonical pointer operands and FPSCR bank switches).
	// A light call cannot touch FR. The PCS already preserves s8..s15.
	// Shared memory stubs can be entered from any allocation, including
	// a rewritten two-instruction site, so save all local XF temporaries.
	enum class FrCall { Full, Light, Memory };

	void preserveFloats(bool load, FrCall call)
	{
		if (!pinFr)
			return;
		syncFr(load, call == FrCall::Full ? 0 : 8);
		for (unsigned i = 0; i < 4; i += 2)
		{
			if (call != FrCall::Memory && !regalloc.regf_used((eFReg)(S24 + i))
					&& !regalloc.regf_used((eFReg)(S25 + i)))
				continue;
			const VRegister a(S24 + i, 32), b(S25 + i, 32);
			const MemOperand slot(sp, 176 + 4 * i);
			if (load)
				Ldp(a, b, slot);
			else
				Stp(a, b, slot);
		}
	}

	template <typename R, typename... P>
	void GenCallRuntime(R (*function)(P...), FrCall call = FrCall::Full)
	{
		syncInt(false);
		preserveFloats(false, call);
		if (usesCycleRegister())
			StoreCycleCounter(w26);
		ptrdiff_t offset = reinterpret_cast<uintptr_t>(function) - reinterpret_cast<uintptr_t>(CC_RW2RX(GetBuffer()->GetStartAddress<void*>()));
		verify((offset & 3) == 0);
		if (offset < -128 * 1024 * 1024 || offset > 128 * 1024 * 1024)
		{
			Mov(x4, reinterpret_cast<uintptr_t>(function));
			Blr(x4);
		}
		else
		{
			Label function_label;
			BindToOffset(&function_label, offset);
			Bl(&function_label);
		}
		if (usesCycleRegister())
			LoadCycleCounter(w26);
		preserveFloats(true, call);
		syncInt(true);
	}

	void GenCall(DynaCode *function)
	{
		ptrdiff_t offset = reinterpret_cast<uintptr_t>(function) - GetBuffer()->GetStartAddress<uintptr_t>();
		verify(offset >= -128 * 1024 * 1024 && offset <= 128 * 1024 * 1024);
		verify((offset & 3) == 0);
		Label function_label;
		BindToOffset(&function_label, offset);
		Bl(&function_label);
	}

   template <typename R, typename... P>
	void GenBranchRuntime(R (*target)(P...), Condition cond = al)
	{
		ptrdiff_t offset = reinterpret_cast<uintptr_t>(target) - reinterpret_cast<uintptr_t>(CC_RW2RX(GetBuffer()->GetStartAddress<void*>()));
		verify((offset & 3) == 0);
		if (offset < -128 * 1024 * 1024 || offset > 128 * 1024 * 1024)
		{
			if (cond == al)
			{
				Mov(x4, reinterpret_cast<uintptr_t>(target));
				Br(x4);
			}
			else
			{
				Label skip_target;
				Condition inverse_cond = (Condition)((u32)cond ^ 1);
				
				B(&skip_target, inverse_cond);
				Mov(x4, reinterpret_cast<uintptr_t>(target));
				Br(x4);
				Bind(&skip_target);
			}
		}
		else
		{
			Label target_label;
			BindToOffset(&target_label, offset);
			if (cond == al)
				B(&target_label);
			else
				B(&target_label, cond);
		}
	}

	void GenBranch(DynaCode *code, Condition cond = al)
	{
		ptrdiff_t offset = reinterpret_cast<uintptr_t>(code) - GetBuffer()->GetStartAddress<uintptr_t>();
		verify(offset >= -128 * 1024 * 1024 && offset < 128 * 1024 * 1024);
		verify((offset & 3) == 0);
		Label code_label;
		BindToOffset(&code_label, offset);
		if (cond == al)
			B(&code_label);
		else
			B(&code_label, cond);
	}

	void genMmuLookup(const shil_opcode& op, u32 write)
	{
		if (mmu_enabled())
		{
			Label inCache;
			Label done;

			Lsr(w1, w0, 12);
			Ldr(w1, MemOperand(x27, x1, LSL, 2));
			Cbnz(w1, &inCache);
			Mov(w1, write);
			Mov(w2, block->vaddr + op.guest_offs - (op.delay_slot ? 2 : 0));	// pc
			GenCallRuntime(mmuDynarecLookup);
			B(&done);
			Bind(&inCache);
			And(w0, w0, 0xFFF);
			Orr(w0, w0, w1);
			Bind(&done);
		}
	}

	void GenReadMemory(const shil_opcode& op, size_t opid, bool optimise)
	{
		if (GenReadMemoryImmediate(op))
			return;

#ifdef FLYCAST_A35
		if (optimise && !mmu_enabled() && addrspace::virtmemEnabled())
		{
			// A register-only address can feed the fastmem mask directly.
			const Register& address = GenMemAddr(op);
#ifdef FLYCAST_A35_FIGHT_JIT
			if (usesCycleRegister() && op.size < 8 && regalloc.IsAllocg(op.rd))
			{
				GenReadMemoryFast(op, opid, address.X(), regalloc.MapRegister(op.rd));
				return;
			}
			if (usesCycleRegister() && op.size == 4 && regalloc.IsAllocf(op.rd))
			{
				GenReadMemoryFast(op, opid, address.X(), w0, regalloc.MapVRegister(op.rd));
				return;
			}
			if (usesCycleRegister() && config::Sh4PairedFloatLoad && op.size == 8 && regalloc.IsAllocf(op.rd))
			{
				const VRegister low = regalloc.MapVRegister(op.rd, 0);
				const VRegister high = regalloc.MapVRegister(op.rd, 1);
				GenReadMemoryFast(op, opid, address.X(), w0, low.D());
				if (regalloc.CanStoreResult(op.rd))
				{
					// Both words already occupy one D register, including on
					// return from the rewritten load. No scalar split needed.
					Str(low.D(), sh4_context_mem_operand(op.rd._reg));
					regalloc.StoredResult(op.rd);
				}
				else
					Dup(high, low.V2S(), 1);
				return;
			}
#endif
			GenReadMemoryFast(op, opid, address.X());
		}
		else
#endif
		{
			GenMemAddr(op, &w0);
			genMmuLookup(op, 0);
			if (!optimise || !GenReadMemoryFast(op, opid))
				GenReadMemorySlow(op.size);
		}

		if (op.size < 8)
			host_reg_to_shil_param(op.rd, w0);
		else
			host_reg_to_shil_param(op.rd, x0);
	}

	bool GenReadMemoryImmediate(const shil_opcode& op)
	{
		if (!op.rs1.is_imm())
			return false;
		void *ptr;
		bool isram;
		u32 addr;
		if (!rdv_readMemImmediate(op.rs1._imm, op.size, ptr, isram, addr, block))
			return false;

		if (isram)
		{
			Ldr(x1, reinterpret_cast<uintptr_t>(ptr));	// faster than Mov
			if (regalloc.IsAllocAny(op.rd))
			{
				switch (op.size)
				{
				case 1:
					Ldrsb(regalloc.MapRegister(op.rd), MemOperand(x1));
					break;

				case 2:
					Ldrsh(regalloc.MapRegister(op.rd), MemOperand(x1));
					break;

				case 4:
					if (op.rd.is_r32f())
						Ldr(regalloc.MapVRegister(op.rd), MemOperand(x1));
					else
						Ldr(regalloc.MapRegister(op.rd), MemOperand(x1));
					break;

				case 8:
					Ldp(regalloc.MapVRegister(op.rd, 0), regalloc.MapVRegister(op.rd, 1), MemOperand(x1));
					break;

				default:
					die("Invalid size");
					break;
				}
			}
			else
			{
				switch (op.size)
				{
				case 1:
					Ldrsb(w1, MemOperand(x1));
					break;

				case 2:
					Ldrsh(w1, MemOperand(x1));
					break;

				case 4:
					Ldr(w1, MemOperand(x1));
					break;

				case 8:
					Ldr(x1, MemOperand(x1));
					break;

				default:
					die("Invalid size");
					break;
				}
				if (op.size == 8)
					Str(x1, sh4_context_mem_operand(op.rd._reg));
				else
					Str(w1, sh4_context_mem_operand(op.rd._reg));
			}
		}
		else
		{
			// Not RAM
			if (op.size == 8)
			{
				// Need to call the handler twice
				Mov(w0, addr);
				GenCallRuntime((void (*)())ptr, FrCall::Light);
				if (regalloc.IsAllocf(op.rd))
					Fmov(regalloc.MapVRegister(op.rd, 0), w0);
				else
					Str(w0, sh4_context_mem_operand(op.rd._reg));

				Mov(w0, addr + 4);
				GenCallRuntime((void (*)())ptr, FrCall::Light);
				if (regalloc.IsAllocf(op.rd))
					Fmov(regalloc.MapVRegister(op.rd, 1), w0);
				else
					Str(w0, sh4_context_mem_operand((Sh4RegType)(op.rd._reg + 1)));
			}
			else
			{
				Mov(w0, addr);

				switch(op.size)
				{
				case 1:
					GenCallRuntime((void (*)())ptr, FrCall::Light);
					Sxtb(w0, w0);
					break;

				case 2:
					GenCallRuntime((void (*)())ptr, FrCall::Light);
					Sxth(w0, w0);
					break;

				case 4:
					GenCallRuntime((void (*)())ptr, FrCall::Light);
					break;

				default:
					die("Invalid size");
					break;
				}

				if (regalloc.IsAllocg(op.rd))
					Mov(regalloc.MapRegister(op.rd), w0);
				else
				{
					verify(regalloc.IsAllocf(op.rd));
					Fmov(regalloc.MapVRegister(op.rd), w0);
				}
			}
		}

		return true;
	}

	bool GenReadMemoryFast(const shil_opcode& op, size_t opid, const Register& guestAddress = x0,
			const Register& result = w0, const VRegister& floatResult = NoVReg)
	{
		// Direct memory access. Need to handle SIGSEGV and rewrite block as needed. See rewrite()
		if (!addrspace::virtmemEnabled())
			return false;

		Instruction *start_instruction = GetCursorAddress<Instruction *>();

		const auto address = GenFastMemoryAddress(x1, guestAddress);

		switch (op.size)
		{
		case 1:
			Ldrsb(result, address);
			break;

		case 2:
			Ldrsh(result, address);
			break;

		case 4:
			if (floatResult.IsValid())
				Ldr(floatResult, address);
			else
				Ldr(result, address);
			break;

		case 8:
			if (floatResult.IsValid())
				Ldr(floatResult, address);
			else
				Ldr(x0, address);
			break;
		}
		if (!address.GetBaseRegister().Is(x27))
			EnsureCodeSize(start_instruction, read_memory_rewrite_size);

		return true;
	}

	void GenWriteMemory(const shil_opcode& op, size_t opid, bool optimise)
	{
		if (GenWriteMemoryImmediate(op))
			return;

		// The guarded SQ stubs also handle ordinary stores. Only word
		// and doubleword stores have those stubs. Keep narrower stores
		// and all non-compact paths on the original w0 convention.
		const bool direct = pinInt && optimise && addrspace::virtmemEnabled() && op.size >= 4;
		const Register address = GenMemAddr(op, direct ? nullptr : &w0).X();
		genMmuLookup(op, 1);

#ifdef FLYCAST_A35_FIGHT_JIT
		if (usesCycleRegister() && config::Sh4PairedFloatStore && optimise && addrspace::virtmemEnabled()
				&& op.size == 8 && regalloc.IsAllocf(op.rs2))
		{
			const VRegister low = regalloc.MapVRegister(op.rs2, 0);
			Ins(low.V2S(), 1, regalloc.MapVRegister(op.rs2, 1).V2S(), 0);
			GenWriteMemoryFast(op, opid, address, low.D());
			return;
		}
#endif
#ifdef FLYCAST_A35_FIGHT_JIT
		// Keep the value in its allocated register. The compact rewriter
		// recovers Rt from the store and prepares the ABI args on demand.
		if (usesCycleRegister() && optimise && addrspace::virtmemEnabled() && op.size <= 4)
		{
			if (regalloc.IsAllocg(op.rs2))
			{
				GenWriteMemoryFast(op, opid, address, NoVReg, regalloc.MapRegister(op.rs2));
				return;
			}
			if (op.size == 4 && regalloc.IsAllocf(op.rs2))
			{
				GenWriteMemoryFast(op, opid, address, regalloc.MapVRegister(op.rs2));
				return;
			}
		}
#endif
		if (op.size != 8)
			shil_param_to_host_reg(op.rs2, w1);
		else
			shil_param_to_host_reg(op.rs2, x1);
		if (optimise && GenWriteMemoryFast(op, opid, address))
			return;

		GenWriteMemorySlow(op.size);
	}

	bool GenWriteMemoryImmediate(const shil_opcode& op)
	{
		if (!op.rs1.is_imm())
			return false;

		void *ptr;
		bool isram;
		u32 addr;
		if (!rdv_writeMemImmediate(op.rs1._imm, op.size, ptr, isram, addr, block))
			return false;
		// config::KeepCodeProtected: RAM stores take the fast path, whose fault on code can be rewritten
		if (isram && bm_KeepCodeProtected())
			return false;

		if (isram)
		{
			Register reg2;
			if (op.rs2.is_imm())
			{
				Mov(w1, op.rs2._imm);
				reg2 = w1;
			}
			else if (regalloc.IsAllocg(op.rs2))
			{
				reg2 = regalloc.MapRegister(op.rs2);
			}
			else if (op.size == 8)
			{
				shil_param_to_host_reg(op.rs2, x1);
				reg2 = x1;
			}
			else if (regalloc.IsAllocf(op.rs2))
			{
				Fmov(w1, regalloc.MapVRegister(op.rs2));
				reg2 = w1;
			}
			else
				die("Invalid rs2 param");

			Ldr(x0, reinterpret_cast<uintptr_t>(ptr));
			switch (op.size)
			{
			case 1:
				Strb(reg2, MemOperand(x0));
				break;

			case 2:
				Strh(reg2, MemOperand(x0));
				break;

			case 4:
				Str(reg2, MemOperand(x0));
				break;

			case 8:
				Str(reg2, MemOperand(x0));
				break;

			default:
				die("Invalid size");
				break;
			}
		}
		else
		{
			// Not RAM
			Mov(w0, addr);
			shil_param_to_host_reg(op.rs2, x1);
			if (op.size == 8)
			{
				// Need to call the handler twice
				GenCallRuntime((void (*)())ptr, FrCall::Light);

				Mov(w0, addr + 4);
				shil_param_to_host_reg(op.rs2, x1);
				Lsr(x1, x1, 32);
				GenCallRuntime((void (*)())ptr, FrCall::Light);
			}
			else
			{
				if (op.size == 1)
					Uxtb(w1, w1);
				else if (op.size == 2)
					Uxth(w1, w1);
				GenCallRuntime((void (*)())ptr, FrCall::Light);
			}
		}

		return true;
	}

	bool GenWriteMemoryFast(const shil_opcode& op, size_t opid, const Register& guestAddress,
			const VRegister& floatValue = NoVReg,
			const Register& value = w1)
	{
		// Direct memory access. Need to handle SIGSEGV and rewrite block as needed. See rewrite()
		if (!addrspace::virtmemEnabled())
			return false;

		Instruction *start_instruction = GetCursorAddress<Instruction *>();

		const auto address = GenFastMemoryAddress(x7, guestAddress);

		switch(op.size)
		{
		case 1:
			Strb(value, address);
			break;

		case 2:
			Strh(value, address);
			break;

		case 4:
			if (floatValue.IsValid())
				Str(floatValue, address);
			else
				Str(value, address);
			break;

		case 8:
			if (floatValue.IsValid())
				Str(floatValue, address);
			else
				Str(x1, address);
			break;
		}
		if (!address.GetBaseRegister().Is(x27))
			EnsureCodeSize(start_instruction, write_memory_rewrite_size);

		return true;
	}

	MemOperand GenFastMemoryAddress(const Register& offset, const Register& guestAddress = x0)
	{
		// The rewriter uses the faulting instruction's base register to find
		// the beginning of the patch site. Keep this instruction count in sync.
		Ubfx(offset, guestAddress, 0, 29);
#ifdef FLYCAST_A35
		if (!mmu_enabled())
			return MemOperand(x27, offset);
#endif
		Add(offset, offset, sizeof(Sh4Context), LeaveFlags);
		return MemOperand(x28, offset);
	}

	void EnsureCodeSize(Instruction *start_instruction, int code_size)
	{
		while (GetCursorAddress<Instruction *>() - start_instruction < code_size * kInstructionSize)
			Nop();
		verify (GetCursorAddress<Instruction *>() - start_instruction == code_size * kInstructionSize);
	}

	void CheckBlock(bool force_checks, RuntimeBlockInfo* block)
	{
		if (mmu_enabled())
		{
			// Verify that pc == block->vaddr
			Mov(w0, block->vaddr);
			Mov(w1, block->addr);
			GenCall(checkBlockAddr);
		}

		if (force_checks)
		{
			// Verify that the block hasn't been modified
			Label blockcheck_fail;
			s32 sz = block->sh4_code_size;
			u8* ptr = GetMemPtr(block->addr, sz);
			if (ptr != NULL)
			{
				Ldr(x1, reinterpret_cast<uintptr_t>(ptr));

				while (sz > 0)
				{
					if (sz >= 8)
					{
						Ldr(x2, MemOperand(x1, 8, PostIndex));
						Ldr(x3, *(u64*)ptr);
						Cmp(x2, x3);
						sz -= 8;
						ptr += 8;
					}
					else if (sz >= 4)
					{
						Ldr(w2, MemOperand(x1, 4, PostIndex));
						Ldr(w3, *(u32*)ptr);
						Cmp(w2, w3);
						sz -= 4;
						ptr += 4;
					}
					else
					{
						Ldrh(w2, MemOperand(x1, 2, PostIndex));
						Mov(w3, *(u16*)ptr);
						Cmp(w2, w3);
						sz -= 2;
						ptr += 2;
					}
					B(ne, &blockcheck_fail);
				}
			}

			Label blockcheck_success;
			B(&blockcheck_success);
			Bind(&blockcheck_fail);
			Mov(w0, block->addr);
			GenBranch(blockCheckFail);

			Bind(&blockcheck_success);
		}

		if (mmu_enabled() && block->has_fpu_op)
		{
			// Verify that the FPU is enabled
			Mov(w0, block->vaddr);
			GenCall(checkBlockFpu);
		}
	}

	void shil_param_to_host_reg(const shil_param& param, const Register& reg)
	{
		if (param.is_imm())
		{
			Mov(reg, param._imm);
		}
		else if (param.is_reg())
		{
			if (param.is_r64f() && !regalloc.IsAllocf(param))
			{
				Ldr(reg, sh4_context_mem_operand(param._reg));
			}
			else if (param.is_r32f() || param.is_r64f())
			{
				if (regalloc.IsAllocf(param))
					Fmov(reg.W(), regalloc.MapVRegister(param, 0));
				else
					Ldr(reg.W(), sh4_context_mem_operand(param._reg));
				if (param.is_r64f())
				{
					Fmov(w7, regalloc.MapVRegister(param, 1));
					Bfm(reg, x7, 32, 31);
				}
			}
			else
			{
				if (regalloc.IsAllocg(param))
					Mov(reg.W(), regalloc.MapRegister(param));
				else
					Ldr(reg.W(), sh4_context_mem_operand(param._reg));
			}
		}
		else
		{
			verify(param.is_null());
		}
	}

	void host_reg_to_shil_param(const shil_param& param, const CPURegister& reg)
	{
		if (reg.Is64Bits())
		{
			if (regalloc.IsAllocf(param))
			{
				verify(param.count() == 2);
				Fmov(regalloc.MapVRegister(param, 0), reg.W());
				Lsr(reg.X(), reg.X(), 32);
				Fmov(regalloc.MapVRegister(param, 1), reg.W());
			}
			else
			{
				Str((const Register&)reg, sh4_context_mem_operand(param._reg));
			}
		}
		else if (regalloc.IsAllocg(param))
		{
			if (reg.IsRegister())
				Mov(regalloc.MapRegister(param), (const Register&)reg);
			else
				Fmov(regalloc.MapRegister(param), (const VRegister&)reg);
		}
		else if (regalloc.IsAllocf(param))
		{
			if (reg.IsVRegister())
				Fmov(regalloc.MapVRegister(param), (const VRegister&)reg);
			else
				Fmov(regalloc.MapVRegister(param), (const Register&)reg);
		}
		else
		{
			Str(reg, sh4_context_mem_operand(param._reg));
		}
	}

	struct CC_PS
	{
		CanonicalParamType type;
		const shil_param *prm;
	};
	std::vector<CC_PS> CC_pars;
	std::vector<const WRegister*> call_regs;
	std::vector<const XRegister*> call_regs64;
	std::vector<const VRegister*> call_fregs;
	Arm64RegAlloc regalloc;
	RuntimeBlockInfo* block = NULL;
	const int read_memory_rewrite_size = 5;	// ubfx, add, ldr for fast access. calling a handler can use more than 3 depending on offset
	const int write_memory_rewrite_size = 5; // ubfx, add, str
	Sh4Context& sh4ctx;
	Sh4CodeBuffer& codeBuffer;
};

class Arm64Dynarec : public Sh4Dynarec
{
public:
	Arm64Dynarec() {
		sh4Dynarec = this;
	}

	void init(Sh4Context& sh4ctx, Sh4CodeBuffer& codeBuffer) override
	{
		INFO_LOG(DYNAREC, "Initializing the ARM64 dynarec");
		this->sh4ctx = &sh4ctx;
		this->codeBuffer = &codeBuffer;
#ifdef FLYCAST_A35_FIGHT_JIT
		// The dispatch table needs this address at reset, before the
		// game ID is known. GenMainloop always puts the miss stub second.
		rdv_SetFailedToFindBlockHandler((void (*)())CC_RW2RX((u8 *)codeBuffer.getBase() + kInstructionSize));
#endif
	}

	void reset() override
	{
		unwinder.clear();
		::mainloop = nullptr;

		if (sh4ctx->CpuRunning)
		{
			// Force the dynarec out of mainloop() to regenerate it
			sh4ctx->CpuRunning = 0;
			restarting = true;
		}
#ifndef FLYCAST_A35_FIGHT_JIT
		else
			generate_mainloop();
#endif
		// On A35, select the FR convention at first entry or precompile.
		// This also lets bm_ResetCache unlink old blocks using the old stubs.
	}

	void mainloop(void* v_cntx) override
	{
		try {
			do {
				restarting = false;
				generate_mainloop();

				::mainloop(v_cntx);
				if (restarting && !emu.restartCpu())
					restarting = false;
			} while (restarting);
		} catch (const SH4ThrownException&) {
			ERROR_LOG(DYNAREC, "SH4ThrownException in mainloop");
			throw FlycastException("Fatal: Unhandled SH4 exception");
		}
	}

	void compile(RuntimeBlockInfo* block, bool smc_checks, bool optimise) override
	{
		verify(codeBuffer->getFreeSpace() >= 16 * 1024);

		compiler = new Arm64Assembler(*sh4ctx, *codeBuffer);

#ifdef FLYCAST_A35_FIGHT_JIT
		verify(cacheFullMmu == mmu_enabled());
		if (!compiler->compileGeometryRegion(static_cast<DynaRBI *>(block), smc_checks, optimise))
#endif
			compiler->compileBlock(block, smc_checks, optimise);

		delete compiler;
		compiler = nullptr;
	}

	void canonStart(const shil_opcode *op) override
	{
		compiler->canonStart(op);
	}

	void canonParam(const shil_opcode *op, const shil_param *par, CanonicalParamType tp) override
	{
		compiler->canonParam(*op, par, tp);
	}

	void canonCall(const shil_opcode *op, void *function) override
	{
		compiler->canonCall(op, function);
	}

	void canonFinish(const shil_opcode *op) override {
	}

	void generate_mainloop()
	{
		if (::mainloop != nullptr)
			return;
		jitWriteProtect(*codeBuffer, false);
		compiler = new Arm64Assembler(*sh4ctx, *codeBuffer);

		compiler->GenMainloop();

		delete compiler;
		compiler = nullptr;
		jitWriteProtect(*codeBuffer, true);
	}

	RuntimeBlockInfo* allocateBlock() override
	{
		generate_mainloop();
		return new DynaRBI(*sh4ctx, *codeBuffer);
	}

	void handleException(host_context_t &context) override
	{
		context.pc = (uintptr_t)::handleException;
	}

	bool rewriteCodeStore(host_context_t &context, void *faultAddress) override
	{
		if (codeBuffer == nullptr)
			return false;
		const u32 *code_ptr = (const u32 *)CC_RX2RW(context.pc);
		if ((const u8 *)code_ptr < (const u8 *)codeBuffer->getBase()
				|| (const u8 *)code_ptr >= (const u8 *)codeBuffer->getBase() + codeBuffer->getSize())
			return false;
		// only the register-offset stores of the fast memory path (GenWriteMemoryFast), which rewrite() handles
		const u32 masked = *code_ptr & 0xFFE0EC00;
		bool fastStore = masked == 0x38206800 || masked == 0x78206800 || masked == 0xB8206800 || masked == 0xF8206800;
#ifdef FLYCAST_A35_FIGHT_JIT
		fastStore = fastStore || masked == 0xBC206800 || masked == 0xFC206800;
#endif
		if (!fastStore)
			return false;
		return rewrite(context, faultAddress);
	}

	bool rewrite(host_context_t &context, void *faultAddress) override
	{
		constexpr u32 STR_LDR_MASK = 0xFFE0EC00;

		static const u32 armv8_mem_ops[] = {
				0x38E06800,		// Ldrsb
				0x78E06800,		// Ldrsh
				0xB8606800,		// Ldr w
				0xF8606800,		// Ldr x
				0x38206800,		// Strb
				0x78206800,		// Strh
				0xB8206800,		// Str w
				0xF8206800,		// Str x
		};
		static const bool read_ops[] = {
				true,
				true,
				true,
				true,
				false,
				false,
				false,
				false,
		};
		static const u32 op_sizes[] = {
				1,
				2,
				4,
				8,
				1,
				2,
				4,
				8,
		};

		if (codeBuffer == nullptr)
			// init() not called yet
			return false;
		//LOGI("Sh4Dynarec::rewrite pc %zx\n", context.pc);
		u32 *code_ptr = (u32 *)CC_RX2RW(context.pc);
		if ((u8 *)code_ptr < (u8 *)codeBuffer->getBase()
				|| (u8 *)code_ptr >= (u8 *)codeBuffer->getBase() + codeBuffer->getSize())
			return false;
		jitWriteProtect(*codeBuffer, false);
		u32 armv8_op = *code_ptr;
		bool is_read = false;
		u32 size = 0;
		bool found = false;
		u32 masked = armv8_op & STR_LDR_MASK;
		for (u32 i = 0; i < std::size(armv8_mem_ops); i++)
		{
			if (masked == armv8_mem_ops[i])
			{
				size = op_sizes[i];
				is_read = read_ops[i];
				found = true;
				break;
			}
		}
		const bool floatLoad = masked == 0xBC606800 || masked == 0xFC606800;
		const bool floatStore = masked == 0xBC206800 || masked == 0xFC206800;
#ifdef FLYCAST_A35_FIGHT_JIT
		if (floatLoad || floatStore)
		{
			found = true;
			is_read = floatLoad;
			size = (masked == 0xBC606800 || masked == 0xBC206800) ? 4 : 8;
		}
#endif
		verify(found);

#ifdef FLYCAST_A35_JIT_MAP
		const uintptr_t flatBase = reinterpret_cast<uintptr_t>(sh4ctx) + sizeof(Sh4Context);
		const uintptr_t offset = reinterpret_cast<uintptr_t>(faultAddress) - flatBase;
		if (offset < (1u << 29))
			++fastmemFaults[!is_read][offset >> 24];
#endif
		bool compact = false;
#ifdef FLYCAST_A35
		compact = reinterpret_cast<const Instruction *>(code_ptr)->GetRn() == x27.GetCode();
#endif
		u32 *code_rewrite = code_ptr - (compact ? 1 : 2);
		Arm64Assembler *assembler = new Arm64Assembler(*sh4ctx, *codeBuffer, code_rewrite);
		const bool storeQueue = !is_read && size >= 4 && (context.x0 >> 26) == 0x38;
#ifdef FLYCAST_A35
		if (compact)
		{
			const unsigned addressRegister = reinterpret_cast<const Instruction *>(code_rewrite)->GetRn();
			const unsigned resultRegister = reinterpret_cast<const Instruction *>(code_ptr)->GetRt();
			assembler->RewriteCompactMemoryAccess(is_read, size, storeQueue, addressRegister, resultRegister, floatLoad || floatStore);
		}
		else
#endif
		if (is_read)
			assembler->GenReadMemorySlow(size);
		else if (storeQueue)
			assembler->GenWriteStoreQueue(size);
		else
			assembler->GenWriteMemorySlow(size);
		assembler->Finalize(true);
		delete assembler;
		context.pc = (uintptr_t)CC_RW2RX(code_rewrite);
		jitWriteProtect(*codeBuffer, true);

		return true;
	}

private:
	Arm64Assembler* compiler = nullptr;
	bool restarting = false;
	Sh4Context *sh4ctx = nullptr;
	Sh4CodeBuffer *codeBuffer = nullptr;
};

static Arm64Dynarec instance;

u32 DynaRBI::Relink()
{
#ifdef FLYCAST_A35_FIGHT_JIT
	if (geometryRegion)
		return 0;
#endif
#ifndef NO_BLOCK_LINKING
	//printf("DynaRBI::Relink %08x\n", this->addr);
	jitWriteProtect(codeBuffer, false);
	Arm64Assembler *compiler = new Arm64Assembler(sh4ctx, codeBuffer, (u8 *)this->code + this->relink_offset);

	u32 code_size = compiler->RelinkBlock(this);
	compiler->Finalize(true);
	delete compiler;
#ifdef FLYCAST_A35_FIGHT_JIT
	if (loopEdgeOffset != 0)
	{
		compiler = new Arm64Assembler(sh4ctx, codeBuffer, (u8 *)this->code + loopEdgeOffset);
		compiler->PatchLoopEdge(this);
		compiler->Finalize(true);
		delete compiler;
	}
#endif
	jitWriteProtect(codeBuffer, true);

	return code_size;
#else
	return 0;
#endif
}

void Arm64RegAlloc::Preload(u32 reg, eReg nreg)
{
	assembler->Ldr(Register(nreg, 32), assembler->sh4_context_mem_operand((Sh4RegType)reg));
}
void Arm64RegAlloc::Writeback(u32 reg, eReg nreg)
{
	assembler->Str(Register(nreg, 32), assembler->sh4_context_mem_operand((Sh4RegType)reg));
}
void Arm64RegAlloc::Preload_FPU(u32 reg, eFReg nreg)
{
	assembler->Ldr(VRegister(nreg, 32), assembler->sh4_context_mem_operand((Sh4RegType)reg));
}
void Arm64RegAlloc::Writeback_FPU(u32 reg, eFReg nreg)
{
	assembler->Str(VRegister(nreg, 32), assembler->sh4_context_mem_operand((Sh4RegType)reg));
}
#endif	// FEAT_SHREC == DYNAREC_JIT
