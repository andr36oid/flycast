/*
    Created on: Jun 5, 2019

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
#pragma once
#include "types.h"
#include "decoder.h"
#include "hw/sh4/modules/mmu.h"
#include "ssa.h"

#include <deque>
#include <algorithm>
#include <array>
#include <map>
#include <set>
#include <vector>

#define ssa_printf(...) DEBUG_LOG(DYNAREC, __VA_ARGS__)

template<typename nreg_t, typename nregf_t, bool AllocVec2 = false>
class RegAlloc
{
public:
	RegAlloc() = default;
	virtual ~RegAlloc() = default;

	void DoAlloc(RuntimeBlockInfo* block, const nreg_t* regs_avail, const nregf_t* regsf_avail, int frBase = -1,
			int lowGprBase = -1, int r14Host = -1, int tHost = -1)
	{
		this->frBase = frBase;
		this->lowGprBase = lowGprBase;
		this->r14Host = r14Host;
		this->tHost = tHost;
		this->block = block;
		SSAOptimizer optim(block);
		optim.AddVersionPass();

		verify(host_gregs.empty());
		while (*regs_avail != (nreg_t)-1)
			host_gregs.push_back(*regs_avail++);

		verify(host_fregs.empty());
		while (*regsf_avail != (nregf_t)-1)
			host_fregs.push_back(*regsf_avail++);
	}

	void OpBegin(shil_opcode* op, int opid, bool allocateFirstResult = true)
	{
		opnum = opid;
		if (op->op == shop_ifb)
		{
			FlushAllRegs(true);
		}
		else if (mmu_enabled() && (op->op == shop_readm || op->op == shop_writem || op->op == shop_pref))
		{
			FlushAllRegs(false);
		}
		else if (op->op == shop_sync_sr)
		{
			//FlushReg(reg_sr_T, true);
			FlushReg(reg_sr_status, true);
			for (int i = reg_r0; i <= reg_r7; i++)
				FlushReg((Sh4RegType)i, true);
			for (int i = reg_r0_Bank; i <= reg_r7_Bank; i++)
				FlushReg((Sh4RegType)i, true);
		}
		else if (op->op == shop_sync_fpscr)
		{
			FlushReg(reg_fpscr, true);
			FlushReg(reg_old_fpscr, true);
			for (int i = reg_fr_0; i <= reg_xf_15; i++)
				FlushReg((Sh4RegType)i, true);
		}
		// Flush regs used by vector ops
		if (op->rs1.is_reg() && op->rs1.count() > MaxVecSize)
		{
			for (u32 i = 0; i < op->rs1.count(); i++)
				FlushReg((Sh4RegType)(op->rs1._reg + i), false);
		}
		if (op->rs2.is_reg() && op->rs2.count() > MaxVecSize)
		{
			for (u32 i = 0; i < op->rs2.count(); i++)
				FlushReg((Sh4RegType)(op->rs2._reg + i), false);
		}
		if (op->rs3.is_reg() && op->rs3.count() > MaxVecSize)
		{
			for (u32 i = 0; i < op->rs3.count(); i++)
				FlushReg((Sh4RegType)(op->rs3._reg + i), false);
		}
		if (op->op != shop_ifb)
		{
			AllocSourceReg(op->rs1);
			AllocSourceReg(op->rs2);
			AllocSourceReg(op->rs3);
			// Hard flush vector ops destination regs
			// Note that this is incorrect if a reg is both src (scalar) and dest (vec). However such an op doesn't exist.
			if (op->rd.is_reg() && op->rd.count() > MaxVecSize)
			{
				for (u32 i = 0; i < op->rd.count(); i++)
				{
					verify(reg_alloced.count((Sh4RegType)(op->rd._reg + i)) == 0 || !reg_alloced[(Sh4RegType)(op->rd._reg + i)].write_back);
					FlushReg((Sh4RegType)(op->rd._reg + i), true);
				}
			}
			if (op->rd2.is_reg() && op->rd2.count() > MaxVecSize)
			{
				for (u32 i = 0; i < op->rd2.count(); i++)
				{
					verify(reg_alloced.count((Sh4RegType)(op->rd2._reg + i)) == 0 || !reg_alloced[(Sh4RegType)(op->rd2._reg + i)].write_back);
					FlushReg((Sh4RegType)(op->rd2._reg + i), true);
				}
			}
			if (allocateFirstResult)
				AllocDestReg(op->rd);
			AllocDestReg(op->rd2);
		}
		ssa_printf("%08x  %s gregs %zd fregs %zd", block->vaddr + op->guest_offs, op->dissasm().c_str(), host_gregs.size(), host_fregs.size());
	}

	// Load guest registers that the first ops of the block read before
	// writing, all at once. An in-order core stalls when a load result is
	// used by the next instruction. Issued together, the loads overlap.
	// The scan stops at the first op that may touch guest state behind the
	// allocator's back, so every register loaded here would have been
	// allocated at the same point by the normal path.
	void PreloadLiveIns(u32 maxOps, u32 keepFreeGregs, u32 keepFreeFregs)
	{
		if (block == nullptr || mmu_enabled())
			return;
		const u32 count = std::min<u32>(maxOps, (u32)block->oplist.size());
		for (u32 i = 0; i < count; i++)
		{
			shil_opcode* op = &block->oplist[i];
			if (!IsPreloadSafeOp(op->op) || IsVectorOp(op))
				break;
			PreloadLiveIn(op->rs1, keepFreeGregs, keepFreeFregs);
			PreloadLiveIn(op->rs2, keepFreeGregs, keepFreeFregs);
			PreloadLiveIn(op->rs3, keepFreeGregs, keepFreeFregs);
		}
	}

	// Self-loop blocks ("the conditional branch at the end targets the block's
	// own start"). PlanLoop() decides whether the block can iterate with its
	// guest registers kept in host registers and, if so, gives every such
	// register one host register for the whole block ("pinned"). A pinned
	// register is never spilled, never hard flushed and never written back by
	// the per-op logic, so the mapping at the back edge is the mapping at the
	// loop head by construction. No moves are needed at the back edge.
	//
	// Registers touched by a wide (vector) operand are read and written
	// through the context by the backend. They are left to the normal
	// allocation: written back inside the iteration, reloaded on first use.
	// So are the least used registers when there are more than fit.
	//
	// Must be called right after DoAlloc() and before any code is emitted.
	// Returns LoopOk or the reason for rejecting. Emits nothing.
	enum LoopPlanResult { LoopOk, LoopBadOp, LoopControlReg, LoopTooManyGregs, LoopTooManyFregs, LoopEmpty };

	LoopPlanResult PlanLoop()
	{
		verify(reg_alloced.empty() && pinned.empty());
		if (block == nullptr || block->oplist.empty())
			return LoopEmpty;

		struct RegUse { bool liveIn; bool written; u32 count; };
		std::map<Sh4RegType, RegUse> uses;	// registers with a scalar operand, in guest register order
		std::set<Sh4RegType> unpinned;		// registers left to the normal allocation

		for (shil_opcode& op : block->oplist)
		{
			if (!IsLoopSafeOp(op.op))
				return LoopBadOp;
			const shil_param *sources[] = { &op.rs1, &op.rs2, &op.rs3 };
			for (const shil_param *param : sources)
			{
				if (!param->is_reg())
					continue;
				for (u32 i = 0; i < param->count(); i++)
				{
					Sh4RegType reg = (Sh4RegType)(param->_reg + i);
					if (HasFixedFr(reg) || FixedInt(reg) >= 0)
						continue;
					if (IsLoopControlReg(reg))
						return LoopControlReg;
					if (param->count() > MaxVecSize)
						unpinned.insert(reg);
					else
					{
						auto it = uses.find(reg);
						if (it == uses.end())
							uses[reg] = { true, false, 1 };
						else
						{
							if (!it->second.written)
								it->second.liveIn = true;
							it->second.count++;
						}
					}
				}
			}
			const shil_param *dests[] = { &op.rd, &op.rd2 };
			for (const shil_param *param : dests)
			{
				if (!param->is_reg())
					continue;
				// The backend keeps the delayed branch condition in its own register
				if (op.op == shop_jcond && param == &op.rd)
					continue;
				for (u32 i = 0; i < param->count(); i++)
				{
					Sh4RegType reg = (Sh4RegType)(param->_reg + i);
					if (HasFixedFr(reg) || FixedInt(reg) >= 0)
						continue;
					if (IsLoopControlReg(reg))
						return LoopControlReg;
					if (param->count() > MaxVecSize)
						unpinned.insert(reg);
					else
					{
						auto it = uses.find(reg);
						if (it == uses.end())
							uses[reg] = { false, true, 1 };
						else
						{
							it->second.written = true;
							it->second.count++;
						}
					}
				}
			}
		}

		// Pin the most used registers of each class. Every unpinned scalar
		// operand of a single op must still find a host register, so that
		// many are held back. Unpinned registers are correct at the back
		// edge without help: the normal rules store them inside the
		// iteration and the code after the loop head loads them again.
		bool anyPinned = false;
		for (int cls = 0; cls < 2; cls++)
		{
			const bool floats = cls == 1;
			const size_t pool = floats ? host_fregs.size() : host_gregs.size();
			std::vector<Sh4RegType> order;
			for (const auto& use : uses)
				if (IsFloat(use.first) == floats && unpinned.count(use.first) == 0)
					order.push_back(use.first);
			std::stable_sort(order.begin(), order.end(), [&uses](Sh4RegType a, Sh4RegType b) {
				return uses[a].count > uses[b].count;
			});
			for (;;)
			{
				size_t reserve = 0;
				for (shil_opcode& op : block->oplist)
				{
					size_t need = 0;
					const shil_param *params[] = { &op.rs1, &op.rs2, &op.rs3, &op.rd, &op.rd2 };
					for (const shil_param *param : params)
					{
						if (!param->is_reg() || param->count() > MaxVecSize)
							continue;
						if (op.op == shop_jcond && param == &op.rd)
							continue;
						for (u32 i = 0; i < param->count(); i++)
						{
							Sh4RegType reg = (Sh4RegType)(param->_reg + i);
							if (IsFloat(reg) == floats && unpinned.count(reg) != 0)
								need++;
						}
					}
					reserve = std::max(reserve, need);
				}
				if (order.size() + reserve <= pool)
					break;
				if (order.empty())
					return floats ? LoopTooManyFregs : LoopTooManyGregs;
				// Drop the least used one and try again
				unpinned.insert(order.back());
				order.pop_back();
			}
			anyPinned = anyPinned || !order.empty();
		}
		if (!anyPinned)
			return LoopTooManyGregs;

		for (const auto& use : uses)
		{
			const Sh4RegType reg = use.first;
			if (unpinned.count(reg) != 0)
				continue;
			u32 host_reg;
			if (IsFloat(reg))
			{
				host_reg = host_fregs.back();
				host_fregs.pop_back();
			}
			else
			{
				host_reg = host_gregs.back();
				host_gregs.pop_back();
			}
			reg_alloced[reg] = { host_reg, 0, false, false };
			pinned[reg] = { use.second.liveIn, use.second.written };
		}
		return LoopOk;
	}

	// Emit the loads of the pinned registers whose entry value is read.
	// Goes after the block's entry code, right before the loop head label.
	void LoopPreload()
	{
		for (const auto& pin : pinned)
		{
			if (!pin.second.liveIn)
				continue;
			const u32 host_reg = reg_alloced[pin.first].host_reg;
			if (IsFloat(pin.first))
				Preload_FPU(pin.first, (nregf_t)host_reg);
			else
				Preload(pin.first, (nreg_t)host_reg);
		}
	}

	// Emit the stores of every pinned register the block writes. Goes on the
	// way out of the loop. Every op of the block has run at least once by
	// then, so each of these host registers holds the current guest value.
	void LoopWriteback()
	{
		for (const auto& pin : pinned)
		{
			if (!pin.second.written)
				continue;
			const u32 host_reg = reg_alloced[pin.first].host_reg;
			if (IsFloat(pin.first))
				Writeback_FPU(pin.first, (nregf_t)host_reg);
			else
				Writeback(pin.first, (nreg_t)host_reg);
		}
	}

	bool IsPinned(Sh4RegType reg) const
	{
		return pinned.find(reg) != pinned.end();
	}

	// Host register of a pinned integer guest register
	bool PinnedHostReg(Sh4RegType reg, nreg_t& host) const
	{
		if (IsFloat(reg) || !IsPinned(reg))
			return false;
		host = (nreg_t)reg_alloced.find(reg)->second.host_reg;
		return true;
	}

	size_t PinnedCount() const { return pinned.size(); }

#ifdef FLYCAST_A35_FIGHT_JIT
	// After OpBegin, a result can go straight to the context if its
	// destination would be written back here and no later allocated
	// operand consumes that version. Wide vector reads use the context.
	bool CanStoreResult(const shil_param& dest)
	{
		for (u32 lane = 0; lane < dest.count(); ++lane)
		{
			const auto reg = static_cast<Sh4RegType>(dest._reg + lane);
			auto it = reg_alloced.find(reg);
			if (it == reg_alloced.end() || !it->second.write_back)
				return false; // includes pinned registers
			for (size_t i = opnum + 1; i < block->oplist.size(); ++i)
			{
				auto *next = &block->oplist[i];
				if (UsesReg(next, reg, dest.version[lane], false))
					return false;
				if (DefsReg(next, reg, false) || DefsReg(next, reg, true))
					break;
			}
		}
		return true;
	}

	// Drop the unfilled mappings, including for optional vector gathers.
	// Pending source evictions are still completed by OpEnd as usual.
	void StoredResult(const shil_param& dest)
	{
		for (u32 lane = 0; lane < dest.count(); ++lane)
		{
			const auto reg = static_cast<Sh4RegType>(dest._reg + lane);
			reg_alloced.at(reg).write_back = false;
			FlushReg(reg, true);
		}
	}

	// Called on a delayed conditional branch after its inputs are
	// allocated. Keep the existing T mapping until Cleanup if the slot
	// cannot change T or flush the mapping. Its usual writeback has
	// already happened. Leave loop and region plans alone.
	bool PinDelayedT()
	{
		if (!pinned.empty() || !IsAllocg(reg_sr_T))
			return false;
		for (size_t i = opnum + 1; i < block->oplist.size(); ++i)
		{
			auto *next = &block->oplist[i];
			if (!IsLoopSafeOp(next->op) || DefsReg(next, reg_sr_T, false)
					|| DefsReg(next, reg_sr_T, true))
				return false;
		}
		if (FixedInt(reg_sr_T) < 0)
			pinned[reg_sr_T] = { false, false };
		return true;
	}

	// Use the same host registers for this guest set at each block entry.
	// Versions remain local to each block's SSA allocation.
	void PinRegionRegisters(const std::array<Sh4RegType, 3>& registers)
	{
		verify(reg_alloced.empty() && pinned.empty() && host_gregs.size() > registers.size());
		for (Sh4RegType reg : registers)
		{
			reg_alloced[reg] = { (u32)host_gregs.back(), 0, false, false };
			host_gregs.pop_back();
			pinned[reg] = { true, true };
		}
	}

	static bool CanPinRegionRegisters(const RuntimeBlockInfo& block, const std::array<Sh4RegType, 3>& registers)
	{
		for (const shil_opcode& op : block.oplist)
		{
			if (!IsLoopSafeOp(op.op))
				return false;
			std::set<Sh4RegType> localRegisters;
			for (const shil_param *param : { &op.rs1, &op.rs2, &op.rs3, &op.rd, &op.rd2 })
			{
				if (!param->is_r32i() || (op.op == shop_jcond && param == &op.rd))
					continue;
				if (std::find(registers.begin(), registers.end(), param->_reg) == registers.end())
					localRegisters.insert(param->_reg);
			}
			// x19–x25 are available when w26 holds the cycle budget.
			if (localRegisters.size() + registers.size() > 7)
				return false;
		}
		return true;
	}
#endif

	void OpEnd(shil_opcode* op)
	{
		for (Sh4RegType reg : pending_flushes)
		{
			verify(!reg_alloced[reg].write_back);
			reg_alloced.erase(reg);
		}
		pending_flushes.clear();

		// Flush normally
		for (auto const& reg : reg_alloced)
			FlushReg(reg.first, false);

		// Hard flush all dirty regs. Useful for troubleshooting
//		while (!reg_alloced.empty())
//		{
//			auto it = reg_alloced.begin();
//
//			if (it->second.dirty)
//				it->second.write_back = true;
//			FlushReg(it->first, true);
//		}

		// Final writebacks
		if (op >= &block->oplist.back())
		{
			FlushAllRegs(false);
			final_opend = true;
		}
	}

	void SetOpnum(int num)
	{
		fast_forwarding = true;
		for (int i = 0; i < num; i++)
		{
			shil_opcode* op = &block->oplist[i];
			OpBegin(op, i);
			OpEnd(op);
		}
		OpBegin(&block->oplist[num], num);
		fast_forwarding = false;
	}

	bool IsAllocAny(const shil_param& prm)
	{
		if (prm.is_reg())
		{
			bool rv = IsAllocAny(prm._reg);
			if (prm.count() != 1)
			{
				for (u32 i = 1; i < prm.count(); i++)
					verify(IsAllocAny((Sh4RegType)(prm._reg + i)) == rv);
			}
			return rv;
		}
		else
		{
			return false;
		}
	}

	bool IsAllocg(const shil_param& prm)
	{
		if (prm.is_reg())
		{
			if (prm.count() > MaxVecSize)
				return false;
			return IsAllocg(prm._reg);
		}
		else
		{
			return false;
		}
	}

	bool IsAllocf(const shil_param& prm)
	{
		if (prm.is_reg())
		{
			if (prm.count() > MaxVecSize)
				return false;
			return IsAllocf(prm._reg);
		}
		else
		{
			return false;
		}
	}

	nreg_t mapg(const shil_param& prm)
	{
		verify(IsAllocg(prm));
		verify(prm.count() == 1);
		return mapg(prm._reg);
	}

	nregf_t mapf(const shil_param& prm, int index = 0)
	{
		verify(IsAllocf(prm));
		verify(prm.count() <= MaxVecSize);
		return mapf((Sh4RegType)(prm._reg + index));
	}

	bool cachedFloat(Sh4RegType reg, u16 version, nregf_t& host) const
	{
		const auto cached = reg_alloced.find(reg);
		if (!IsFloat(reg) || cached == reg_alloced.end() || cached->second.version != version)
			return false;
		host = static_cast<nregf_t>(cached->second.host_reg);
		return true;
	}

	bool reg_used(nreg_t host_reg)
	{
		for (auto const& reg : reg_alloced)
			if ((nreg_t)reg.second.host_reg == host_reg && !IsFloat(reg.first))
				return true;
		return false;
	}

	bool regf_used(nregf_t host_reg)
	{
		for (auto const& reg : reg_alloced)
			if ((nregf_t)reg.second.host_reg == host_reg && IsFloat(reg.first))
				return true;
		return false;
	}

	void Cleanup() {
		verify(final_opend || block->oplist.empty());
		final_opend = false;
		// Pinned registers were stored by LoopWriteback()
		for (const auto& pin : pinned)
			verify(!reg_alloced[pin.first].write_back);
		pinned.clear();
		FlushAllRegs(true);
		verify(reg_alloced.empty());
		verify(pending_flushes.empty());
		block = NULL;
		host_fregs.clear();
		host_gregs.clear();
	}

	virtual void Preload(u32 reg, nreg_t nreg) = 0;
	virtual void Writeback(u32 reg, nreg_t nreg) = 0;

	virtual void Preload_FPU(u32 reg, nregf_t nreg) = 0;
	virtual void Writeback_FPU(u32 reg, nregf_t nreg) = 0;

private:
	struct reg_alloc {
		u32 host_reg;
		u16 version;
		bool write_back;
		bool dirty;
	};
	static constexpr u32 MaxVecSize = AllocVec2 ? 2 : 1;

	static bool IsFloat(Sh4RegType reg)
	{
		return reg >= reg_fr_0 && reg <= reg_xf_15;
	}

	// Like fixed FRs, these mappings live outside the local spill pool.
	// In particular CanStoreResult must never discard a pinned result.
	int lowGprBase = -1;
	int r14Host = -1;
	int tHost = -1;
	int FixedInt(Sh4RegType reg) const
	{
		if (lowGprBase >= 0 && reg >= reg_r0 && reg <= reg_r7)
			return lowGprBase + (reg - reg_r0);
		if (reg == reg_r14)
			return r14Host;
		if (reg == reg_sr_T)
			return tHost;
		return -1;
	}

	nreg_t mapg(Sh4RegType reg)
	{
		const int fixed = FixedInt(reg);
		if (fixed >= 0)
			return (nreg_t)fixed;
		verify(reg_alloced.count(reg));
		return (nreg_t)reg_alloced[reg].host_reg;
	}

	// A fixed FR bank belongs to the main loop, outside reg_alloced.
	// No per-op spills, direct result stores, vector flushes, loop or
	// region allocations may evict or write back these mappings.
	int frBase = -1;
	bool HasFixedFr(Sh4RegType reg) const
	{
		return frBase >= 0 && reg >= reg_fr_0 && reg <= reg_fr_15;
	}

	nregf_t mapf(Sh4RegType reg)
	{
		if (HasFixedFr(reg))
			return (nregf_t)(frBase + reg - reg_fr_0);
		verify(reg_alloced.count(reg));
		return (nregf_t)reg_alloced[reg].host_reg;
	}

	bool IsAllocf(Sh4RegType reg)
	{
		if (!IsFloat(reg))
			return false;
		return HasFixedFr(reg) || reg_alloced.find(reg) != reg_alloced.end();
	}

	bool IsAllocg(Sh4RegType reg)
	{
		if (IsFloat(reg))
			return false;
		return FixedInt(reg) >= 0 || reg_alloced.find(reg) != reg_alloced.end();
	}

	bool IsAllocAny(Sh4RegType reg)
	{
		return IsAllocg(reg) || IsAllocf(reg);
	}

	void WriteBackReg(Sh4RegType reg_num, struct reg_alloc& reg_alloc)
	{
		if (reg_alloc.write_back)
		{
			if (!fast_forwarding)
			{
				if (IsFloat(reg_num))
				{
					ssa_printf("WB %s.%d <- xmm%d", name_reg(reg_num).c_str(), reg_alloc.version, reg_alloc.host_reg);
					Writeback_FPU(reg_num, (nregf_t)reg_alloc.host_reg);
				}
				else
				{
					ssa_printf("WB %s.%d <- %cx", name_reg(reg_num).c_str(), reg_alloc.version, 'a' + reg_alloc.host_reg);
					Writeback(reg_num, (nreg_t)reg_alloc.host_reg);
				}
			}
			reg_alloc.write_back = false;
			reg_alloc.dirty = false;
		}
	}

	void FlushReg(Sh4RegType reg_num, bool hard)
	{
		auto reg = reg_alloced.find(reg_num);
		if (reg != reg_alloced.end())
		{
			WriteBackReg(reg->first, reg->second);
			if (hard)
			{
				verify(pinned.empty() || !IsPinned(reg_num));
				u32 host_reg = reg->second.host_reg;
				reg_alloced.erase(reg);
				if (IsFloat(reg_num))
					host_fregs.push_front((nregf_t)host_reg);
				else
					host_gregs.push_front((nreg_t)host_reg);
			}
		}
	}

	void FlushAllRegs(bool hard)
	{
		if (hard)
		{
			while (!reg_alloced.empty())
				FlushReg(reg_alloced.begin()->first, true);
		}
		else
		{
			for (auto const& reg : reg_alloced)
				FlushReg(reg.first, false);
		}
	}

	void AllocSourceReg(const shil_param& param)
	{
		if (!param.is_reg() || param.count() > MaxVecSize)
			return;
		for (u32 i = 0; i < param.count(); i++)
		{
			Sh4RegType sh4reg = (Sh4RegType)(param._reg + i);
			if (HasFixedFr(sh4reg) || FixedInt(sh4reg) >= 0)
				continue;
			auto it = reg_alloced.find(sh4reg);
			if (it == reg_alloced.end())
			{
				u32 host_reg;
				if (param.is_r32i())
				{
					if (host_gregs.empty())
					{
						SpillReg(false, true);
						verify(!host_gregs.empty());
					}
					host_reg = host_gregs.back();
					host_gregs.pop_back();
				}
				else
				{
					if (host_fregs.empty())
					{
						SpillReg(true, true);
						verify(!host_fregs.empty());
					}
					host_reg = host_fregs.back();
					host_fregs.pop_back();
				}
				reg_alloced[sh4reg] = { host_reg, param.version[i], false, false };
				if (!fast_forwarding)
				{
					if (IsFloat(sh4reg))
					{
						ssa_printf("PL %s.%d -> xmm%d", name_reg(sh4reg).c_str(), param.version[i], host_reg);
						Preload_FPU(sh4reg, (nregf_t)host_reg);
					}
					else
					{
						ssa_printf("PL %s.%d -> %cx", name_reg(sh4reg).c_str(), param.version[i], 'a' + host_reg);
						Preload(sh4reg, (nreg_t)host_reg);
					}
				}
			}
		}
	}

	bool NeedsWriteBack(Sh4RegType reg, u32 version)
	{
		// Stored on the way out of the loop only. PlanLoop() made sure no op
		// of the block reads this register from the context.
		if (IsPinned(reg))
			return false;
		for (size_t i = opnum + 1; i < block->oplist.size(); i++)
		{
			shil_opcode* op = &block->oplist[i];
			// if a subsequent op needs all or some regs flushed to mem
			// TODO we could look at the ifb op to optimize what to flush
			if (op->op == shop_ifb || (mmu_enabled() && (op->op == shop_readm || op->op == shop_writem || op->op == shop_pref)))
				return true;
			if (op->op == shop_sync_sr && (/*reg == reg_sr_T ||*/ reg == reg_sr_status || (reg >= reg_r0 && reg <= reg_r7)
					|| (reg >= reg_r0_Bank && reg <= reg_r7_Bank)))
				return true;
			if (op->op == shop_sync_fpscr && (reg == reg_fpscr || reg == reg_old_fpscr || (reg >= reg_fr_0 && reg <= reg_xf_15)))
				return true;
			if (op->op == shop_div1 && reg == reg_sr_status)
				return true;
			// if reg is used by a subsequent vector op that doesn't use reg allocation
			if (UsesReg(op, reg, version, true))
				return true;
			// no writeback needed if redefined
			if (DefsReg(op, reg, true))
				return false;
			if (DefsReg(op, reg, false))
				return false;
		}

		return true;
	}

	void AllocDestReg(const shil_param& param)
	{
		if (!param.is_reg() || param.count() > MaxVecSize)
			return;
		for (u32 i = 0; i < param.count(); i++)
		{
			Sh4RegType sh4reg = (Sh4RegType)(param._reg + i);
			if (HasFixedFr(sh4reg) || FixedInt(sh4reg) >= 0)
				continue;
			auto it = reg_alloced.find(sh4reg);
			if (it == reg_alloced.end())
			{
				u32 host_reg;
				if (param.is_r32i())
				{
					if (host_gregs.empty())
					{
						SpillReg(false, false);
						verify(!host_gregs.empty());
					}
					host_reg = host_gregs.back();
					host_gregs.pop_back();
				}
				else
				{
					if (host_fregs.empty())
					{
						SpillReg(true, false);
						verify(!host_fregs.empty());
					}
					host_reg = host_fregs.back();
					host_fregs.pop_back();
				}
				reg_alloced[sh4reg] = { host_reg, param.version[i], NeedsWriteBack(sh4reg, param.version[i]), true };
				if (param.is_r32i())
					ssa_printf("   %s.%d -> %cx %s", name_reg(sh4reg).c_str(), param.version[i], 'a' + host_reg, reg_alloced[sh4reg].write_back ? "(wb)" : "");
				else
					ssa_printf("   %s.%d -> xmm%d %s", name_reg(sh4reg).c_str(), param.version[i], host_reg, reg_alloced[sh4reg].write_back ? "(wb)" : "");
			}
			else
			{
				reg_alloc& reg = reg_alloced[sh4reg];
				verify(!reg.write_back);
				reg.write_back = NeedsWriteBack(sh4reg, param.version[i]);
				reg.dirty = true;
				reg.version = param.version[i];
			}
			verify(reg_alloced[sh4reg].dirty);
		}
	}

	void SpillReg(bool freg, bool source)
	{
		Sh4RegType spilled_reg = Sh4RegType::NoReg;
		int latest_use = -1;

		for (auto const& reg : reg_alloced)
		{
			if (IsFloat(reg.first) != freg)
				continue;
			if (IsPinned(reg.first))
				continue;
			// Don't spill already spilled regs
			bool pending = false;
			for (auto& pending_reg : pending_flushes)
				if (pending_reg == reg.first)
				{
					pending = true;
					break;
				}
			if (pending)
				continue;

			// Don't spill current op scalar dest regs
			shil_opcode* op = &block->oplist[opnum];
			if (DefsReg(op, reg.first, false))
				continue;

			// Find the first use, but ignore vec ops
			int first_use = -1;
			for (u32 i = opnum + (source ? 0 : 1); i < (u32)block->oplist.size(); i++)
			{
				op = &block->oplist[i];
				// Vector ops don't use reg alloc
				if (UsesReg(op, reg.first, reg.second.version, false))
				{
					first_use = i;
					break;
				}
			}
			if (first_use == -1)
			{
				latest_use = -1;
				spilled_reg = reg.first;
				break;
			}
			if (first_use > latest_use && first_use > opnum)
			{
				latest_use = first_use;
				spilled_reg = reg.first;
			}
		}
		if (latest_use != -1)
		{
			ssa_printf("RegAlloc: non optimal alloc? reg %s used in op %d", name_reg(spilled_reg).c_str(), latest_use);
			spills++;
			// need to write-back if dirty so reload works
			if (reg_alloced[spilled_reg].dirty)
				reg_alloced[spilled_reg].write_back = true;
		}
		verify(spilled_reg != Sh4RegType::NoReg);

		if (source)
			FlushReg(spilled_reg, true);
		else
		{
			// Delay the eviction of spilled regs from the map due to dest register allocation.
			// It's possible that the same host reg is allocated to a source operand
			// and to the (future) dest operand. In this case we want to keep both mappings
			// until the current op is done.
			WriteBackReg(spilled_reg, reg_alloced[spilled_reg]);
			u32 host_reg = reg_alloced[spilled_reg].host_reg;
			if (IsFloat(spilled_reg))
				host_fregs.push_front((nregf_t)host_reg);
			else
				host_gregs.push_front((nreg_t)host_reg);
			pending_flushes.push_back(spilled_reg);
		}
	}

	// Ops the backend compiles without reading or writing scalar guest
	// registers through the context, without leaving the block and without
	// raising a guest exception when the MMU is off. fipr and ftrv use the
	// context for their vector operands only: PlanLoop() does not pin those.
	static bool IsLoopSafeOp(shilop op)
	{
		switch (op)
		{
		case shop_mov32: case shop_mov64:
		case shop_jcond:
		case shop_readm: case shop_writem: case shop_pref:
		case shop_and: case shop_or: case shop_xor: case shop_not:
		case shop_add: case shop_sub: case shop_neg:
		case shop_shl: case shop_shr: case shop_sar: case shop_ror:
		case shop_adc: case shop_sbc: case shop_negc:
		case shop_rocl: case shop_rocr: case shop_swaplb: case shop_xtrct:
		case shop_shld: case shop_shad:
		case shop_ext_s8: case shop_ext_s16:
		case shop_mul_u16: case shop_mul_s16: case shop_mul_i32:
		case shop_mul_u64: case shop_mul_s64:
		case shop_test: case shop_seteq: case shop_setge: case shop_setgt:
		case shop_setae: case shop_setab:
		case shop_fadd: case shop_fsub: case shop_fmul: case shop_fdiv:
		case shop_fabs: case shop_fneg: case shop_fsqrt: case shop_fmac:
		case shop_fsetgt: case shop_fseteq:
		case shop_cvt_f2i_t: case shop_cvt_i2f_n: case shop_cvt_i2f_z:
		case shop_fipr: case shop_ftrv:
			return true;
		default:
			return false;
		}
	}

	// Registers with side effects or a second meaning for the dispatcher
	static bool IsLoopControlReg(Sh4RegType reg)
	{
		return reg == reg_sr_status || reg == reg_fpscr || reg == reg_old_fpscr || reg == reg_pc_dyn
				|| (reg >= reg_r0_Bank && reg <= reg_r7_Bank);
	}

	static bool IsPreloadSafeOp(shilop op)
	{
		switch (op)
		{
		case shop_mov32: case shop_mov64:
		case shop_jdyn: case shop_jcond:
		case shop_readm: case shop_writem:
		case shop_and: case shop_or: case shop_xor: case shop_not:
		case shop_add: case shop_sub: case shop_neg:
		case shop_shl: case shop_shr: case shop_sar: case shop_ror:
		case shop_adc: case shop_sbc: case shop_negc:
		case shop_rocl: case shop_rocr: case shop_swaplb: case shop_xtrct:
		case shop_ext_s8: case shop_ext_s16:
		case shop_mul_u16: case shop_mul_s16: case shop_mul_i32:
		case shop_mul_u64: case shop_mul_s64:
		case shop_test: case shop_seteq: case shop_setge: case shop_setgt:
		case shop_setae: case shop_setab:
		case shop_fadd: case shop_fsub: case shop_fmul: case shop_fdiv:
		case shop_fabs: case shop_fneg: case shop_fmac:
		case shop_fsetgt: case shop_fseteq:
		case shop_cvt_f2i_t: case shop_cvt_i2f_n: case shop_cvt_i2f_z:
			return true;
		default:
			return false;
		}
	}

	void PreloadLiveIn(const shil_param& param, u32 keepFreeGregs, u32 keepFreeFregs)
	{
		if (!param.is_reg() || param.count() > MaxVecSize)
			return;
		for (u32 i = 0; i < param.count(); i++)
		{
			Sh4RegType reg = (Sh4RegType)(param._reg + i);
			// Version 0 is the value the block was entered with.
			if (param.version[i] != 0 || reg == reg_sr_status || reg == reg_fpscr || reg == reg_old_fpscr)
				return;
			if (reg_alloced.find(reg) != reg_alloced.end())
				return;
		}
		if (param.is_r32i())
		{
			if (host_gregs.size() < param.count() + keepFreeGregs)
				return;
		}
		else if (host_fregs.size() < param.count() + keepFreeFregs)
			return;
		AllocSourceReg(param);
	}

	bool IsVectorOp(shil_opcode* op)
	{
		return op->rs1.count() > MaxVecSize
				|| op->rs2.count() > MaxVecSize
				|| op->rs3.count() > MaxVecSize
				|| op->rd.count() > MaxVecSize
				|| op->rd2.count() > MaxVecSize;
	}

	bool UsesReg(shil_opcode* op, Sh4RegType reg, u32 version, bool vector)
	{
		if (op->rs1.is_reg() && reg >= op->rs1._reg && reg < (Sh4RegType)(op->rs1._reg + op->rs1.count())
				&& version == op->rs1.version[reg - op->rs1._reg]
				&& vector == (op->rs1.count() > MaxVecSize))
			return true;
		if (op->rs2.is_reg() && reg >= op->rs2._reg && reg < (Sh4RegType)(op->rs2._reg + op->rs2.count())
				&& version == op->rs2.version[reg - op->rs2._reg]
				&& vector == (op->rs2.count() > MaxVecSize))
			return true;
		if (op->rs3.is_reg() && reg >= op->rs3._reg && reg < (Sh4RegType)(op->rs3._reg + op->rs3.count())
				&& version == op->rs3.version[reg - op->rs3._reg]
				&& vector == (op->rs3.count() > MaxVecSize))
			return true;

		return false;
	}

	bool DefsReg(shil_opcode* op, Sh4RegType reg, bool vector)
	{
		if (op->rd.is_reg() && reg >= op->rd._reg && reg < (Sh4RegType)(op->rd._reg + op->rd.count())
				&& vector == (op->rd.count() > MaxVecSize))
			return true;
		if (op->rd2.is_reg() && reg >= op->rd2._reg && reg < (Sh4RegType)(op->rd2._reg + op->rd2.count())
				&& vector == (op->rd2.count() > MaxVecSize))
			return true;
		return false;
	}
#if 0
	// Currently unused. Doesn't seem to help much
	bool DefsReg(int from, int to, Sh4RegType reg)
	{
		for (int i = from; i <= to; i++)
		{
			shil_opcode* op = &block->oplist[i];
			if (op->rd.is_reg() && reg >= op->rd._reg && reg < (Sh4RegType)(op->rd._reg + op->rd.count()))
				return true;
			if (op->rd2.is_reg() && reg >= op->rd2._reg && reg < (Sh4RegType)(op->rd2._reg + op->rd2.count()))
				return true;
		}
		return false;
	}

	bool EarlyLoad(int cur_op, int early_op)
	{
		shil_opcode* op = &block->oplist[cur_op];
		shil_opcode* next_op = &block->oplist[early_op];
		if (next_op->op == shop_ifb || next_op->op == shop_sync_sr || next_op->op == shop_sync_fpscr)
			return false;
		if (next_op->rs1.is_r32() && !DefsReg(cur_op, early_op - 1, next_op->rs1._reg))
		{
			if ((next_op->rs1.is_r32i() && !host_gregs.empty())
					|| (next_op->rs1.is_r32f() && !host_fregs.empty()))
			{
				ssa_printf("Early loading (+%d) rs1: %s", early_op - cur_op, name_reg(next_op->rs1._reg).c_str());
				AllocSourceReg(next_op->rs1);
			}
		}
		if (next_op->rs2.is_r32() && !DefsReg(cur_op, early_op - 1, next_op->rs2._reg))
		{
			if ((next_op->rs2.is_r32i() && !host_gregs.empty())
					|| (next_op->rs2.is_r32f() && !host_fregs.empty()))
			{
				ssa_printf("Early loading (+%d) rs2: %s", early_op - cur_op, name_reg(next_op->rs1._reg).c_str());
				AllocSourceReg(next_op->rs2);
			}
		}
		if (next_op->rs3.is_r32() && !DefsReg(cur_op, early_op - 1, next_op->rs3._reg))
		{
			if ((next_op->rs3.is_r32i() && !host_gregs.empty())
					|| (next_op->rs3.is_r32f() && !host_fregs.empty()))
			{
				ssa_printf("Early loading (+%d) rs3: %s", early_op - cur_op, name_reg(next_op->rs1._reg).c_str());
				AllocSourceReg(next_op->rs3);
			}
		}
		return true;
	}
#endif

	RuntimeBlockInfo* block = NULL;
	std::deque<nreg_t> host_gregs;
	std::deque<nregf_t> host_fregs;
	std::vector<Sh4RegType> pending_flushes;
	std::map<Sh4RegType, reg_alloc> reg_alloced;
	struct pinned_reg {
		bool liveIn;	// read before it is written: loaded ahead of the loop head
		bool written;	// stored on the way out of the loop
	};
	std::map<Sh4RegType, pinned_reg> pinned;
	int opnum = 0;

	bool final_opend = false;
	bool fast_forwarding = false;
public:
	u32 spills = 0;
};
