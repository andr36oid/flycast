/*
	Tiny cute block manager. Doesn't keep block graphs or anything fancy ...
	Its based on a simple hashed-lists idea
*/

#include <algorithm>
#include <set>
#include <map>
#include <memory>
#include <unordered_set>
#include "blockmanager.h"
#include "ngen.h"

#include "hw/sh4/sh4_core.h"
#include "hw/sh4/sh4_interrupts.h"
#include "hw/sh4/sh4_mem.h"
#include "hw/sh4/sh4_opcode_list.h"
#include "hw/sh4/sh4_sched.h"
#include "hw/sh4/modules/mmu.h"
#include "oslib/virtmem.h"
#include "cfg/option.h"
#include <unordered_map>

#if defined(__unix__) && defined(DYNA_OPROF)
#include <opagent.h>
op_agent_t          oprofHandle;
#endif

#if FEAT_SHREC != DYNAREC_NONE


typedef std::vector<RuntimeBlockInfoPtr> bm_List;
typedef std::set<RuntimeBlockInfoPtr> bm_Set;
typedef std::map<void*, RuntimeBlockInfoPtr> bm_Map;

static bm_Set all_temp_blocks;
static bm_List del_blocks;

static u32 pageCount;
bool *unprotected_pages;
static std::set<RuntimeBlockInfo*> *blocks_per_page;

static bm_Map blkmap;
// Precompiled blocks get normal code-page invalidation immediately, but stay
// out of the dispatch table until the first miss for this guest PC.
static std::unordered_map<u32, RuntimeBlockInfo *> prepared;
static u32 activated;

// Stats
u32 protected_blocks;
u32 unprotected_blocks;

// Keep code pages protected (config::KeepCodeProtected, from Deadcast). Upstream unprotects a page of
// code for good on its first write, and every block compiled there afterwards checks its code each time
// it runs. In this mode, without the MMU and with virtmem:
// - A store of translated code that faults on a page of code is moved to its slow path for good
//   (Sh4Dynarec::rewriteCodeStore); the slow path (addrspace::writet) writes past the protection
//   through an unlocked mirror of RAM and throws away only the blocks whose bytes it changed
//   (bm_CodeWrite). The first store also retires timing-sensitive exits.
// - Any other write (C++ code, DMA) throws the page's blocks away and unlocks it, without marking it
//   unprotected: the next block compiled there locks it again. A page that does this more than
//   FaultLimit times in a second goes back to upstream's way until the next cache reset.
// - A page is unlocked when its last block goes.
// - A word read into a constant that gets written is data from then on (dataWords).
static bool keepProtected;
// Android selects the page size at runtime. Reserve for 4 KiB, the minimum.
static constexpr size_t MaxCodePages = RAM_SIZE_MAX / 4096;
// Match upstream branch folding independently of physical protection.
static bool writtenCodePage[MaxCodePages];

bool bm_CanSkipBranch(const RuntimeBlockInfo& block)
{
	if (!keepProtected)
		return true;
	return !writtenCodePage[(block.addr & RAM_MASK) / PAGE_SIZE]
			&& !writtenCodePage[((block.addr + block.sh4_code_size - 1) & RAM_MASK) / PAGE_SIZE];
}
u8 *bm_codeLocked;
static u16 *pageFaults;
static std::unordered_set<u32> dataWords;
constexpr u16 FaultLimit = 100;

#ifdef NO_REND
// Host measurements span cache resets. Count a physical RAM page just
// once per game, and distinguish page-wide from selective invalidation.
static struct {
	bool lost[MaxCodePages];
	u32 pages;
	u32 pageDrops;
	u32 selectiveDrops;
	u32 rewrites;
} protectionStats;

void bm_NoteStoreRewrite()
{
	++protectionStats.rewrites;
}

void bm_ReportProtection()
{
#ifdef FLYCAST_A35_AICA_DEFERRED
	const int sound = config::AicaWorker;
#else
	const int sound = 0;
#endif
	NOTICE_LOG(DYNAREC, "Code protection: option=%d active=%d wait=%d sound=%d pages=%u page_drops=%u selective_drops=%u rewrites=%u",
			(int)keepProtected, (int)bm_KeepCodeProtected(), (int)config::WaitLoopSkip, sound,
			protectionStats.pages, protectionStats.pageDrops, protectionStats.selectiveDrops, protectionStats.rewrites);
	protectionStats = {};
}
#endif

bool bm_KeepCodeProtected()
{
	return keepProtected && !mmu_enabled() && addrspace::virtmemEnabled();
}

#define FPCA(x) ((DynarecCodeEntryPtr&)p_sh4rcb->fpcb[(x>>1)&FPCB_MASK])

// addr must be a physical address
// This returns an executable address
static DynarecCodeEntryPtr DYNACALL bm_GetCode(u32 addr)
{
	DynarecCodeEntryPtr rv = FPCA(addr);

	return rv;
}

// addr must be a virtual address
// This returns an executable address
DynarecCodeEntryPtr DYNACALL bm_GetCodeByVAddr(u32 addr)
{
	if (!mmu_enabled())
		return bm_GetCode(addr);

	if (addr & 1)
	{
		switch (addr)
		{
#ifdef USE_WINCE_HACK
		case 0xfffffde7: // GetTickCount
			// This should make this syscall faster
			Sh4cntx.r[0] = sh4_sched_now64() * 1000 / SH4_MAIN_CLOCK;
			Sh4cntx.pc = Sh4cntx.pr;
			Sh4cntx.cycle_counter -= 100;
			break;

		case 0xfffffd05: // QueryPerformanceCounter(u64 *)
			{
				bool isRam;
				u64 *ptr;
				u32 paddr;
				if (rdv_writeMemImmediate(Sh4cntx.r[4], sizeof(u64), (void*&)ptr, isRam, paddr) && isRam)
				{
					*ptr = sh4_sched_now64() >> 4;
					Sh4cntx.r[0] = 1;
					Sh4cntx.pc = Sh4cntx.pr;
					Sh4cntx.cycle_counter -= 100;
				}
				else
				{
					Do_Exception(addr, Sh4Ex_AddressErrorRead);
				}
			}
			break;
		case 0xfffffded: // GetProcAddressW
			{
				// Intercept the dricas authentication function and replace it with a stub (Hundred Swords, Rune Jade)
				static constexpr u16 Function[] = { 'U', 'A', '_', 'Q', 'u', 'e', 'r', 'y', 'D', '\0' };
				bool success = false;
				u32 vaddr = Sh4cntx.r[5];
				if ((vaddr & 0xffff0000) != 0) // not an ordinal
				{
					u32 pa = 0;
					for (unsigned i = 0; ; i++)
					{
						if (pa == 0 && mmu_full_lookup(vaddr, nullptr, pa) != MmuError::NONE)
							break;
						u16 c = ReadMem16_nommu(pa);
						if (c != Function[i])
							break;
						if (c == 0) {
							success = true;
							break;
						}
						vaddr += 2;
						if ((vaddr & 0xfff) == 0)
							pa = 0;
						else
							pa += 2;
					}
				}
				if (success)
				{
					INFO_LOG(DYNAREC, "GetProcAddressW('UA_QueryD') intercepted");
					Sh4cntx.r[0] = 0xffff0001;
					Sh4cntx.pc = Sh4cntx.pr;
				}
				else {
					Do_Exception(addr, Sh4Ex_AddressErrorRead);
				}
			}
			break;
		case 0xffff0001:	// UA_QueryD stub
			DEBUG_LOG(DYNAREC, "UA_QueryD called");
			Sh4cntx.r[0] = 0;
			Sh4cntx.pc = Sh4cntx.pr;
			break;
#endif

		default:
			Do_Exception(addr, Sh4Ex_AddressErrorRead);
			break;
		}
		addr = Sh4cntx.pc;
	}

	u32 paddr;
	MmuError rv = mmu_instruction_translation(addr, paddr);
	if (rv != MmuError::NONE)
	{
		DoMMUException(addr, rv, MMU_TT_IREAD);
		mmu_instruction_translation(Sh4cntx.pc, paddr);
	}

	return bm_GetCode(paddr);
}

// addr must be a physical address
// This returns an executable address
RuntimeBlockInfoPtr DYNACALL bm_GetBlock(u32 addr)
{
	DynarecCodeEntryPtr cde = bm_GetCode(addr);  // Returns RX ptr

	if (cde == ngen_FailedToFindBlock)
		return NULL;
	else
		return bm_GetBlock((void*)cde);  // Returns RX pointer
}

// This takes a RX address and returns the info block ptr (RW space)
RuntimeBlockInfoPtr bm_GetBlock(void* dynarec_code)
{
	if (blkmap.empty())
		return NULL;

	void *dynarecrw = CC_RX2RW(dynarec_code);
	// Returns a block who's code addr is bigger than dynarec_code (or end)
	auto iter = blkmap.upper_bound(dynarecrw);
	if (iter == blkmap.begin())
		return NULL;
	iter--;  // Need to go back to find the potential candidate

	// However it might be out of bounds, check for that
	if (!iter->second->containsCode(dynarecrw))
		return NULL;

	return iter->second;
}

static void bm_CleanupDeletedBlocks()
{
	del_blocks.clear();
}

// Takes RX pointer and returns a RW pointer
RuntimeBlockInfoPtr bm_GetStaleBlock(void* dynarec_code)
{
	void *dynarecrw = CC_RX2RW(dynarec_code);
	if (del_blocks.empty())
		return NULL;
	// Start from the end to get the youngest one
	auto it = del_blocks.end();
	do
	{
		--it;
		if ((*it)->containsCode(dynarecrw))
			return *it;
	} while (it != del_blocks.begin());

	return NULL;
}

bool bm_HasPreparedBlock(u32 paddr)
{
	return prepared.count((paddr >> 1) & FPCB_MASK) != 0;
}

DynarecCodeEntryPtr bm_ActivateBlock(u32 vaddr)
{
	if (prepared.empty())
		return nullptr;
	u32 addr = vaddr;
	if (mmu_enabled() && mmu_instruction_translation(vaddr, addr) != MmuError::NONE)
		return nullptr;
	auto it = prepared.find((addr >> 1) & FPCB_MASK);
	if (it == prepared.end())
		return nullptr;
	RuntimeBlockInfo *block = it->second;
	// First use can occur just after Stop() in a block ending a frame.
	// Such exits must go back to the main loop, not link to a successor.
	// Let the normal compiler handle that case and any change of mode.
	if (!Sh4cntx.CpuRunning || block->addr != addr || block->vaddr != vaddr
			|| (block->has_fpu_op && (Sh4cntx.sr.FD || block->fpu_cfg.full != Sh4cntx.fpscr.full)))
	{
		bm_DiscardBlock(block);
		return nullptr;
	}
	prepared.erase(it);
	FPCA(addr) = (DynarecCodeEntryPtr)CC_RW2RX(block->code);
	activated++;
	return block->code;
}

void bm_AddBlock(RuntimeBlockInfo* blk, bool prepare)
{
	RuntimeBlockInfoPtr block(blk);
	if (block->temp_block)
		all_temp_blocks.insert(block);
	auto iter = blkmap.find((void*)blk->code);
	if (iter != blkmap.end()) {
		ERROR_LOG(DYNAREC, "DUP: %08X %p %08X %p", iter->second->addr, iter->second->code, block->addr, block->code);
		die("Duplicated block");
	}
	blkmap[(void*)block->code] = block;

	verify((void*)bm_GetCode(block->addr) == (void*)ngen_FailedToFindBlock);
	if (prepare)
		prepared.emplace((block->addr >> 1) & FPCB_MASK, block.get());
	else
		FPCA(block->addr) = (DynarecCodeEntryPtr)CC_RW2RX(block->code);

#ifdef DYNA_OPROF
	if (oprofHandle)
	{
		char fname[512];

		snprintf(fname, sizeof(fname), "sh4:%08X,c:%d,s:%d,h:%d", block->addr, block->guest_cycles, block->guest_opcodes, block->host_opcodes);

		if (op_write_native_code(oprofHandle, fname, (uint64_t)block->code, (void*)block->code, block->host_code_size) != 0)
		{
			INFO_LOG(DYNAREC, "op_write_native_code error");
		}
	}
#endif

}

void bm_ForEachBlock(const std::function<void(const RuntimeBlockInfo&)>& fn)
{
	for (const auto& it : blkmap)
		if (!bm_HasPreparedBlock(it.second->addr))
			fn(*it.second);
}

void bm_DiscardBlock(RuntimeBlockInfo* block)
{
	// Remove from block map
	auto it = blkmap.find((void*)block->code);
	verify(it != blkmap.end());
	RuntimeBlockInfoPtr block_ptr = it->second;

	blkmap.erase(it);

	block_ptr->pNextBlock = NULL;
	block_ptr->pBranchBlock = NULL;
	block_ptr->Relink();

	// Remove from jump table
	if (prepared.erase((block_ptr->addr >> 1) & FPCB_MASK) == 0)
	{
		verify((void*)bm_GetCode(block_ptr->addr) == CC_RW2RX((void*)block_ptr->code));
		FPCA(block_ptr->addr) = ngen_FailedToFindBlock;
	}

	if (block_ptr->temp_block)
		all_temp_blocks.erase(block_ptr);

	del_blocks.push_back(block_ptr);
	block_ptr->Discard();
}

void bm_Periodical_1s()
{
	bm_CleanupDeletedBlocks();
	if (pageFaults != nullptr)
		memset(pageFaults, 0, pageCount * sizeof(pageFaults[0]));
}

void bm_vmem_pagefill(void** ptr, u32 size_bytes)
{
	for (size_t i = 0; i < size_bytes / sizeof(ptr[0]); i++)
	{
		ptr[i]=(void*)ngen_FailedToFindBlock;
	}
}

// every page of RAM unlocked
static void unlockAllRam()
{
	if (bm_codeLocked != nullptr)
		memset(bm_codeLocked, 0, pageCount);
#ifndef __SWITCH__
	if (addrspace::virtmemEnabled())
	{
		// Windows cannot lock/unlock a region spanning more than one VirtualAlloc or MapViewOfFile
		// so we have to unlock each region individually
		if (settings.platform.ram_size == 16_MB)
		{
			virtmem::region_unlock(addrspace::ram_base + 0x0C000000, RAM_SIZE);
			virtmem::region_unlock(addrspace::ram_base + 0x0D000000, RAM_SIZE);
			virtmem::region_unlock(addrspace::ram_base + 0x0E000000, RAM_SIZE);
			virtmem::region_unlock(addrspace::ram_base + 0x0F000000, RAM_SIZE);
		}
		else
		{
			virtmem::region_unlock(addrspace::ram_base + 0x0C000000, RAM_SIZE);
			virtmem::region_unlock(addrspace::ram_base + 0x0E000000, RAM_SIZE);
		}
	}
	else
#endif
	{
		virtmem::region_unlock(&mem_b[0], RAM_SIZE);
	}
}

void bm_Reset()
{
	bm_CleanupDeletedBlocks();
	protected_blocks = 0;
	unprotected_blocks = 0;
	unlockAllRam();
}

void bm_LockPage(u32 addr, u32 size)
{
	addr = addr & (RAM_MASK - PAGE_MASK);
	if (bm_KeepCodeProtected())
		for (u32 offset = 0; offset < size; offset += PAGE_SIZE)
			bm_codeLocked[(addr + offset) / PAGE_SIZE] = 1;
	if (addrspace::virtmemEnabled())
		virtmem::region_lock(addrspace::ram_base + 0x0C000000 + addr, size);
	else
		virtmem::region_lock(&mem_b[addr], size);
}

void bm_UnlockPage(u32 addr, u32 size)
{
	addr = addr & (RAM_MASK - PAGE_MASK);
	if (bm_codeLocked != nullptr)
		for (u32 offset = 0; offset < size; offset += PAGE_SIZE)
			bm_codeLocked[(addr + offset) / PAGE_SIZE] = 0;
	if (addrspace::virtmemEnabled())
		virtmem::region_unlock(addrspace::ram_base + 0x0C000000 + addr, size);
	else
		virtmem::region_unlock(&mem_b[addr], size);
}

void bm_ResetCache()
{
	sh4Dynarec->reset();
	addrspace::bm_reset();
	const bool wasKeeping = keepProtected;
	keepProtected = config::KeepCodeProtected;

	for (const auto& it : blkmap)
	{
		RuntimeBlockInfoPtr block = it.second;
		block->relink_data = 0;
		block->pNextBlock = NULL;
		block->pBranchBlock = NULL;
		// needed for the transition to full mmu. Could perhaps limit it to the current block.
		block->Relink();
		// Avoid circular references
		block->Discard();
		del_blocks.push_back(block);
	}

	if (activated != 0)
		NOTICE_LOG(DYNAREC, "Used %u precompiled blocks", activated);
	activated = 0;
	prepared.clear();
	blkmap.clear();
	// blkmap includes temp blocks as well
	all_temp_blocks.clear();

	for (size_t i = 0; i < pageCount; i++)
		blocks_per_page[i].clear();

	memset(unprotected_pages, 0, pageCount);
	dataWords.clear();
	memset(writtenCodePage, 0, sizeof(writtenCodePage));
	if (pageFaults != nullptr)
		memset(pageFaults, 0, pageCount * sizeof(pageFaults[0]));
	if (wasKeeping || keepProtected)
		// no block left, so no page of code: every page unlocked
		unlockAllRam();
	else if (bm_codeLocked != nullptr)
		memset(bm_codeLocked, 0, pageCount);

#ifdef DYNA_OPROF
	if (oprofHandle)
	{
		for (int i=0;i<del_blocks.size();i++)
		{
			if (op_unload_native_code(oprofHandle, (uint64_t)del_blocks[i]->code) != 0)
			{
				INFO_LOG(DYNAREC, "op_unload_native_code error");
			}
		}
	}
#endif
}

void bm_ResetTempCache(bool full)
{
	if (!full)
	{
		for (const auto& block : all_temp_blocks)
		{
			FPCA(block->addr) = ngen_FailedToFindBlock;
			blkmap.erase((void*)block->code);
		}
	}
	del_blocks.insert(del_blocks.begin(),all_temp_blocks.begin(),all_temp_blocks.end());
	all_temp_blocks.clear();
}

void bm_Init()
{
	pageCount = RAM_SIZE_MAX / PAGE_SIZE;
	unprotected_pages = new bool[pageCount];
	blocks_per_page = new std::set<RuntimeBlockInfo*>[pageCount];
	bm_codeLocked = new u8[pageCount]();
	pageFaults = new u16[pageCount]();

#ifdef DYNA_OPROF
	oprofHandle=op_open_agent();
	if (oprofHandle==0)
		INFO_LOG(DYNAREC, "bm: Failed to open oprofile");
	else
		INFO_LOG(DYNAREC, "bm: Oprofile integration enabled !");
#endif
}

void bm_Term()
{
#ifdef DYNA_OPROF
	if (oprofHandle) op_close_agent(oprofHandle);
	
	oprofHandle=0;
#endif
	bm_Reset();
	delete[] unprotected_pages;
	delete[] blocks_per_page;
	delete[] bm_codeLocked;
	bm_codeLocked = nullptr;
	delete[] pageFaults;
	pageFaults = nullptr;
}

void bm_WriteBlockMap(const std::string& file)
{
	FILE* f=fopen(file.c_str(),"wb");
	if (f)
	{
		INFO_LOG(DYNAREC, "Writing block map !");
		for (const auto& [_, block] : blkmap)
		{
#if defined(FLYCAST_A35_JIT_MAP) && HOST_CPU == CPU_ARM64
			fprintf(f, "block: %d:%08X:%p:%d:%d:%d:%u\n", block->BlockType, block->vaddr,
					CC_RW2RX(block->code), block->host_code_size, block->guest_cycles,
					block->guest_opcodes, block->relink_offset);
			for (const auto& op : block->oplist)
				fprintf(f, "\top: %u:%u:%s\n", op.host_offs, op.guest_offs, op.dissasm().c_str());
#else
			fprintf(f, "block: %d:%08X:%p:%d:%d:%d\n", block->BlockType, block->addr, block->code, block->host_code_size, block->guest_cycles, block->guest_opcodes);
			for(size_t j = 0; j < block->oplist.size(); j++)
				fprintf(f,"\top: %zd:%d:%s\n", j, block->oplist[j].guest_offs, block->oplist[j].dissasm().c_str());
#endif
		}
#if defined(FLYCAST_A35_JIT_MAP) && HOST_CPU == CPU_ARM64
		extern void dumpArm64FastmemFaults(FILE *file);
		dumpArm64FastmemFaults(f);
#ifdef FLYCAST_A35_FIGHT_JIT
		extern void dumpArm64SelfLoopStats(FILE *file);
		dumpArm64SelfLoopStats(f);
#endif
#endif
		fclose(f);
		INFO_LOG(DYNAREC, "Finished writing block map");
	}
}

void sh4_jitsym(FILE* out)
{
	for (const auto& [_, block] : blkmap)
	{
		fprintf(out, "%p %d %08X\n", block->code, block->host_code_size, block->addr);
	}
}

RuntimeBlockInfo::~RuntimeBlockInfo()
{
	if (sh4_code_size != 0)
	{
		if (read_only)
			protected_blocks--;
		else
			unprotected_blocks--;
	}
}

void RuntimeBlockInfo::AddRef(const RuntimeBlockInfoPtr& other)
{ 
	pre_refs.push_back(other); 
}

void RuntimeBlockInfo::RemRef(const RuntimeBlockInfoPtr& other)
{
	auto it = std::find(pre_refs.begin(), pre_refs.end(), other);
	if (it != pre_refs.end())
		pre_refs.erase(it);
}

void RuntimeBlockInfo::Discard()
{
	// Update references
	for (RuntimeBlockInfoPtr& ref : pre_refs)
	{
		if (ref->pNextBlock == this)
			ref->pNextBlock = nullptr;
		if (ref->pBranchBlock == this)
			ref->pBranchBlock = nullptr;
		ref->relink_data = 0;
		ref->Relink();
	}
	pre_refs.clear();

	if (read_only)
	{
		// Remove this block from the per-page block lists
		for (u32 addr = this->addr & ~PAGE_MASK; addr < this->addr + this->sh4_code_size; addr += PAGE_SIZE)
		{
			auto& block_list = blocks_per_page[(addr & RAM_MASK) / PAGE_SIZE];
			block_list.erase(this);
			// config::KeepCodeProtected: a page is locked while it holds a protected block, no longer
			if (block_list.empty() && bm_IsCodeLocked(addr))
				bm_UnlockPage(addr);
		}
	}
}

void RuntimeBlockInfo::SetProtectedFlags()
{
	// Don't write protect rom and BIOS/IP.BIN (Grandia II)
	if (!IsOnRam(addr) || (addr & 0x1FFF0000) == 0x0c000000)
	{
		this->read_only = false;
		unprotected_blocks++;
		return;
	}
	for (u32 addr = this->addr & ~PAGE_MASK; addr < this->addr + sh4_code_size; addr += PAGE_SIZE)
	{
		if (unprotected_pages[(addr & RAM_MASK) / PAGE_SIZE])
		{
			this->read_only = false;
			unprotected_blocks++;
			return;
		}
	}
	this->read_only = true;
	protected_blocks++;
	for (u32 addr = this->addr & ~PAGE_MASK; addr < this->addr + sh4_code_size; addr += PAGE_SIZE)
	{
		auto& block_list = blocks_per_page[(addr & RAM_MASK) / PAGE_SIZE];
		if (block_list.empty())
			bm_LockPage(addr);
		block_list.insert(this);
	}
}

void bm_RamWriteAccess(u32 addr)
{
	addr &= RAM_MASK;
	if (unprotected_pages[addr / PAGE_SIZE])
		return;

	writtenCodePage[addr / PAGE_SIZE] = true;
	// config::KeepCodeProtected: the next block compiled there locks the page again, unless the page
	// keeps being written this way
	if (!bm_KeepCodeProtected() || ++pageFaults[addr / PAGE_SIZE] > FaultLimit)
	{
		unprotected_pages[addr / PAGE_SIZE] = true;
#ifdef NO_REND
		if (!protectionStats.lost[addr / PAGE_SIZE])
		{
			protectionStats.lost[addr / PAGE_SIZE] = true;
			++protectionStats.pages;
		}
#endif
	}
	bm_UnlockPage(addr);
	std::set<RuntimeBlockInfo*>& block_list = blocks_per_page[addr / PAGE_SIZE];
	if (!block_list.empty())
	{
#ifdef NO_REND
		protectionStats.pageDrops += block_list.size();
#endif
		std::vector<RuntimeBlockInfo*> list_copy;
		list_copy.insert(list_copy.begin(), block_list.begin(), block_list.end());
		if (!list_copy.empty())
			DEBUG_LOG(DYNAREC, "bm_RamWriteAccess write access to %08x pc %08x", addr, Sh4cntx.pc);
		for (auto& block : list_copy)
			bm_DiscardBlock(block);
		verify(block_list.empty());
	}
}

bool bm_StoreToSlowPath(void *p)
{
	if (!bm_KeepCodeProtected())
		return false;
	const u32 offset = bm_getRamOffset(p);
	return offset != (u32)-1 && bm_IsCodeLocked(offset) && !unprotected_pages[offset / PAGE_SIZE];
}

bool bm_IsDataWord(u32 offset)
{
	return !dataWords.empty() && dataWords.count((offset & RAM_MASK) & ~3u) != 0;
}

static bool needsExitRefresh(const RuntimeBlockInfo& block)
{
#ifdef FLYCAST_A35_FIGHT_JIT
	// A dynamic link first patched while the CPU is stopped returns to
	// the main loop. Retaining an earlier fast dispatch can run past
	// that frame boundary (Capcom vs. SNK 2).
	if (config::Sh4DynamicLink && BET_GET_CLS(block.BlockType) == BET_CLS_Dynamic)
		return true;
#endif
	// Folding a BRA and delay slot charges cycles even on the other exit.
	return block.skippedBranch;
}

void bm_CodeWrite(u32 offset, u32 size, u64 data)
{
	offset &= RAM_MASK;
	// Match the first write fault even if it writes identical bytes.
	const u32 first = offset / PAGE_SIZE;
	const u32 last = (offset + size - 1) / PAGE_SIZE;
	const bool changed = memcmp(&mem_b[offset], &data, size) != 0;
	if (changed)
		// through the RAM's next mirror, which is never locked
		memcpy(&mem_b[RAM_SIZE + offset], &data, size);
	else if (writtenCodePage[first] && writtenCodePage[last])
		return;
	const auto touched = [&](u32 addr, u32 bytes) { return changed && addr < offset + size && addr + bytes > offset; };
	std::vector<RuntimeBlockInfo*> stale;
	for (u32 page = first; page <= last; page++)
	{
		const bool firstStore = !writtenCodePage[page];
		writtenCodePage[page] = true;
		for (RuntimeBlockInfo *block : blocks_per_page[page])
		{
			bool hit = (firstStore && needsExitRefresh(*block)) || touched(block->addr & RAM_MASK, block->sh4_code_size);
			for (const auto& [addr, bytes] : block->constReads)
				if (touched(addr, bytes))
				{
					dataWords.insert(addr & ~3u);
					hit = true;
				}
			if (hit && std::find(stale.begin(), stale.end(), block) == stale.end())
				stale.push_back(block);
		}
	}
	for (RuntimeBlockInfo *block : stale)
	{
#ifdef NO_REND
		++protectionStats.selectiveDrops;
#endif
		bm_DiscardBlock(block);
	}
}

u32 bm_getRamOffset(void *p)
{
#ifndef __SWITCH__
	if (addrspace::virtmemEnabled())
	{
		if ((u8 *)p < addrspace::ram_base || (u8 *)p >= addrspace::ram_base + 0x20000000)
			return -1;
		u32 addr = (u8*)p - addrspace::ram_base;
		if (!IsOnRam(addr))
			return -1;
		return addr & RAM_MASK;
	}
	else
#endif
	{
		uintptr_t offset = virtmem::untag(p) - virtmem::untag(&mem_b[0]);
		if (offset >= RAM_SIZE)
			return -1;
		return (u32)offset;
	}
}

bool bm_RamWriteAccess(void *p)
{
	u32 offset = bm_getRamOffset(p);
	if (offset == (u32)-1)
		return false;
	bm_RamWriteAccess(offset);
	return true;
}

bool print_stats = true;

void fprint_hex(FILE* d,const char* init,u8* ptr, u32& ofs, u32 limit)
{
	int base=ofs;
	int cnt=0;
	while(ofs<limit)
	{
		if (cnt==32)
		{
			fputs("\n",d);
			cnt=0;
		}

		if (cnt==0)
			fprintf(d,"%s:%d:",init,ofs-base);

		fprintf(d," %02X",ptr[ofs++]);
		cnt++;
	}
	fputs("\n",d);
}



void print_blocks()
{
	FILE* f=0;

	if (print_stats)
	{
		f=fopen(get_writable_data_path("blkmap.lst").c_str(),"w");
		print_stats=false;

		INFO_LOG(DYNAREC, "Writing blocks to %p", f);
	}

	for (const auto& [_, blk] : blkmap)
	{
		if (f)
		{
			fprintf(f,"block: %p\n",blk.get());
			fprintf(f,"vaddr: %08X\n",blk->vaddr);
			fprintf(f,"paddr: %08X\n",blk->addr);
			fprintf(f,"code: %p\n",blk->code);
			fprintf(f,"BlockType: %d\n",blk->BlockType);
			fprintf(f,"NextBlock: %08X\n",blk->NextBlock);
			fprintf(f,"BranchBlock: %08X\n",blk->BranchBlock);
			fprintf(f,"pNextBlock: %p\n",blk->pNextBlock);
			fprintf(f,"pBranchBlock: %p\n",blk->pBranchBlock);
			fprintf(f,"guest_cycles: %d\n",blk->guest_cycles);
			fprintf(f,"guest_opcodes: %d\n",blk->guest_opcodes);
			fprintf(f,"host_opcodes: %d\n",blk->host_opcodes);
			fprintf(f,"il_opcodes: %zd\n",blk->oplist.size());

			s32 gcode=-1;

			size_t j=0;
			
			fprintf(f,"{\n");
			for (;j<blk->oplist.size();j++)
			{
				shil_opcode* op = &blk->oplist[j];
				//fprint_hex(f,"//h:",pucode,hcode,op->host_offs);

				if (gcode!=op->guest_offs)
				{
					gcode=op->guest_offs;
					u32 rpc=blk->vaddr+gcode;
					try {
						u16 op=IReadMem16(rpc);

						char temp[128];
						OpDesc[op]->Disassemble(temp,rpc,op);

						fprintf(f,"//g: %04X %s\n", op, temp);
					} catch (const SH4ThrownException& ex) {
						fprintf(f,"//g: ???? (page fault)\n");
					}
				}

				std::string s = op->dissasm();
				fprintf(f,"//il:%d:%d: %s\n",op->guest_offs,op->host_offs,s.c_str());
			}
			
			//fprint_hex(f,"//h:",pucode,hcode,blk->host_code_size);

			fprintf(f,"}\n");
		}
	}

	if (f) fclose(f);
}
#endif

