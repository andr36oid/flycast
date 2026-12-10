// Wait-loop skipping (config::WaitLoopSkip), from Deadcast (core/deadcast/waitloops.cpp, GPL-2.0).
// A game waiting for an interrupt (a vblank, say) in a loop of its own spends that time running the
// loop; the console's CPU would idle through it, and so can the emulator: time goes by as the loop
// would make it go, without running it. Each loop is recognized by its code, so only that loop is ever
// skipped, and only as long as nothing the loop looks at has changed.
#pragma once
#include "types.h"

struct RuntimeBlockInfo;

namespace waitloops
{
using Hook = void (DYNACALL *)(u32 vaddr);
// If the block is the head of a known wait loop, what its code calls first (with its address).
Hook hookFor(const RuntimeBlockInfo *block);
extern u32 turnsSkipped;
}
