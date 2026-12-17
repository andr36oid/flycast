/*
	Copyright 2020 flyinghead

	This file is part of flycast.

    flycast is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 2 of the License, or
    (at your option) any later version.

    flycast is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with flycast.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "build.h"

#if	HOST_CPU == CPU_ARM64 && FEAT_AREC != DYNAREC_NONE

#include <sstream>
#include "arm7_rec.h"
#include "hw/aica/aica_if.h"
#include "log/BitSet.h"
#include <aarch64/macro-assembler-aarch64.h>
using namespace vixl::aarch64;
//#include <aarch32/disasm-aarch32.h>
#include "rec-ARM64/arm64_unwind.h"
#include "oslib/virtmem.h"

namespace aica
{

namespace arm
{

static void (*arm_dispatch)();	// Not an executable address

class Arm7Compiler;

#define MAX_REGS 8

static Arm64UnwindInfo unwinder;

#ifdef TARGET_IPHONE
static void JITWriteProtect(bool enable)
{
    if (enable)
    	virtmem::region_set_exec(recompiler::ICache, recompiler::ICacheSize);
    else
    	virtmem::region_unlock(recompiler::ICache, recompiler::ICacheSize);
}
#endif

class AArch64ArmRegAlloc : public ArmRegAlloc<MAX_REGS, AArch64ArmRegAlloc>
{
	Arm7Compiler& assembler;

	void LoadReg(int host_reg, Arm7Reg armreg);
	void StoreReg(int host_reg, Arm7Reg armreg);

	static const WRegister& getReg(int i)
	{
		static const WRegister regs[] = {
				(WRegister)w19, (WRegister)w20, (WRegister)w21, (WRegister)w22,
				(WRegister)w23, (WRegister)w24, (WRegister)w25, (WRegister)w27
		};
		static_assert(MAX_REGS == std::size(regs), "MAX_REGS == std::size(regs)");
		verify(i >= 0 && (u32)i < std::size(regs));
		return regs[i];
	}

public:
	AArch64ArmRegAlloc(Arm7Compiler& assembler, const std::vector<ArmOp>& block_ops)
		: ArmRegAlloc<MAX_REGS, AArch64ArmRegAlloc>(block_ops), assembler(assembler) {}

	const WRegister& map(Arm7Reg r)
	{
		int i = ArmRegAlloc<MAX_REGS, AArch64ArmRegAlloc>::map(r);
		return getReg(i);
	}

	friend class ArmRegAlloc<MAX_REGS, AArch64ArmRegAlloc>;
};

static MemOperand arm_reg_operand(Arm7Reg reg)
{
	return MemOperand(x28, (u8*)&arm_Reg[reg].I - (u8*)&arm_Reg[0].I);
}

class Arm7Compiler : public MacroAssembler
{
	bool logical_op_set_flags = false;
	bool set_carry_bit = false;
	bool set_flags = false;
	AArch64ArmRegAlloc *regalloc = nullptr;

	static const u32 N_FLAG = 1 << 31;
	static const u32 Z_FLAG = 1 << 30;
	static const u32 C_FLAG = 1 << 29;
	static const u32 V_FLAG = 1 << 28;

	Label *startConditional(ArmOp::Condition cc)
	{
		if (cc == ArmOp::AL)
			return nullptr;
		Label *label = new Label();
		verify(cc <= ArmOp::LE);
		Condition condition = (Condition)((u32)cc ^ 1);
		B(label, condition);

		return label;
	}

	void endConditional(Label *label)
	{
		if (label != nullptr)
		{
			Bind(label);
			delete label;
		}
	}

	void call(void *loc)
	{
        ptrdiff_t offset = reinterpret_cast<uintptr_t>(loc) - reinterpret_cast<uintptr_t>(recompiler::writeToExec(GetBuffer()->GetStartAddress<void *>()));
		if (offset < -128 * 1024 * 1024 || offset > 128 * 1024 * 1024)
		{
			Mov(x4, reinterpret_cast<uintptr_t>(loc));
			Blr(x4);
		}
		else
		{
			Label function_label;
			BindToOffset(&function_label, offset);
			Bl(&function_label);
		}
		// x5 is caller-saved. Restore the wave RAM base on every
		// return to generated code, without disturbing w0.
		Mov(x5, reinterpret_cast<uintptr_t>(&aica_ram[0]));
	}

	Operand getOperand(const ArmOp::Operand& arg, const Register& scratch_reg)
	{
		Register rm;
		if (arg.isNone())
			return Operand(0);
		else if (arg.isImmediate())
		{
			if (!arg.isShifted())
				return Operand(arg.getImmediate());

			Mov(scratch_reg, arg.getImmediate());
			rm = scratch_reg;
		}
		else if (arg.isReg())
		{
			rm = regalloc->map(arg.getReg().armreg);
		}
		Operand rv = Operand(0);
		if (!arg.shift_imm)
		{
			// Shift by register
			const Register& shift_reg = regalloc->map(arg.shift_reg.armreg);

			switch (arg.shift_type)
			{
			case ArmOp::LSL:
			case ArmOp::LSR:
				verify(!scratch_reg.Is(w0));
				Mrs(x0, NZCV);
				Cmp(shift_reg, 32);
				if (arg.shift_type == ArmOp::LSL)
					Lsl(scratch_reg, rm, shift_reg);
				else
					Lsr(scratch_reg, rm, shift_reg);
				Csel(scratch_reg, 0, scratch_reg, ge);			// LSL and LSR by 32 or more gives 0
				Msr(NZCV, x0);
				break;
			case ArmOp::ASR:
				verify(!scratch_reg.Is(w0));
				Mrs(x0, NZCV);
				Cmp(shift_reg, 32);
				Sbfx(w13, rm, 31, 1);
				Asr(scratch_reg, rm, shift_reg);
				Csel(scratch_reg, w13, scratch_reg, ge);		// ASR by 32 or more gives 0 or -1 depending on operand sign
				Msr(NZCV, x0);
				break;
			case ArmOp::ROR:
				Ror(scratch_reg, rm, shift_reg);
				break;
			default:
				die("Invalid shift");
				break;
			}
			rv = Operand(scratch_reg);
		}
		else
		{
			// Shift by immediate
			if (arg.shift_type != ArmOp::ROR && arg.shift_value != 0 && !logical_op_set_flags)
			{
				rv = Operand(rm, (Shift)arg.shift_type, arg.shift_value);
			}
			else if (arg.shift_value == 0)
			{
				if (arg.shift_type == ArmOp::LSL)
				{
					rv = Operand(rm);		// LSL 0 is a no-op
				}
				else
				{
					// Shift by 32
					if (logical_op_set_flags)
						set_carry_bit = true;
					if (arg.shift_type == ArmOp::LSR)
					{
						if (logical_op_set_flags)
							Ubfx(w14, rm, 31, 1);				// w14 = rm[31]
						Mov(scratch_reg, 0);					// scratch = 0
					}
					else if (arg.shift_type == ArmOp::ASR)
					{
						if (logical_op_set_flags)
							Ubfx(w14, rm, 31, 1);				// w14 = rm[31]
						Sbfx(scratch_reg, rm, 31, 1);			// scratch = rm < 0 ? -1 : 0
					}
					else if (arg.shift_type == ArmOp::ROR)
					{
						// RRX
						Cset(w14, cs);							// w14 = C
						if (logical_op_set_flags)
							Mov(w13, rm);						// save rm in case rm = scratch_reg
						Mov(scratch_reg, Operand(rm, LSR, 1));	// scratch = rm >> 1
						Bfi(scratch_reg, w14, 31, 1);			// scratch[31] = C
						if (logical_op_set_flags)
							Ubfx(w14, w13, 0, 1);				// w14 = rm[0] (new C)
					}
					else
						die("Invalid shift");
					rv = Operand(scratch_reg);
				}
			}
			else
			{
				// Carry must be preserved or Ror shift
				if (logical_op_set_flags)
					set_carry_bit = true;
				if (arg.shift_type == ArmOp::LSL)
				{
					Ubfx(w14, rm, 32 - arg.shift_value, 1);		// w14 = rm[lsb]
					Lsl(scratch_reg, rm, arg.shift_value);		// scratch <<= shift
				}
				else
				{
					if (logical_op_set_flags)
						Ubfx(w14, rm, arg.shift_value - 1, 1);	// w14 = rm[msb]

					if (arg.shift_type == ArmOp::LSR)
						Lsr(scratch_reg, rm, arg.shift_value);	// scratch >>= shift
					else if (arg.shift_type == ArmOp::ASR)
						Asr(scratch_reg, rm, arg.shift_value);
					else if (arg.shift_type == ArmOp::ROR)
						Ror(scratch_reg, rm, arg.shift_value);
					else
						die("Invalid shift");
				}
				rv = Operand(scratch_reg);
			}
		}
		return rv;
	}

	const Register getRegister(const Register& scratch_reg, const Operand& op)
	{
		if (op.IsImmediate())
		{
			Mov(scratch_reg, op.GetImmediate());
			return scratch_reg;
		}
		else if (op.IsPlainRegister())
			return op.GetRegister();

		switch (op.GetShift())
		{
		case LSL:
			Lsl(scratch_reg, op.GetRegister(), op.GetShiftAmount());
			break;
		case LSR:
			Lsr(scratch_reg, op.GetRegister(), op.GetShiftAmount());
			break;
		case ASR:
			Asr(scratch_reg, op.GetRegister(), op.GetShiftAmount());
			break;
		case ROR:
			Ror(scratch_reg, op.GetRegister(), op.GetShiftAmount());
			break;
		default:
			die("Invalid shift");
			break;
		}
		return scratch_reg;
	}

	void loadFlags()
	{
		//Load flags
		Ldr(w0, arm_reg_operand(RN_PSR_FLAGS));
		//move them to flags register
		Msr(NZCV, x0);
	}

	void storeFlags()
	{
		if (!set_flags)
			return;

		//get results from flags register
		Mrs(x1, NZCV);
		//Store flags
		Str(w1, arm_reg_operand(RN_PSR_FLAGS));
	}

	void emitDataProcOp(const ArmOp& op)
	{
		Operand arg0 = getOperand(op.arg[0], w1);
		Register rn;
		Operand op2 = Operand(0);
		if (op.op_type != ArmOp::MOV && op.op_type != ArmOp::MVN)
		{
			rn = getRegister(w1, arg0);
			op2 = getOperand(op.arg[1], w2);
		}
		else
			op2 = arg0;
		WRegister rd;
		if (op.rd.isReg())
			rd = regalloc->map(op.rd.getReg().armreg);

		if (logical_op_set_flags)
		{
			// When an Operand2 constant is used with the instructions MOVS, MVNS, ANDS, ORRS, ORNS, EORS, BICS, TEQ or TST,
			// the carry flag is updated to bit[31] of the constant,
			// if the constant is greater than 255 and can be produced by shifting an 8-bit value.
			if (op.arg[0].isImmediate() && op.arg[0].getImmediate() > 255)
			{
				set_carry_bit = true;
				Mov(w14, (op.arg[0].getImmediate() & 0x80000000) >> 31);
			}
			else if (op.arg[1].isImmediate() && op.arg[1].getImmediate() > 255)
			{
				set_carry_bit = true;
				Mov(w14, (op.arg[1].getImmediate() & 0x80000000) >> 31);
			}
		}

		switch (op.op_type)
		{
		case ArmOp::AND:		// AND
			if (set_flags)
				Ands(rd, rn, op2);
			else
				And(rd, rn, op2);
			break;
		case 1:		// EOR
			Eor(rd, rn, op2);
			if (set_flags)
				Tst(rd, rd);
			break;
		case 2:		// SUB
			if (set_flags)
				Subs(rd, rn, op2);
			else
				Sub(rd, rn, op2);
			break;
		case 3:		// RSB
			Neg(w0, rn);
			if (set_flags)
				Adds(rd, w0, op2);
			else
				Add(rd, w0, op2);
			break;
		case 4:		// ADD
			if (set_flags)
				Adds(rd, rn, op2);
			else
				Add(rd, rn, op2);
			break;
		case 12:	// ORR
			Orr(rd, rn, op2);
			if (set_flags)
				Tst(rd, rd);
			break;
		case 14:	// BIC
			if (set_flags)
				Bics(rd, rn, op2);
			else
				Bic(rd, rn, op2);
			break;
		case 5:		// ADC
			if (set_flags)
				Adcs(rd, rn, op2);
			else
				Adc(rd, rn, op2);
			break;
		case 6:		// SBC
			if (set_flags)
				Sbcs(rd, rn, op2);
			else
				Sbc(rd, rn, op2);
			break;
		case 7:		// RSC
			Ngc(w0, rn);
			if (set_flags)
				Adds(rd, w0, op2);
			else
				Add(rd, w0, op2);
			break;
		case 8:		// TST
			Tst(rn, op2);
			break;
		case 9:		// TEQ
			Eor(w0, rn, op2);
			Tst(w0, w0);
			break;
		case 10:	// CMP
			Cmp(rn, op2);
			break;
		case 11:	// CMN
			Cmn(rn, op2);
			break;
		case 13:	// MOV
			Mov(rd, op2);
			if (set_flags)
				Tst(rd, rd);
			break;
		case 15:	// MVN
			Mvn(rd, op2);
			if (set_flags)
				Tst(rd, rd);
			break;
		default:
			die("invalid op");
			break;
		}
		if (logical_op_set_flags)
		{
			// AArch64 logical ops clear C and V. Keep the saved V and
			// (unless the shifter supplies it) C. MSR ignores bits 27:0.
			Mrs(x0, NZCV);
			Ldr(w3, arm_reg_operand(RN_PSR_FLAGS));
			Bfxil(w0, w3, 0, 30);
			if (set_carry_bit)
				Bfi(w0, w14, 29, 1);
			Msr(NZCV, x0);
		}
	}

	void emitMemOp(const ArmOp& op)
	{
		const bool load = op.op_type == ArmOp::LDR;
		const Register data = load ? regalloc->map(op.rd.getReg().armreg)
				: op.arg[2].isImmediate() ? w1 : regalloc->map(op.arg[2].getReg().armreg);
		const u32 mask = op.byte_xfer ? ARAM_MASK : ARAM_MASK - 3;

		// PC-relative literal. Fold only the address, never the contents.
		if (load && op.arg[0].isImmediate() && op.arg[1].isNone())
		{
			const u32 addr = op.arg[0].getImmediate();
			if ((addr & 0x800000) == 0)
			{
				if (op.byte_xfer)
					Ldrb(data, MemOperand(x5, addr & mask));
				else
				{
					Ldr(data, MemOperand(x5, addr & mask));
					if (addr & 3)
						Ror(data, data, (addr & 3) * 8);
				}
				return;
			}
		}

		Register addr = getRegister(w2, getOperand(op.arg[0], w2));
		if (op.pre_index && !op.arg[1].isNone())
		{
			Operand offset = getOperand(op.arg[1], w1);
			if (!offset.IsImmediate() || offset.GetImmediate() != 0)
			{
				if (op.add_offset)
					Add(w2, addr, offset);
				else
					Sub(w2, addr, offset);
				addr = w2;
			}
		}
		if (!load && op.arg[2].isImmediate())
			Mov(w1, op.arg[2].getImmediate());

		// Only bit 23 selects registers in the 24-bit ARM address space.
		// Keep the helper for all MMIO, including IRQ acknowledgements.
		Label ram, done;
		Tbz(addr, 23, &ram);
		Mov(w0, addr);
		if (!load)
			Mov(w1, data);
		call(recompiler::getMemOp(load, op.byte_xfer));
		if (load)
			Mov(data, w0);
		B(&done);

		Bind(&ram);
		And(w3, addr, mask);
		const MemOperand mem(x5, x3);
		if (load && op.byte_xfer)
			Ldrb(data, mem);
		else if (load)
		{
			// ARM7 reads the aligned word and rotates. Get the shift
			// before the load, since the base can be the destination.
			Lsl(w1, addr, 3);
			Ldr(data, mem);
			Ror(data, data, w1);
		}
		else if (op.byte_xfer)
			Strb(data, mem);
		else
			Str(data, mem);
		Bind(&done);
	}

	void emitBranch(const ArmOp& op)
	{
		if (op.arg[0].isImmediate())
			Mov(w0, op.arg[0].getImmediate());
		else
			And(w0, regalloc->map(op.arg[0].getReg().armreg), 0xfffffffc);
		Str(w0, arm_reg_operand(R15_ARM_NEXT));
	}

	void emitMRS(const ArmOp& op)
	{
		call((void*)CPUUpdateCPSR);

		if (op.spsr)
			Ldr(regalloc->map(op.rd.getReg().armreg), arm_reg_operand(RN_SPSR));
		else
			Ldr(regalloc->map(op.rd.getReg().armreg), arm_reg_operand(RN_CPSR));
	}

	void emitMSR(const ArmOp& op)
	{
		if (op.arg[0].isImmediate())
			Mov(w0, op.arg[0].getImmediate());
		else
			Mov(w0, regalloc->map(op.arg[0].getReg().armreg));
		Mov(w1, op.psrMask);
		if (op.spsr)
			call((void*)recompiler::MSR_do<1>);
		else
			call((void*)recompiler::MSR_do<0>);
	}

	void chargeCycles(u32 ticks)
	{
		Ldr(w0, arm_reg_operand(CYCL_CNT));
		Sub(w0, w0, ticks);
		Str(w0, arm_reg_operand(CYCL_CNT));
	}

	void emitMultiply(u32 opcode)
	{
		const auto rd = Arm7Reg((opcode >> 16) & 15);
		const bool accumulate = opcode & (1 << 21);
		Ldr(w0, arm_reg_operand(Arm7Reg(opcode & 15)));
		Ldr(w1, arm_reg_operand(Arm7Reg((opcode >> 8) & 15)));
		if (accumulate)
		{
			Ldr(w2, arm_reg_operand(Arm7Reg((opcode >> 12) & 15)));
			Madd(w0, w0, w1, w2);
		}
		else
			Mul(w0, w0, w1);
		Str(w0, arm_reg_operand(rd));
		if (opcode & (1 << 20))
		{
			// MULS/MLAS update only N and Z.
			Tst(w0, w0);
			Mrs(x2, NZCV);
			Ldr(w3, arm_reg_operand(RN_PSR_FLAGS));
			Bfxil(w2, w3, 0, 30);
			Str(w2, arm_reg_operand(RN_PSR_FLAGS));
		}

		// arm-new.h charges 8..11 cycles for MUL, one extra for MLA.
		// Count leading zero bytes in Rs (in ~Rs for negative inputs).
		// Setting bit 0 caps the discount at three even for 0 and -1.
		Eor(w1, w1, Operand(w1, ASR, 31));
		Orr(w1, w1, 1);
		Clz(w1, w1);
		Ldr(w0, arm_reg_operand(CYCL_CNT));
		Sub(w0, w0, accumulate ? 12 : 11);
		Add(w0, w0, Operand(w1, LSR, 3));
		Str(w0, arm_reg_operand(CYCL_CNT));
	}

	// w4 holds the loaded PC or the exception return address.
	void emitLoadedPC(bool restore)
	{
		if (restore)
		{
			Str(w4, arm_reg_operand(RN_PC));
			call((void *)recompiler::restoreMode);
			Ldr(w4, arm_reg_operand(RN_PC));
			And(w4, w4, 0xfffffffc);
		}
		Str(w4, arm_reg_operand(R15_ARM_NEXT));
		Add(w4, w4, 4);
		Str(w4, arm_reg_operand(RN_PC));
	}

	void emitMultiple(u32 opcode)
	{
		const auto base = Arm7Reg((opcode >> 16) & 15);
		const u32 list = opcode & 0xffff;
		const u32 count = Common::CountSetBits(list);
		const bool pre = opcode & (1 << 24);
		const bool up = opcode & (1 << 23);
		const bool restore = opcode & (1 << 22);
		const bool writeBack = opcode & (1 << 21);
		const bool load = opcode & (1 << 20);
		Label slow, done;

		// Keep the low address bits for writeback. Check the entire
		// aligned span before any store so MMIO and wraps can fall back.
		Ldr(w0, arm_reg_operand(base));
		if (!up)
			Sub(w0, w0, count * 4);
		if (pre == up)
			Add(w1, w0, 4);
		else
			Mov(w1, w0);
		Tbnz(w1, 23, &slow);
		And(w1, w1, ARAM_MASK - 3);
		Cmp(w1, ARAM_SIZE - count * 4);
		B(hi, &slow);
		Add(x2, x5, x1);
		if (writeBack)
		{
			if (up)
				Add(w0, w0, count * 4);
			Str(w0, arm_reg_operand(base));
		}

		// The allocator has flushed all guest registers at this boundary.
		// Adjacent words can move together on the little-endian host.
		u32 offset = 0;
		for (u32 r = 0; r < RN_PC; ++r)
		{
			if (!(list & (1u << r)))
				continue;
			const bool pair = r + 1 < RN_PC && (list & (2u << r));
			const Register data = pair ? Register(x4) : Register(w4);
			const MemOperand mem(x2, offset);
			const MemOperand reg = arm_reg_operand(Arm7Reg(r));
			Ldr(data, load ? mem : reg);
			Str(data, load ? reg : mem);
			offset += pair ? 8 : 4;
			if (pair)
				++r;
		}
		const bool loadPC = load && (list & 0x8000);
		if (loadPC)
		{
			Ldr(w4, MemOperand(x2, offset));
			emitLoadedPC(restore);
		}
		chargeCycles(8 + 2 * count + loadPC);
		B(&done);
		Bind(&slow);
		Mov(w0, opcode);
		call((void *)recompiler::interpret);
		Bind(&done);
	}

	void emitFallback(const ArmOp& op)
	{
		set_flags = false;
		const u32 opcode = op.arg[0].getImmediate();
		const u32 body = opcode & 0x0fffffff;
		const bool multiply = (body & 0x0fc000f0) == 0x90;
		const bool exceptionReturn = body == 0x01b0f00e || body == 0x025ef004; // MOVS pc,lr / SUBS pc,lr,#4
		const u32 base = (body >> 16) & 15;
		const bool loadPC = (body & 0x108000) == 0x108000;
		// Keep user-bank transfers, stores of PC and writeback aliases
		// with the interpreter. S with a loaded PC restores the mode.
		const bool multiple = (body & 0x0e000000) == 0x08000000 && (body & 0xffff)
				&& base != RN_PC && (!(body & (1 << 21)) || !(body & (1 << base)))
				&& (loadPC || !(body & ((1 << 22) | 0x8000)));
		if (op.condition == ArmOp::UC || !(multiple || multiply || exceptionReturn))
		{
			Mov(w0, opcode);
			call((void *)recompiler::interpret);
			return;
		}

		// The IR leaves cycles at zero for interpreter operations. Pay
		// the six fetch cycles even when the condition fails.
		Label taken, done;
		if (op.condition != ArmOp::AL)
		{
			// compile() already loaded NZCV for conditional operations.
			B(Condition(op.condition), &taken);
			chargeCycles(6);
			B(&done);
			Bind(&taken);
		}
		if (multiple)
			emitMultiple(opcode);
		else if (multiply)
			emitMultiply(opcode);
		else
		{
			Ldr(w4, arm_reg_operand(RN_LR));
			if (body == 0x025ef004)
				Sub(w4, w4, 4);
			emitLoadedPC(true);
			chargeCycles(7);
		}
		Bind(&done);
	}

public:
	Arm7Compiler() : MacroAssembler((u8 *)recompiler::currentCode(), recompiler::spaceLeft()) {}

	void compile(const std::vector<ArmOp>& block_ops, u32 cycles)
	{
		JITWriteProtect(false);
		// The dispatcher already loaded the cycle budget into w3.
		Sub(w1, w3, cycles);
		Str(w1, arm_reg_operand(CYCL_CNT));

		regalloc = new AArch64ArmRegAlloc(*this, block_ops);

		bool flagsLive = false;
		for (u32 i = 0; i < block_ops.size(); i++)
		{
			const ArmOp& op = block_ops[i];
			DEBUG_LOG(AICA_ARM, "-> %s", op.toString().c_str());

			set_flags = op.flags & ArmOp::OP_SETS_FLAGS;
			logical_op_set_flags = op.isLogicalOp() && set_flags;
			set_carry_bit = false;

			Label *condLabel = nullptr;

			// Guest flags are still written through on every update. Reuse
			// NZCV until an op that can call out (including MMIO).
			if (!flagsLive && (op.flags & ArmOp::OP_READS_FLAGS))
			{
				loadFlags();
				flagsLive = true;
			}
			if (op.op_type > ArmOp::MVN)
				flagsLive = false;
			else if (set_flags)
				flagsLive = true;

			if (op.op_type != ArmOp::FALLBACK)
				condLabel = startConditional(op.condition);

			regalloc->load(i);

			if (op.op_type <= ArmOp::MVN)
				// data processing op
				emitDataProcOp(op);
			else if (op.op_type <= ArmOp::STR)
				// memory load/store
				emitMemOp(op);
			else if (op.op_type <= ArmOp::BL)
				// branch
				emitBranch(op);
			else if (op.op_type == ArmOp::MRS)
				emitMRS(op);
			else if (op.op_type == ArmOp::MSR)
				emitMSR(op);
			else if (op.op_type == ArmOp::FALLBACK)
				emitFallback(op);
			else
				die("invalid");

			storeFlags();

			regalloc->store(i);

			endConditional(condLabel);
		}

		ptrdiff_t offset = reinterpret_cast<uintptr_t>(arm_dispatch) - GetBuffer()->GetStartAddress<uintptr_t>();
		Label arm_dispatch_label;
		BindToOffset(&arm_dispatch_label, offset);
		B(&arm_dispatch_label);

		FinalizeCode();
		verify((size_t)GetBuffer()->GetCursorOffset() <= GetBuffer()->GetCapacity());
		virtmem::flush_cache(
				recompiler::writeToExec(GetBuffer()->GetStartAddress<void*>()), recompiler::writeToExec(GetBuffer()->GetEndAddress<void*>()),
				GetBuffer()->GetStartAddress<void*>(), GetBuffer()->GetEndAddress<void*>());
		recompiler::advance(GetBuffer()->GetSizeInBytes());

#if 0
		Instruction* instr_start = (Instruction *)codestart;
		Instruction* instr_end = GetBuffer()->GetEndAddress<Instruction*>();
		Decoder decoder;
		Disassembler disasm;
		decoder.AppendVisitor(&disasm);
		Instruction* instr;
		for (instr = instr_start; instr < instr_end; instr += kInstructionSize) {
			decoder.Decode(instr);
			DEBUG_LOG(AICA_ARM, "arm64 arec\t %p:\t%s",
					   reinterpret_cast<void*>(instr),
					   disasm.GetOutput());
		}
#endif
		delete regalloc;
		regalloc = nullptr;
		JITWriteProtect(true);
	}

	void generateMainLoop()
	{
		if (!recompiler::empty())
		{
			verify(arm_mainloop != nullptr);
			verify(arm_compilecode != nullptr);
			return;
		}
		JITWriteProtect(false);
		Label arm_dispatch_label;
		Label arm_dofiq;
		Label arm_exit;

		// For stack unwinding purposes, we pretend that the entire code block is a single function
		unwinder.start(GetCursorAddress<void *>());

		// arm_compilecode:
		arm_compilecode = (void (*)())recompiler::writeToExec(GetCursorAddress<void *>());
		call((void*)recompiler::compile);
		B(&arm_dispatch_label);

		// arm_mainloop(regs, entry points)
		arm_mainloop = (arm_mainloop_t)recompiler::writeToExec(GetCursorAddress<void *>());

		Stp(x25, x26, MemOperand(sp, -96, AddrMode::PreIndex));
		unwinder.allocStack(0, 96);
		unwinder.saveReg(0, x25, 96);
		unwinder.saveReg(0, x26, 88);
		Stp(x27, x28, MemOperand(sp, 16));
		unwinder.saveReg(0, x27, 80);
		unwinder.saveReg(0, x28, 72);
		Stp(x29, x30, MemOperand(sp, 32));
		unwinder.saveReg(0, x29, 64);
		unwinder.saveReg(0, x30, 56);
		Stp(x19, x20, MemOperand(sp, 48));
		unwinder.saveReg(0, x19, 48);
		unwinder.saveReg(0, x20, 40);
		Stp(x21, x22, MemOperand(sp, 64));
		unwinder.saveReg(0, x21, 32);
		unwinder.saveReg(0, x22, 24);
		Stp(x23, x24, MemOperand(sp, 80));
		unwinder.saveReg(0, x23, 16);
		unwinder.saveReg(0, x24, 8);

		Mov(x28, x0);		// arm7 registers
		Mov(x26, x1);		// lookup base

		// Mappings and mask are fixed until the next ARM reset/cache flush.
		Mov(x5, reinterpret_cast<uintptr_t>(&aica_ram[0]));

		// arm_dispatch:
		Bind(&arm_dispatch_label);
		arm_dispatch = GetCursorAddress<void (*)()>();
		Ldr(w3, arm_reg_operand(CYCL_CNT));			// load cycle counter
		Ldp(w0, w1, arm_reg_operand(R15_ARM_NEXT));	// load Next PC, interrupt
		Tbnz(w3, 31, &arm_exit);					// exit if cycle counter negative
		Ubfx(w2, w0, 2, 21);						// w2 = pc >> 2. Note: assuming address space == 8 MB (23 bits)
		Cbnz(w1, &arm_dofiq);						// if interrupt pending, handle it

		Ldr(x2, MemOperand(x26, x2, LSL, 3));
		Br(x2);

		// arm_dofiq:
		Bind(&arm_dofiq);
		call((void*)CPUFiq);
		B(&arm_dispatch_label);

		// arm_exit:
		Bind(&arm_exit);
		Ldp(x23, x24, MemOperand(sp, 80));
		Ldp(x21, x22, MemOperand(sp, 64));
		Ldp(x19, x20, MemOperand(sp, 48));
		Ldp(x29, x30, MemOperand(sp, 32));
		Ldp(x27, x28, MemOperand(sp, 16));
		Ldp(x25, x26, MemOperand(sp, 96, AddrMode::PostIndex));
		Ret();

		FinalizeCode();

		size_t unwindSize = unwinder.end(recompiler::spaceLeft() - 128, (ptrdiff_t)recompiler::writeToExec(nullptr));
		verify(unwindSize <= 128);

		virtmem::flush_cache(
				recompiler::writeToExec(GetBuffer()->GetStartAddress<void*>()), recompiler::writeToExec(GetBuffer()->GetEndAddress<void*>()),
				GetBuffer()->GetStartAddress<void*>(), GetBuffer()->GetEndAddress<void*>());
		recompiler::advance(GetBuffer()->GetSizeInBytes());
		JITWriteProtect(true);
	}
};

void AArch64ArmRegAlloc::LoadReg(int host_reg, Arm7Reg armreg)
{
	assembler.Ldr(getReg(host_reg), arm_reg_operand(armreg));
}

void AArch64ArmRegAlloc::StoreReg(int host_reg, Arm7Reg armreg)
{
	assembler.Str(getReg(host_reg), arm_reg_operand(armreg));
}

void arm7backend_compile(const std::vector<ArmOp>& block_ops, u32 cycles)
{
	Arm7Compiler assembler;
	assembler.compile(block_ops, cycles);
}

void arm7backend_flush()
{
	unwinder.clear();
	Arm7Compiler assembler;
	assembler.generateMainLoop();
}

} // namespace arm
} // namespace aica
#endif // ARM64
