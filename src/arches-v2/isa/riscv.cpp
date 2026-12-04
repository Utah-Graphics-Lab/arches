#include "riscv.hpp"

#if defined BUILD_PLATFORM_WINDOWS
	#include <intrin.h>
#elif defined __aarch64__
	#include <cmath>
#elif defined BUILD_PLATFORM_LINUX
	#include <immintrin.h>
#endif

#include "errors.hpp"
#include "util/bit-manipulation.hpp"

#include "softfloat/softfloat.h"

namespace Arches { namespace ISA { namespace RISCV {

InstructionTypeNameDatabase* InstructionTypeNameDatabase::_instance = nullptr;

#define CALLBACK_GETSTR(STR) [](Instruction const& /*instr*/) { return STR; }
#define CALLBACK_SUBISA(TO_INSTR_INF) [](Instruction const& instr) -> const char* { return TO_INSTR_INF.get_mnemonic(instr); }

const InstructionInfo Instruction::get_info() const
{
	//ignore two low bits which are only used for the C extension
	return isa[opcode >> 2].resolve(*this);
}

//RV64I
int64_t sign_extend_12_to_64(int32_t in)
{
	return (in >> 11) ? (in | (~0x0ull << 11)) : (int64_t)in;
}

int64_t sign_extend_13_to_64(int32_t in)
{
	return (in >> 12) ? (in | (~0x0ull << 12)) : (int64_t)in;
}

int64_t sign_extend_21_to_64(int32_t in)
{
	return (in >> 20) ? (in | (~0x0ull << 20)) : (int64_t)in;
}

int64_t sign_extend_32_to_64(int32_t in)
{
	return (int64_t)in;
}

int64_t i_imm(Instruction instr)
{
	return sign_extend_12_to_64(
		(instr.i.imm_11_0 << 0));
}

int64_t s_imm(Instruction instr)
{
	return sign_extend_12_to_64(
		(instr.s.imm_11_5 << 5) |
		(instr.s.imm_4_0  << 0));
}

int64_t b_imm(Instruction instr)
{
	return sign_extend_13_to_64(
		(instr.b.imm_12   << 12) |
		(instr.b.imm_11   << 11) |
		(instr.b.imm_10_5 <<  5) |
		(instr.b.imm_4_1  <<  1));
}

int64_t u_imm(Instruction instr)
{
	return sign_extend_32_to_64(
		(instr.u.imm_31_12 << 12));
}

int64_t j_imm(Instruction instr)
{
	return sign_extend_21_to_64(
		(instr.j.imm_20    << 20) |
		(instr.j.imm_19_12 << 12) |
		(instr.j.imm_11    << 11) |
		(instr.j.imm_10_1  <<  1));
}

template <typename T>
RegType reg_type()
{
	if(typeid(T) == typeid(int8_t)) return RegType::INT8;
	if(typeid(T) == typeid(int16_t)) return RegType::INT16;
	if(typeid(T) == typeid(int32_t)) return RegType::INT32;
	if(typeid(T) == typeid(int64_t)) return RegType::INT64;

	if(typeid(T) == typeid(uint8_t)) return RegType::UINT8;
	if(typeid(T) == typeid(uint16_t)) return RegType::UINT16;
	if(typeid(T) == typeid(uint32_t)) return RegType::UINT32;
	if(typeid(T) == typeid(uint64_t)) return RegType::UINT64;

	if(typeid(T) == typeid(float)) return RegType::FLOAT32;
	if(typeid(T) == typeid(double)) return RegType::FLOAT64;
}

template <typename T> 
MemoryRequest _prepare_load(ExecutionItem* unit, Instruction const& instr)
{
	MemoryRequest req;
	req.type = MemoryRequest::Type::LOAD;
	req.size = sizeof(T);
	req.dst.push(DstReg(instr.rd, reg_type<T>()).u9, 9);
	req.vaddr = unit->int_regs->registers[instr.i.rs1].u64 + i_imm(instr);
	return req;
}

template <typename T> 
MemoryRequest _prepare_store(ExecutionItem* unit, Instruction const& instr)
{
	MemoryRequest req;
	req.type = MemoryRequest::Type::STORE;
	req.size = sizeof(T);
	//req.write_mask = generate_nbit_mask(sizeof(T));
	req.vaddr = unit->int_regs->registers[instr.s.rs1].u64 + s_imm(instr);
	if(typeid(T) == typeid(float) || typeid(T) == typeid(double)) std::memcpy(req.data, &unit->float_regs->registers[instr.s.rs2], sizeof(T));
	else                                                          std::memcpy(req.data,   &unit->int_regs->registers[instr.s.rs2], sizeof(T));
	return req;
}

template <typename T, MemoryRequest::Type TYPE>
MemoryRequest _prepare_amo(ExecutionItem* unit, Instruction const& instr)
{
	MemoryRequest req;
	req.type = TYPE;
	req.size = sizeof(T);
	req.dst.push(DstReg(instr.rd, reg_type<T>()).u9, 9);
	req.vaddr = unit->int_regs->registers[instr.rs1].u64;
	std::memcpy(req.data, &unit->int_regs->registers[instr.rs2], sizeof(T));
	return req;
}

// Floating-point arithmetic is done with SoftFloat (external/softfloat), as Spike does,
// so results are RISC-V's bit for bit in every rounding mode, whatever the host CPU.

// The rounding mode for one instruction: its rm field, or fcsr.frm when rm = 111 (DYN).
// RISC-V numbers the modes 0 to 4 (RNE, RTZ, RDN, RUP, RMM) exactly as SoftFloat does.
// 101 and 110 are reserved, so the instruction is illegal.
static void set_rounding_mode(Instruction const& instr, ExecutionItem* unit)
{
	uint32_t rm = instr.r.rm;
	if (rm == 0b111) rm = unit->float_regs->fcsr.frm;
	if (rm > 0b100) throw ErrNoSuchInstr(instr);
	softfloat_roundingMode = rm;
}

// Copy SoftFloat's exception flags into fcsr's fflags bits. SoftFloat numbers the flags
// as RISC-V does (NX 1, UF 2, OF 4, DZ 8, NV 16); they are sticky until a program clears them.
static void accrue_flags(ExecutionItem* unit)
{
	unit->float_regs->fcsr.data |= softfloat_exceptionFlags;
	softfloat_exceptionFlags = 0;
}

// Zicsr instructions on the float CSRs, which are views of fcsr:
// fflags (0x001) = bits 0-4, frm (0x002) = bits 5-7, fcsr (0x003) = bits 0-7.
// op: 1 = write, 2 = set bits, 3 = clear bits; imm: the source is the 5-bit rs1 field itself.
static void exec_csr(Instruction const& instr, ExecutionItem* unit, uint op, bool imm)
{
	uint32_t mask, shift = 0;
	switch (instr.i.imm_11_0)
	{
	case 0x001: mask = 0x1F; break;
	case 0x002: mask = 0xE0; shift = 5; break;
	case 0x003: mask = 0xFF; break;
	default: throw ErrNoSuchInstr(instr); // other CSRs are not modeled
	}
	uint32_t& fcsr = unit->float_regs->fcsr.data;
	uint32_t old = (fcsr & mask) >> shift;
	uint32_t src = imm ? instr.i.rs1 : (uint32_t)unit->int_regs->registers[instr.i.rs1].u64;
	bool write = op == 1 || instr.i.rs1 != 0; // set/clear with x0 or 0 only read
	uint32_t val = op == 1 ? src : op == 2 ? (old | src) : (old & ~src);
	if (write) fcsr = (fcsr & ~mask) | ((val << shift) & mask);
	if (instr.i.rd != 0) unit->int_regs->registers[instr.i.rd].u64 = old;
}

static constexpr uint32_t F32_SIGN = 0x8000'0000u; //sign bit, flipped to negate an operand
static constexpr uint32_t F32_CANONICAL_NAN = 0x7FC0'0000u; //RISC-V's canonical NaN
// NaN: all exponent bits 1 and a nonzero fraction (SoftFloat's isNaNF32UI).
static bool f32_is_nan(uint32_t a) { return (a & 0x7F80'0000u) == 0x7F80'0000u && (a & 0x007F'FFFFu); }

InstructionInfo isa[32] =
{
	InstructionInfo(0b00000, META_DECL { return isa_LOAD[instr.i.funct3]; }),
	InstructionInfo(0b00001, META_DECL { return isa_LOAD_FP[instr.i.funct3]; }),
	InstructionInfo(0b00010, IMPL_NONE),//custom-0
	InstructionInfo(0b00011, IMPL_NOTI),//MISC-MEM
	InstructionInfo(0b00100, META_DECL { return isa_OP_IMM[instr.i.funct3]; }),
	InstructionInfo(0b00101, "auipc", InstrType::IADD, Encoding::U, RegFile::INT, EXEC_DECL 
	{
		unit->int_regs->registers[instr.u.rd].u64 = unit->pc + u_imm(instr);
	}),
	InstructionInfo(0b00110, META_DECL { return isa_OP_IMM_32[instr.i.funct3]; }),
	InstructionInfo(0b00111, IMPL_NOTI),//48b
	InstructionInfo(0b01000, META_DECL { return isa_STORE[instr.s.funct3]; }),
	InstructionInfo(0b01001, META_DECL { return isa_STORE_FP[instr.r.funct3]; }),
	InstructionInfo(0b01010, IMPL_NONE),//custom-1
	InstructionInfo(0b01011, META_DECL { return isa_AMO[instr.r.funct3 & 0x1]; }),
	InstructionInfo(0b01100, META_DECL { return isa_OP[(instr.r.funct7 >> 4) & 0x2 | instr.r.funct7 & 0x1]; }),
	InstructionInfo(0b01101, "lui", InstrType::MOVE, Encoding::U, RegFile::INT, EXEC_DECL 
	{
		unit->int_regs->registers[instr.u.rd].u64 = u_imm(instr);
	}),
	InstructionInfo(0b01110, META_DECL { return isa_OP_32[instr.r.funct7 & 0b01 | instr.r.funct7 >> 4 & 0b10]; }),
	InstructionInfo(0b01111, IMPL_NOTI),//64b
	InstructionInfo(0b10000, "fmadd.s", InstrType::FFMAD, Encoding::R4,  RegFile::FLOAT, EXEC_DECL
	{
		set_rounding_mode(instr, unit);
		unit->float_regs->registers[instr.r4.rd].u32 = f32_mulAdd({unit->float_regs->registers[instr.r4.rs1].u32}, {unit->float_regs->registers[instr.r4.rs2].u32}, {unit->float_regs->registers[instr.r4.rs3].u32}).v;
		accrue_flags(unit);
	}),
	InstructionInfo(0b10001, "fmsub.s", InstrType::FFMAD, Encoding::R4,  RegFile::FLOAT, EXEC_DECL
	{
		set_rounding_mode(instr, unit);
		unit->float_regs->registers[instr.r4.rd].u32 = f32_mulAdd({unit->float_regs->registers[instr.r4.rs1].u32}, {unit->float_regs->registers[instr.r4.rs2].u32}, {unit->float_regs->registers[instr.r4.rs3].u32 ^ F32_SIGN}).v;
		accrue_flags(unit);
	}),
	InstructionInfo(0b10010, "fnmsub.s", InstrType::FFMAD, Encoding::R4,  RegFile::FLOAT, EXEC_DECL
	{
		set_rounding_mode(instr, unit);
		unit->float_regs->registers[instr.r4.rd].u32 = f32_mulAdd({unit->float_regs->registers[instr.r4.rs1].u32 ^ F32_SIGN}, {unit->float_regs->registers[instr.r4.rs2].u32}, {unit->float_regs->registers[instr.r4.rs3].u32}).v;
		accrue_flags(unit);
	}),
	InstructionInfo(0b10011, "fnmadd.s", InstrType::FFMAD, Encoding::R4,  RegFile::FLOAT, EXEC_DECL
	{
		set_rounding_mode(instr, unit);
		unit->float_regs->registers[instr.r4.rd].u32 = f32_mulAdd({unit->float_regs->registers[instr.r4.rs1].u32 ^ F32_SIGN}, {unit->float_regs->registers[instr.r4.rs2].u32}, {unit->float_regs->registers[instr.r4.rs3].u32 ^ F32_SIGN}).v;
		accrue_flags(unit);
	}),
	InstructionInfo(0b10100, META_DECL { return isa_OP_FP[instr.r.funct5]; }),
	InstructionInfo(0b10101, IMPL_NOTI),//reserved
	InstructionInfo(0b10110, IMPL_NONE),//custom-2/rv128
	InstructionInfo(0b10111, IMPL_NOTI),//48b
	InstructionInfo(0b11000, META_DECL{ return isa_BRANCH[instr.b.funct3]; }),
	InstructionInfo(0b11001, "jalr", InstrType::JUMP, Encoding::I,  RegFile::INT, CTRL_FLOW_DECL
	{
		vaddr_t next_PC = unit->pc + 4;
		unit->pc = (unit->int_regs->registers[instr.i.rs1].u64 + i_imm(instr)) & ~0x1ull; //zeroing lowbit is explicitly defined in the spec
		unit->int_regs->registers[instr.i.rd].u64 = next_PC;
		return true;
	}),
	InstructionInfo(0b11010, IMPL_NOTI),//reserved
	InstructionInfo(0b11011, "jal", InstrType::JUMP, Encoding::J,  RegFile::INT, CTRL_FLOW_DECL
	{
		unit->int_regs->registers[instr.j.rd].u64 = unit->pc + 4;
		unit->pc += j_imm(instr);
		return true;
	}),
	InstructionInfo(0b11100, META_DECL{ return instr.i.funct3 == 0 ? isa_SYSTEM[instr.i.funct12 & 1] : isa_CSR[instr.i.funct3]; }),
	InstructionInfo(0b11101, IMPL_NOTI),//reserved
	InstructionInfo(0b11110, IMPL_NONE),//custom-3/rv128
	InstructionInfo(0b11111, IMPL_NOTI),//>=80b
};

InstructionInfo const isa_SYSTEM[2] =
{
	InstructionInfo(0b000000000000, "ecall", InstrType::SYS, Encoding::I, RegFile::INT, EXEC_DECL
	{
		//TODO this could be useful for things like printing to console
	}),
	InstructionInfo(0b000000000001, "ebreak", InstrType::SYS, Encoding::I, RegFile::INT, EXEC_DECL
	{
		//break point
		add_breakpoint();
	}),
};

InstructionInfo const isa_CSR[8] = //i.funct3
{
	InstructionInfo(0b000, IMPL_NONE),//ecall/ebreak, decoded via isa_SYSTEM
	InstructionInfo(0b001, "csrrw", InstrType::SYS, Encoding::I, RegFile::INT, EXEC_DECL { exec_csr(instr, unit, 1, false); }),
	InstructionInfo(0b010, "csrrs", InstrType::SYS, Encoding::I, RegFile::INT, EXEC_DECL { exec_csr(instr, unit, 2, false); }),
	InstructionInfo(0b011, "csrrc", InstrType::SYS, Encoding::I, RegFile::INT, EXEC_DECL { exec_csr(instr, unit, 3, false); }),
	InstructionInfo(0b100, IMPL_NONE),
	InstructionInfo(0b101, "csrrwi", InstrType::SYS, Encoding::I, RegFile::INT, EXEC_DECL { exec_csr(instr, unit, 1, true); }),
	InstructionInfo(0b110, "csrrsi", InstrType::SYS, Encoding::I, RegFile::INT, EXEC_DECL { exec_csr(instr, unit, 2, true); }),
	InstructionInfo(0b111, "csrrci", InstrType::SYS, Encoding::I, RegFile::INT, EXEC_DECL { exec_csr(instr, unit, 3, true); }),
};

InstructionInfo const isa_LOAD[7] =
{
	InstructionInfo(0b000, "lb", InstrType::LOAD, Encoding::I, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_load<int8_t>(unit, instr);
	}),
	InstructionInfo(0b001, "lh", InstrType::LOAD, Encoding::I, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_load<int16_t>(unit, instr);
	}),
	InstructionInfo(0b010, "lw", InstrType::LOAD, Encoding::I, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_load<int32_t>(unit, instr);
	}),
	InstructionInfo(0b011, "ld", InstrType::LOAD, Encoding::I, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_load<uint64_t>(unit, instr);
	}),
	InstructionInfo(0b100, "lbu", InstrType::LOAD, Encoding::I, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_load<uint8_t>(unit, instr);
	}),
	InstructionInfo(0b101, "lhu", InstrType::LOAD, Encoding::I, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_load<uint16_t>(unit, instr);
	}),
	InstructionInfo(0b110, "lwu", InstrType::LOAD, Encoding::I, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_load<uint32_t>(unit, instr);
	}),
};

InstructionInfo const isa_STORE[4] =
{
	InstructionInfo(0b000, "sb", InstrType::STORE, Encoding::S, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_store<uint8_t>(unit, instr);
	}),
	InstructionInfo(0b001, "sh", InstrType::STORE, Encoding::S, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_store<uint16_t>(unit, instr);
	}),
	InstructionInfo(0b010, "sw", InstrType::STORE, Encoding::S, RegFile::INT, MEM_REQ_DECL
	{ 
		return _prepare_store<uint32_t>(unit, instr);
	}),
	InstructionInfo(0b011, "sd", InstrType::STORE, Encoding::S, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_store<uint64_t>(unit, instr);
	}),
};

InstructionInfo const isa_BRANCH[8] =
{
	InstructionInfo(0b000, "beq", InstrType::BRANCH, Encoding::B, RegFile::INT, CTRL_FLOW_DECL
	{
		if(unit->int_regs->registers[instr.b.rs1].u64 == unit->int_regs->registers[instr.b.rs2].u64)
		{
			unit->pc += b_imm(instr);
			return true;
		}
		return false;
	}),
	InstructionInfo(0b001, "bne", InstrType::BRANCH, Encoding::B, RegFile::INT, CTRL_FLOW_DECL
	{
		if(unit->int_regs->registers[instr.b.rs1].u64 != unit->int_regs->registers[instr.b.rs2].u64)
		{
			unit->pc += b_imm(instr);
			return true;
		}
		return false;
	}),
	InstructionInfo(0b010, IMPL_NONE),
	InstructionInfo(0b011, IMPL_NONE),
	InstructionInfo(0b100, "blt", InstrType::BRANCH, Encoding::B, RegFile::INT, CTRL_FLOW_DECL
	{
		if(unit->int_regs->registers[instr.b.rs1].s64 < unit->int_regs->registers[instr.b.rs2].s64)
		{
			unit->pc += b_imm(instr);
			return true;
		}
		return false;
	}),
	InstructionInfo(0b101, "bge", InstrType::BRANCH, Encoding::B, RegFile::INT, CTRL_FLOW_DECL
	{
		if(unit->int_regs->registers[instr.b.rs1].s64 >= unit->int_regs->registers[instr.b.rs2].s64)
		{
			unit->pc += b_imm(instr);
			return true;
		}
		return false;
	}),
	InstructionInfo(0b110, "bltu", InstrType::BRANCH, Encoding::B, RegFile::INT, CTRL_FLOW_DECL
	{
		if(unit->int_regs->registers[instr.b.rs1].u64 < unit->int_regs->registers[instr.b.rs2].u64)
		{
			unit->pc += b_imm(instr);
			return true;
		}
		return false;
	}),
	InstructionInfo(0b111, "bgeu", InstrType::BRANCH, Encoding::B, RegFile::INT, CTRL_FLOW_DECL
	{
		if(unit->int_regs->registers[instr.b.rs1].u64 >= unit->int_regs->registers[instr.b.rs2].u64)
		{
			unit->pc += b_imm(instr);
			return true;
		}
		return false;
	}),
};

InstructionInfo const isa_OP[3] = //(instr.r.funct7 >> 4) & 0x2 | instr.r.funct7 & 0x1
{
	InstructionInfo(0b000'0000,	META_DECL { return isa_OP_0x00[instr.r.funct3]; }),//OP-0x00
	InstructionInfo(0b000'0001,	META_DECL { return isa_OP_MULDIV[instr.r.funct3]; }),//OP-MULDIV
	InstructionInfo(0b010'0000,	META_DECL { return isa_OP_0x30[instr.r.funct3]; }),//OP-0x30
};

InstructionInfo const isa_OP_0x00[8] = //r.funct3
{
	InstructionInfo(0b000, "add", InstrType::IADD, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].s64 = unit->int_regs->registers[instr.r.rs1].s64 + unit->int_regs->registers[instr.r.rs2].s64;
	}),
	InstructionInfo(0b001, "sll", InstrType::ILOGICAL, Encoding::R, RegFile::INT, EXEC_DECL
	{
		//take lowest 5 bits of register[r2] and shift by that ammount
		unit->int_regs->registers[instr.r.rd].u64 = unit->int_regs->registers[instr.r.rs1].u64 << (unit->int_regs->registers[instr.r.rs2].u8 & 0x3f);
	}),
	InstructionInfo(0b010, "slt", InstrType::ILOGICAL, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].u64 = unit->int_regs->registers[instr.r.rs1].s64 < unit->int_regs->registers[instr.r.rs2].s64;
	}),
	InstructionInfo(0b011, "sltu", InstrType::ILOGICAL, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].u64 = unit->int_regs->registers[instr.r.rs1].u64 < unit->int_regs->registers[instr.r.rs2].u64;
	}),
	InstructionInfo(0b100, "xor", InstrType::ILOGICAL, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].u64 = unit->int_regs->registers[instr.r.rs1].u64 ^ unit->int_regs->registers[instr.r.rs2].u64;
	}),
	InstructionInfo(0b101, "srl", InstrType::ILOGICAL, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].u64 = unit->int_regs->registers[instr.r.rs1].u64 >> (unit->int_regs->registers[instr.r.rs2].u8 & 0x3f);
	}),
	InstructionInfo(0b110, "or", InstrType::ILOGICAL, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].u64 = unit->int_regs->registers[instr.r.rs1].u64 | unit->int_regs->registers[instr.r.rs2].u64;
	}),
	InstructionInfo(0b111, "and", InstrType::ILOGICAL, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].u64 = unit->int_regs->registers[instr.r.rs1].u64 & unit->int_regs->registers[instr.r.rs2].u64;
	}),
};

InstructionInfo const isa_OP_0x30[8] = //r.funct3
{
	InstructionInfo(0b000, "sub", InstrType::IADD, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].s64 = unit->int_regs->registers[instr.r.rs1].s64 - unit->int_regs->registers[instr.r.rs2].s64;
	}),
	InstructionInfo(0b001, IMPL_NONE),
	InstructionInfo(0b010, IMPL_NONE),
	InstructionInfo(0b011, IMPL_NONE),
	InstructionInfo(0b100, IMPL_NONE),
	InstructionInfo(0b101, "sra", InstrType::ILOGICAL, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].s64 = unit->int_regs->registers[instr.r.rs1].s64 >> (unit->int_regs->registers[instr.r.rs2].u8 & 0b11'1111);
	}),
	InstructionInfo(0b110, IMPL_NONE),
	InstructionInfo(0b111, IMPL_NONE),
};

InstructionInfo const isa_OP_IMM[8] = //i.funct3
{
	InstructionInfo(0b000, "addi", InstrType::IADD, Encoding::I, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.i.rd].s64 = unit->int_regs->registers[instr.i.rs1].s64 + i_imm(instr);
	}),
	InstructionInfo(0b001, "slli", InstrType::ILOGICAL, Encoding::I, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].u64 = unit->int_regs->registers[instr.i.rs1].u64 << instr.i.shamt6;
	}),
	InstructionInfo(0b010, "slti", InstrType::ILOGICAL, Encoding::I, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.i.rd].u64 = unit->int_regs->registers[instr.i.rs1].s64 < i_imm(instr);
	}),
	InstructionInfo(0b011, "sltui", InstrType::ILOGICAL, Encoding::I, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.i.rd].u64 = unit->int_regs->registers[instr.i.rs1].u64 < (uint64_t)i_imm(instr);
	}),
	InstructionInfo(0b100, "xori", InstrType::ILOGICAL, Encoding::I, RegFile::INT, EXEC_DECL{
		unit->int_regs->registers[instr.i.rd].u64 = unit->int_regs->registers[instr.i.rs1].u64 ^ i_imm(instr);
	}),
	InstructionInfo(0b101,	META_DECL { return isa_OP_IMM_SR[instr.i.imm_11_6 >> 4]; }),
	InstructionInfo(0b110, "ori", InstrType::ILOGICAL, Encoding::I, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.i.rd].u64 = unit->int_regs->registers[instr.i.rs1].u64 | i_imm(instr);
	}),
	InstructionInfo(0b111, "andi", InstrType::ILOGICAL, Encoding::I, RegFile::INT, EXEC_DECL{
		unit->int_regs->registers[instr.i.rd].u64 = unit->int_regs->registers[instr.i.rs1].u64 & i_imm(instr);
	}),
};

InstructionInfo const isa_OP_IMM_SR[2] = //i.imm_11_6 >> 4
{
	InstructionInfo(0b00'0000'101, "srli", InstrType::ILOGICAL, Encoding::I, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].u64 = unit->int_regs->registers[instr.i.rs1].u64 >> instr.i.shamt6;
	}),
	InstructionInfo(0b01'0000'101, "srai", InstrType::ILOGICAL, Encoding::I, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].s64 = unit->int_regs->registers[instr.i.rs1].s64 >> instr.i.shamt6;
	}),
};

InstructionInfo const isa_OP_32[3] =
{
	InstructionInfo(0b000'0000,	META_DECL { return isa_OP_32_0x00[instr.r.funct3]; }),//OP-32-0x00
	InstructionInfo(0b000'0001,	META_DECL { return isa_OP_32_MULDIV[instr.r.funct3]; }),//OP-32-MULDIV
	InstructionInfo(0b010'0000,	META_DECL { return isa_OP_32_0x30[instr.r.funct3]; }),//OP-32-0x30
};

InstructionInfo const isa_OP_32_0x00[8] = //r.funct3
{
	InstructionInfo(0b000, "addw", InstrType::IADD, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].s64 = unit->int_regs->registers[instr.r.rs1].s32 + unit->int_regs->registers[instr.r.rs2].s32;
	}),
	InstructionInfo(0b001, "sllw", InstrType::ILOGICAL, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].u32 = unit->int_regs->registers[instr.r.rs1].u32 << (unit->int_regs->registers[instr.r.rs2].u8 & 0x1f);
	}),
	InstructionInfo(0b010, IMPL_NONE),
	InstructionInfo(0b011, IMPL_NONE),
	InstructionInfo(0b100, IMPL_NONE),
	InstructionInfo(0b101, "srlw", InstrType::ILOGICAL, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].u32 = unit->int_regs->registers[instr.r.rs1].u32 >> (unit->int_regs->registers[instr.r.rs2].u8 & 0x1f);
	}),
	InstructionInfo(0b110, IMPL_NONE),
	InstructionInfo(0b111, IMPL_NONE),
};

InstructionInfo const isa_OP_32_0x30[8] = //r.funct3
{
	InstructionInfo(0b000, "subw", InstrType::IADD, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].s64 = unit->int_regs->registers[instr.r.rs1].s32 - unit->int_regs->registers[instr.r.rs2].s32;
	}),
	InstructionInfo(0b001, IMPL_NONE),
	InstructionInfo(0b010, IMPL_NONE),
	InstructionInfo(0b011, IMPL_NONE),
	InstructionInfo(0b100, IMPL_NONE),
	InstructionInfo(0b101, "sraw", InstrType::ILOGICAL, Encoding::R,  RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].s32 = unit->int_regs->registers[instr.r.rs1].s32 >> (unit->int_regs->registers[instr.r.rs2].u8 & 0b1'1111);
	}),
	InstructionInfo(0b110, IMPL_NONE),
	InstructionInfo(0b111, IMPL_NONE),
};

InstructionInfo const isa_OP_IMM_32[8] = //i.funct3
{
	InstructionInfo(0b000, "addiw", InstrType::IADD, Encoding::I, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.i.rd].s64 = unit->int_regs->registers[instr.i.rs1].s32 + (int32_t)i_imm(instr);
	}),
	InstructionInfo(0b001, "slliw", InstrType::ILOGICAL, Encoding::I, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.i.rd].u32 = unit->int_regs->registers[instr.i.rs1].u32 << instr.i.shamt5;
	}),
	InstructionInfo(0b010, IMPL_NONE),
	InstructionInfo(0b011, IMPL_NONE),
	InstructionInfo(0b100, IMPL_NONE),
	InstructionInfo(0b101, META_DECL { return isa_OP_IMM_32_SR[instr.i.imm_11_5 >> 5]; }), //OP-32-IMM-SR
	InstructionInfo(0b110, IMPL_NONE),
	InstructionInfo(0b111, IMPL_NONE),
};

InstructionInfo const isa_OP_IMM_32_SR[2] = //i.imm_11_5 >> 5
{
	InstructionInfo(0b00'0000'101, "srliw", InstrType::ILOGICAL, Encoding::I, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].u32 = unit->int_regs->registers[instr.i.rs1].u32 >> instr.i.shamt5;
	}),
	InstructionInfo(0b01'0000'101, "sraiw", InstrType::ILOGICAL, Encoding::I, RegFile::INT, EXEC_DECL
	{
			unit->int_regs->registers[instr.r.rd].s32 = unit->int_regs->registers[instr.i.rs1].s32 >> instr.i.shamt5;
	}),
};



//RV64M
InstructionInfo const isa_OP_MULDIV[8] = //r.funct3
{
	InstructionInfo(0b000, "mul", InstrType::IMUL, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].s64 = unit->int_regs->registers[instr.r.rs1].s64 * unit->int_regs->registers[instr.r.rs2].s64;
	}),
	InstructionInfo(0b001, IMPL_NOTI),//mulh
	InstructionInfo(0b010, IMPL_NOTI),//mulhsu
	InstructionInfo(0b011, IMPL_NOTI),//mulhu
	InstructionInfo(0b100, "div", InstrType::IDIV, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].s64 = unit->int_regs->registers[instr.r.rs1].s64 / unit->int_regs->registers[instr.r.rs2].s64;
	}),
	InstructionInfo(0b101, "divu", InstrType::IDIV, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].u64 = unit->int_regs->registers[instr.r.rs1].u64 / unit->int_regs->registers[instr.r.rs2].u64;
	}),
	InstructionInfo(0b110, "rem", InstrType::IDIV, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].s64 = unit->int_regs->registers[instr.r.rs1].s64 % unit->int_regs->registers[instr.r.rs2].s64;
	}),
	InstructionInfo(0b111, "remu", InstrType::IDIV, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].u64 = unit->int_regs->registers[instr.r.rs1].u64 % unit->int_regs->registers[instr.r.rs2].u64;
	}),
};

InstructionInfo const isa_OP_32_MULDIV[8] = //r.funct3
{
	InstructionInfo(0b000, "mulw", InstrType::IMUL, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].s64 = unit->int_regs->registers[instr.r.rs1].s32 * unit->int_regs->registers[instr.r.rs2].s32;
	}),
	InstructionInfo(0b001, IMPL_NONE),
	InstructionInfo(0b010, IMPL_NONE),
	InstructionInfo(0b011, IMPL_NONE),
	InstructionInfo(0b100, "divw", InstrType::IDIV, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].s64 = unit->int_regs->registers[instr.r.rs1].s32 / unit->int_regs->registers[instr.r.rs2].s32;
	}),
	InstructionInfo(0b101, "divuw", InstrType::IDIV, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].s64 = unit->int_regs->registers[instr.r.rs1].u32 / unit->int_regs->registers[instr.r.rs2].u32;
	}),
	InstructionInfo(0b110, "remw", InstrType::IDIV, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].s64 = unit->int_regs->registers[instr.r.rs1].s32 % unit->int_regs->registers[instr.r.rs2].s32;
	}),
	InstructionInfo(0b111, "remuw", InstrType::IDIV, Encoding::R, RegFile::INT, EXEC_DECL
	{
		unit->int_regs->registers[instr.r.rd].s64 = unit->int_regs->registers[instr.r.rs1].u32 % unit->int_regs->registers[instr.r.rs2].u32;
	}),
};



//RV64A
InstructionInfo const isa_AMO[2] = //r.funct3 & 0x1
{
	InstructionInfo(0b000,	META_DECL { return isa_AMO_32[instr.r.funct5 >> 2]; }),
	InstructionInfo(0b001,	META_DECL { return isa_AMO_64[instr.r.funct5 >> 2]; }),
};

InstructionInfo const isa_AMO_32[8] = //r.funct5 >> 2
{
	InstructionInfo(0b000, "amoadd.w", InstrType::ATOMIC, Encoding::R, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_amo<int32_t, MemoryRequest::Type::AMO_ADD> (unit, instr);
	}),
	InstructionInfo(0b001, "amoxor.w", InstrType::ATOMIC, Encoding::R, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_amo<int32_t, MemoryRequest::Type::AMO_XOR>(unit, instr);
	}),
	InstructionInfo(0b010, "amoor.w", InstrType::ATOMIC, Encoding::R, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_amo<int32_t, MemoryRequest::Type::AMO_OR>(unit, instr);
	}),
	InstructionInfo(0b011, "amoand.w", InstrType::ATOMIC, Encoding::R, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_amo<int32_t, MemoryRequest::Type::AMO_AND>(unit, instr);
	}),
	InstructionInfo(0b100, "amomin.w", InstrType::ATOMIC, Encoding::R, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_amo<int32_t, MemoryRequest::Type::AMO_MIN>(unit, instr);
	}),
	InstructionInfo(0b101, "amomax.w", InstrType::ATOMIC, Encoding::R, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_amo<int32_t, MemoryRequest::Type::AMO_MAX>(unit, instr);
	}),
	InstructionInfo(0b110, "amominu.w", InstrType::ATOMIC, Encoding::R, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_amo<uint32_t, MemoryRequest::Type::AMO_MINU>(unit, instr);
	}),
	InstructionInfo(0b111, "amomaxu.w", InstrType::ATOMIC, Encoding::R, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_amo<uint32_t, MemoryRequest::Type::AMO_MAXU>(unit, instr);
	}),
};

InstructionInfo const isa_AMO_64[8] = //r.funct5 >> 2
{
	InstructionInfo(0b000, "amoadd.d", InstrType::ATOMIC, Encoding::R, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_amo<int64_t, MemoryRequest::Type::AMO_ADD>(unit, instr);
	}),
	InstructionInfo(0b001, "amoxor.d", InstrType::ATOMIC, Encoding::R, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_amo<int64_t, MemoryRequest::Type::AMO_XOR>(unit, instr);
	}),
	InstructionInfo(0b010, "amoor.d", InstrType::ATOMIC, Encoding::R, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_amo<int64_t, MemoryRequest::Type::AMO_OR>(unit, instr);
	}),
	InstructionInfo(0b011, "amoand.d", InstrType::ATOMIC, Encoding::R, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_amo<int64_t, MemoryRequest::Type::AMO_AND>(unit, instr);
	}),
	InstructionInfo(0b100, "amomin.d", InstrType::ATOMIC, Encoding::R, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_amo<int64_t, MemoryRequest::Type::AMO_MIN>(unit, instr);
	}),
	InstructionInfo(0b101, "amomax.d", InstrType::ATOMIC, Encoding::R, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_amo<int64_t, MemoryRequest::Type::AMO_MAX>(unit, instr);
	}),
	InstructionInfo(0b110, "amominu.d", InstrType::ATOMIC, Encoding::R, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_amo<int64_t, MemoryRequest::Type::AMO_MINU>(unit, instr);
	}),
	InstructionInfo(0b111, "amomaxu.d", InstrType::ATOMIC, Encoding::R, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_amo<int64_t, MemoryRequest::Type::AMO_MAXU>(unit, instr);
	}),
};



//RV64F
InstructionInfo const isa_LOAD_FP[4] = //i.funct3
{
	InstructionInfo(0b001, IMPL_NOTI),//flb
	InstructionInfo(0b010, IMPL_NOTI),//flh
	InstructionInfo(0b010, "flw", InstrType::LOAD, Encoding::I, RegFile::FLOAT, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_load<float>(unit, instr);
	}),
	InstructionInfo(0b011, IMPL_NOTI),//fld
};

InstructionInfo const isa_STORE_FP[4] = //r.funct3
{
	InstructionInfo(0b001, IMPL_NOTI),//fsb
	InstructionInfo(0b010, IMPL_NOTI),//fsh
	InstructionInfo(0b010, "fsw", InstrType::STORE, Encoding::S, RegFile::FLOAT, RegFile::INT, MEM_REQ_DECL
	{
		return _prepare_store<float>(unit,instr);
	}),
	InstructionInfo(0b011, IMPL_NOTI),//fsd
};

InstructionInfo const isa_OP_FP[32] = //r.funct5
{
	InstructionInfo(0b000'00, "fadd.s", InstrType::FADD, Encoding::R, RegFile::FLOAT, EXEC_DECL 
	{
		set_rounding_mode(instr, unit);
		unit->float_regs->registers[instr.r.rd].u32 = f32_add({unit->float_regs->registers[instr.r.rs1].u32}, {unit->float_regs->registers[instr.r.rs2].u32}).v;
		accrue_flags(unit);
	}),
	InstructionInfo(0b000'01, "fsub.s", InstrType::FADD, Encoding::R, RegFile::FLOAT, EXEC_DECL
	{
		set_rounding_mode(instr, unit);
		unit->float_regs->registers[instr.r.rd].u32 = f32_sub({unit->float_regs->registers[instr.r.rs1].u32}, {unit->float_regs->registers[instr.r.rs2].u32}).v;
		accrue_flags(unit);
	}),
	InstructionInfo(0b000'10, "fmul.s", InstrType::FMUL, Encoding::R, RegFile::FLOAT, EXEC_DECL 
	{
		set_rounding_mode(instr, unit);
		unit->float_regs->registers[instr.r.rd].u32 = f32_mul({unit->float_regs->registers[instr.r.rs1].u32}, {unit->float_regs->registers[instr.r.rs2].u32}).v;
		accrue_flags(unit);
	}),
	InstructionInfo(0b000'11, "fdiv.s", InstrType::FDIV, Encoding::R, RegFile::FLOAT, EXEC_DECL 
	{
		set_rounding_mode(instr, unit);
		unit->float_regs->registers[instr.r.rd].u32 = f32_div({unit->float_regs->registers[instr.r.rs1].u32}, {unit->float_regs->registers[instr.r.rs2].u32}).v;
		accrue_flags(unit);
	}),
	InstructionInfo(0b001'00, META_DECL {return isa_OP_FSGNJ_FP[instr.r.funct3]; }),//FSGNJ
	InstructionInfo(0b001'01, META_DECL {return isa_OP_0x14_FP[instr.r.funct3]; }),//0x14
	InstructionInfo(0b001'10, IMPL_NONE),
	InstructionInfo(0b001'11, IMPL_NONE),

	InstructionInfo(0b010'00, IMPL_NONE),
	InstructionInfo(0b010'01, IMPL_NONE),
	InstructionInfo(0b010'10, IMPL_NONE),
	InstructionInfo(0b010'11, "fsqrt.s", InstrType::FSQRT, Encoding::R, RegFile::FLOAT, EXEC_DECL
	{
		set_rounding_mode(instr, unit);
		unit->float_regs->registers[instr.r.rd].u32 = f32_sqrt({unit->float_regs->registers[instr.r.rs1].u32}).v;
		accrue_flags(unit);
	}),
	InstructionInfo(0b011'00, "fisqrt.s", InstrType::FSQRT, Encoding::R, RegFile::FLOAT, EXEC_DECL
	{
#if defined __aarch64__
		unit->float_regs->registers[instr.r.rd].f32 = 1.0f / std::sqrt(unit->float_regs->registers[instr.r.rs1].f32);
#else
		unit->float_regs->registers[instr.r.rd].f32 = _mm_cvtss_f32(_mm_rsqrt_ps(_mm_set_ps1(unit->float_regs->registers[instr.r.rs1].f32)));
#endif
	}),
	InstructionInfo(0b011'01, "frcp.s", InstrType::FRCP, Encoding::R, RegFile::FLOAT, EXEC_DECL
	{
#if defined __aarch64__
		unit->float_regs->registers[instr.r.rd].f32 = 1.0f / unit->float_regs->registers[instr.r.rs1].f32;
#else
		unit->float_regs->registers[instr.r.rd].f32 = _mm_cvtss_f32(_mm_rcp_ss(_mm_set_ps1(unit->float_regs->registers[instr.r.rs1].f32)));
#endif
	}),
	InstructionInfo(0b011'10, IMPL_NONE),
	InstructionInfo(0b011'11, IMPL_NONE),

	InstructionInfo(0b100'00, IMPL_NONE),
	InstructionInfo(0b100'01, IMPL_NONE),
	InstructionInfo(0b100'10, IMPL_NONE),
	InstructionInfo(0b100'11, IMPL_NONE),

	InstructionInfo(0b101'00, META_DECL {return isa_OP_FCMP_FP[instr.r.funct3]; }),//0x50
	InstructionInfo(0b101'01, IMPL_NONE),
	InstructionInfo(0b101'10, IMPL_NONE),
	InstructionInfo(0b101'11, IMPL_NONE),

	InstructionInfo(0b110'00, META_DECL {return isa_OP_0x60_FP[instr.r.rs2]; }),//0x60
	InstructionInfo(0b110'01, IMPL_NONE),
	InstructionInfo(0b110'10, META_DECL {return isa_OP_0x68_FP[instr.r.rs2]; }),//0x68
	InstructionInfo(0b110'11, IMPL_NONE),

	InstructionInfo(0b111'00, META_DECL {return isa_OP_0x70_FP[instr.r.funct3 & 1]; }),//0x70: funct3 000 fmv.x.w, 001 fclass.s
	InstructionInfo(0b111'01, IMPL_NOTI),
	InstructionInfo(0b111'10, "fmv.w.x", InstrType::MOVE, Encoding::R, RegFile::FLOAT, RegFile::INT, EXEC_DECL 
	{
		unit->float_regs->registers[instr.r.rd].u32 = unit->int_regs->registers[instr.r.rs1].u32;
	}),
	InstructionInfo(0b1'1111, IMPL_NOTI),
};

InstructionInfo const isa_OP_0x70_FP[2] = //r.funct3
{
	InstructionInfo(0b0'0000, "fmv.x.w", InstrType::MOVE, Encoding::R, RegFile::INT, RegFile::FLOAT, EXEC_DECL 
	{
		unit->int_regs->registers[instr.r.rd].s64 = unit->float_regs->registers[instr.r.rs1].s32;
	}),
	InstructionInfo(0b0'0001, "fclass.s", InstrType::MOVE, Encoding::R, RegFile::INT, RegFile::FLOAT, EXEC_DECL 
	{
		unit->int_regs->registers[instr.r.rd].u64 = f32_classify({unit->float_regs->registers[instr.r.rs1].u32}); // no flags, as in Spike
	}),
};

InstructionInfo const isa_OP_FSGNJ_FP[3] = //r.funct3
{
	InstructionInfo(0b0'0000, "fsgnj.s", InstrType::FSIGN, Encoding::R, RegFile::FLOAT, EXEC_DECL 
	{
		unit->float_regs->registers[instr.r.rd].f32 = copysignf(unit->float_regs->registers[instr.r.rs1].f32, unit->float_regs->registers[instr.r.rs2].f32);
	}),
	InstructionInfo(0b0'0001, "fsgnjn.s", InstrType::FSIGN, Encoding::R, RegFile::FLOAT, EXEC_DECL 
	{
		unit->float_regs->registers[instr.r.rd].f32 = copysignf(unit->float_regs->registers[instr.r.rs1].f32, -unit->float_regs->registers[instr.r.rs2].f32);
	}),
	InstructionInfo(0b0'0010, "fsgnjx.s", InstrType::FSIGN, Encoding::R, RegFile::FLOAT, EXEC_DECL 
	{
		float rs1 = unit->float_regs->registers[instr.r.rs1].f32; 
		float rs2 = unit->float_regs->registers[instr.r.rs2].f32;
		unit->float_regs->registers[instr.r.rd].f32 = copysignf(rs1, (std::signbit(rs1) != std::signbit(rs2)) ? -1.0f : 1.0f);
	}),
};

InstructionInfo const isa_OP_0x14_FP[2] = //r.funct3
{
	InstructionInfo(0b0'0000, "fmin.s", InstrType::FMIN_MAX, Encoding::R, RegFile::FLOAT, EXEC_DECL 
	{
		// As Spike's fmin_s.h: -0 < +0; one NaN -> the other operand; two NaNs -> canonical NaN; sNaN sets NV.
		uint32_t a = unit->float_regs->registers[instr.r.rs1].u32, b = unit->float_regs->registers[instr.r.rs2].u32;
		bool less = f32_lt_quiet({a}, {b}) || (f32_eq({a}, {b}) && (a & F32_SIGN));
		if (f32_is_nan(a) && f32_is_nan(b)) unit->float_regs->registers[instr.r.rd].u32 = F32_CANONICAL_NAN;
		else unit->float_regs->registers[instr.r.rd].u32 = (less || f32_is_nan(b)) ? a : b;
		accrue_flags(unit);
	}),
	InstructionInfo(0b0'0001, "fmax.s", InstrType::FMIN_MAX, Encoding::R, RegFile::FLOAT, EXEC_DECL 
	{
		// As Spike's fmax_s.h: +0 > -0; one NaN -> the other operand; two NaNs -> canonical NaN; sNaN sets NV.
		uint32_t a = unit->float_regs->registers[instr.r.rs1].u32, b = unit->float_regs->registers[instr.r.rs2].u32;
		bool greater = f32_lt_quiet({b}, {a}) || (f32_eq({b}, {a}) && (b & F32_SIGN));
		if (f32_is_nan(a) && f32_is_nan(b)) unit->float_regs->registers[instr.r.rd].u32 = F32_CANONICAL_NAN;
		else unit->float_regs->registers[instr.r.rd].u32 = (greater || f32_is_nan(b)) ? a : b;
		accrue_flags(unit);
	}),
};

InstructionInfo const isa_OP_FCMP_FP[3] = //r.funct3
{
	InstructionInfo(0b0'0000, "fle.s", InstrType::FCMP, Encoding::R, RegFile::INT, RegFile::FLOAT, EXEC_DECL 
	{
		unit->int_regs->registers[instr.r.rd].u64 = f32_le({unit->float_regs->registers[instr.r.rs1].u32}, {unit->float_regs->registers[instr.r.rs2].u32}); // signaling: any NaN sets NV
		accrue_flags(unit);
	}),
	InstructionInfo(0b0'0001, "flt.s", InstrType::FCMP, Encoding::R, RegFile::INT, RegFile::FLOAT, EXEC_DECL 
	{
		unit->int_regs->registers[instr.r.rd].u64 = f32_lt({unit->float_regs->registers[instr.r.rs1].u32}, {unit->float_regs->registers[instr.r.rs2].u32}); // signaling: any NaN sets NV
		accrue_flags(unit);
	}),
	InstructionInfo(0b0'0010, "feq.s", InstrType::FCMP, Encoding::R, RegFile::INT, RegFile::FLOAT, EXEC_DECL 
	{
		unit->int_regs->registers[instr.r.rd].u64 = f32_eq({unit->float_regs->registers[instr.r.rs1].u32}, {unit->float_regs->registers[instr.r.rs2].u32}); // quiet: only sNaN sets NV
		accrue_flags(unit);
	}),
};

InstructionInfo const isa_OP_0x60_FP[4] = //r.rs2
{
	InstructionInfo(0b0'0000, "fcvt.w.s", InstrType::CONVERT, Encoding::R, RegFile::INT, RegFile::FLOAT, EXEC_DECL 
	{
		set_rounding_mode(instr, unit);
		unit->int_regs->registers[instr.r.rd].s64 = (int32_t)f32_to_i32({unit->float_regs->registers[instr.r.rs1].u32}, softfloat_roundingMode, true); // sign-extended, as Spike's sext32
		accrue_flags(unit);
	}),
	InstructionInfo(0b0'0001, "fcvt.wu.s", InstrType::CONVERT, Encoding::R, RegFile::INT, RegFile::FLOAT, EXEC_DECL 
	{
		set_rounding_mode(instr, unit);
		unit->int_regs->registers[instr.r.rd].s64 = (int32_t)f32_to_ui32({unit->float_regs->registers[instr.r.rs1].u32}, softfloat_roundingMode, true); // sign-extended, as Spike's sext32
		accrue_flags(unit);
	}),
	InstructionInfo(0b0'0010, "fcvt.l.s", InstrType::CONVERT, Encoding::R, RegFile::INT, RegFile::FLOAT, EXEC_DECL 
	{
		set_rounding_mode(instr, unit);
		unit->int_regs->registers[instr.r.rd].s64 = f32_to_i64({unit->float_regs->registers[instr.r.rs1].u32}, softfloat_roundingMode, true);
		accrue_flags(unit);
	}),
	InstructionInfo(0b0'0011, "fcvt.lu.s", InstrType::CONVERT, Encoding::R, RegFile::INT, RegFile::FLOAT, EXEC_DECL 
	{
		set_rounding_mode(instr, unit);
		unit->int_regs->registers[instr.r.rd].u64 = f32_to_ui64({unit->float_regs->registers[instr.r.rs1].u32}, softfloat_roundingMode, true);
		accrue_flags(unit);
	}),
};

InstructionInfo const isa_OP_0x68_FP[4] = //r.rs2
{
	InstructionInfo(0b0'0000, "fcvt.s.w", InstrType::CONVERT, Encoding::R, RegFile::FLOAT, RegFile::INT, EXEC_DECL 
	{
		set_rounding_mode(instr, unit);
		unit->float_regs->registers[instr.r.rd].u32 = i32_to_f32(unit->int_regs->registers[instr.r.rs1].s32).v;
		accrue_flags(unit);
	}),
	InstructionInfo(0b0'0001, "fcvt.s.wu", InstrType::CONVERT, Encoding::R, RegFile::FLOAT, RegFile::INT, EXEC_DECL 
	{
		set_rounding_mode(instr, unit);
		unit->float_regs->registers[instr.r.rd].u32 = ui32_to_f32(unit->int_regs->registers[instr.r.rs1].u32).v;
		accrue_flags(unit);
	}),
	InstructionInfo(0b0'0010, "fcvt.s.l", InstrType::CONVERT, Encoding::R, RegFile::FLOAT, RegFile::INT, EXEC_DECL 
	{
		set_rounding_mode(instr, unit);
		unit->float_regs->registers[instr.r.rd].u32 = i64_to_f32(unit->int_regs->registers[instr.r.rs1].s64).v;
		accrue_flags(unit);
	}),
	InstructionInfo(0b0'0011, "fcvt.s.lu", InstrType::CONVERT, Encoding::R, RegFile::FLOAT, RegFile::INT, EXEC_DECL 
	{
		set_rounding_mode(instr, unit);
		unit->float_regs->registers[instr.r.rd].u32 = ui64_to_f32(unit->int_regs->registers[instr.r.rs1].u64).v;
		accrue_flags(unit);
	}),
};

}}}
