// Arches wrapper: a TRaX kernel in which ONE thread runs the shared test group
// and writes the raw results into the framebuffer. Arches saves the framebuffer
// as a lossless PNG (out.png), which compare.py decodes back into 32-bit words.
// The CSR group is not run here: any CSR access crashes Arches (see riscv.cpp:195).
#include "stdafx.hpp"
#include "include.hpp"
#include "custom-instr.hpp"
#include "../cases_gen.h"

int main(void)
{
	TRaXKernelArgs args = *(TRaXKernelArgs *)(void *)(TRAX_KERNEL_ARGS_ADDRESS);
	// Same work-distribution loop as the course kernels: fchthrd() hands out
	// indices 0, 1, 2, ... across all threads. Whichever thread receives index 0
	// runs the tests; the others just take indices until they run out.
	for (uint index = fchthrd(); index < args.framebuffer_size; index = fchthrd())
	{
		if (index != 0) continue;
		volatile uint32_t* out = (volatile uint32_t*)args.framebuffer;
		out[0] = 0xF00DF00Du;                 // marker: "the tests ran"
		fp_run_shared(out + 1);
	}
	return 0;
}
