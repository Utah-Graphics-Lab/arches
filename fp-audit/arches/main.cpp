// Arches wrapper: a TRaX kernel in which ONE thread runs the shared test group
// and writes the raw results into the framebuffer. Arches saves the framebuffer
// as a lossless PNG (arches-out.png), which compare.py decodes back into 32-bit words.
// Since the CSR fix (design note D1), the CSR group runs here too, after the shared group.
#include "stdafx.hpp"
#include "include.hpp"
#include "custom-instr.hpp"
#define FP_WITH_CSR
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
		fp_run_csr(out + 1 + FP_N_SHARED);
	}
	return 0;
}
