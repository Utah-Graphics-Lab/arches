/* Spike wrapper: run every test case and leave the raw results in sig[],
   which Spike dumps to a file at exit (+signature=...). */
#define FP_WITH_CSR
#include "../cases_gen.h"

volatile uint64_t tohost   __attribute__((section(".tohost"), aligned(64)));
volatile uint64_t fromhost __attribute__((section(".tohost"), aligned(64)));

/* [0] marker, [1..FP_N_SHARED] shared group, then the CSR group */
volatile uint32_t sig[1 + FP_N_SHARED + FP_N_CSR] __attribute__((section(".data.sig"), aligned(16))) = { 1 };

int main(void)
{
    sig[0] = 0xF00DF00Du;
    fp_run_shared(sig + 1);
    fp_run_csr(sig + 1 + FP_N_SHARED);
    return 0;
}
