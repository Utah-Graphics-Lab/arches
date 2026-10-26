# Same flags as src/trax-kernel/makefile, except -O2 instead of -Ofast
# (no fast-math: we want IEEE semantics in the compiler too).
CXX = riscv64-unknown-elf-g++

fp_test_kernel: main.cpp ../cases_gen.h
	$(CXX) -mno-relax -nostartfiles -emain -Wstack-usage=512 -mabi=lp64f -O2 -I ../../include -I ../../src/trax-kernel main.cpp -o $@
	riscv64-unknown-elf-objdump -d $@ > fp_test_kernel.dump

clean:
	rm -f fp_test_kernel fp_test_kernel.dump
