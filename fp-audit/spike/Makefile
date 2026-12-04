CC     = riscv64-unknown-elf-gcc
CFLAGS = -march=rv64imaf -mabi=lp64f -mcmodel=medany -O2 -ffreestanding -fno-builtin -nostdlib -nostartfiles -Wall

fp_test.elf: crt.S main.c ../cases_gen.h link.ld
	$(CC) $(CFLAGS) -T link.ld crt.S main.c -o $@
	riscv64-unknown-elf-objdump -d $@ > fp_test.dump

clean:
	rm -f fp_test.elf fp_test.dump
