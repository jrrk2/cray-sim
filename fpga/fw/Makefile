# The IOS device processor's program (ios_fw.hex: 16384 words for ios_ctl's block RAM), RV32IM.
#   make OUT=dir
RISCV_TOOLS ?= $(HOME)/riscv/tools/root/usr/bin
OUT ?= build
P   ?= $(RISCV_TOOLS)/riscv64-unknown-elf-
CFLAGS := -march=rv32im -mabi=ilp32 -Os -Wall -Wextra -Werror -ffreestanding -fno-builtin -nostdlib \
          -ffunction-sections -fdata-sections
WORDS := 16384

all: $(OUT)/ios_fw.hex
$(OUT)/ios_fw.elf: crt0.S ios_fw.c link.ld
	@mkdir -p $(OUT)
	$(P)gcc $(CFLAGS) -T link.ld -Wl,--gc-sections -Wl,--no-warn-rwx-segments -o $@ crt0.S ios_fw.c -lgcc
	$(P)objdump -d $@ > $(OUT)/ios_fw.dis
$(OUT)/ios_fw.hex: $(OUT)/ios_fw.elf
	$(P)objcopy -O binary $< $(OUT)/ios_fw.bin
	python3 -c "import struct; b=open('$(OUT)/ios_fw.bin','rb').read(); b+=bytes(-len(b)%4); w=struct.unpack('<%dI'%(len(b)//4),b); assert len(w)<=$(WORDS); open('$@','w').write(''.join('%08x\n'%x for x in w)+'00000000\n'*($(WORDS)-len(w))); print('ios_fw: %d bytes of %d'%(len(b),4*$(WORDS)))"
clean:
	rm -rf $(OUT)
.PHONY: all clean
