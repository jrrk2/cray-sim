# Cray X-MP FPGA implementation: build and test.
#
#   make test        - run every test (FPU differential, CPU co-simulation, hardware-mode tests)
#   make fpu         - FPU vs. simulator floating point (cray_float.cpp)
#   make cosim       - CPU lock-step co-simulation vs. the C++ SoftCpu (SIM_COMPAT=1 build)
#   make hwtest      - directed tests for hardware-mode behaviour (SIM_COMPAT=0 build)
#   make board       - VC707 system top (block-RAM memory) running the self-checking demo;
#                      also writes board/vc707/demo.hex, the block-RAM image for the bitstream
#   make ctl         - the VC707 controller (UART console, repeatable runs) around the system
#   make synthgui    - install as the synthgui project vc707_cray (SYNTHGUI=~/synthgui, SYS_DIV, CLK_HZ)
#   make bit         - VC707 synthesis, place & route and bitstream (needs vivado in PATH)
#
# The C++ simulator library is built first (../simulator/sim_lib) and linked into the test
# benches, so the reference model is the simulator code itself, not a re-implementation.

SIM      := $(abspath ../simulator)
SIMLIB   := $(SIM)/_lib/linux_release/libsim_lib.a
JOBS     ?= 16
FPU_ITERS   ?= 300000
COSIM_SEEDS ?= 200
COSIM_INSTS ?= 3000

VFLAGS   := --cc --exe --build -j $(JOBS) -Wall -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME -O3 --x-assign fast --x-initial fast
CFLAGS   := -std=c++17 -O2 -I$(SIM)/sim_lib -DCRAY_HOST_SYSTEM=linux -Wno-deprecated-declarations
LDFLAGS  := -L$(SIM)/_lib/linux_release -Wl,--start-group -lsim_lib -lboost_filesystem -lboost_regex \
            -lboost_thread -lboost_chrono -lncurses -lpanel -Wl,--end-group -lpthread

RTL_CPU  := rtl/cray_fpu_pipe.sv rtl/cray_cpu.sv rtl/cray_cluster.sv tb/tb_top.sv

.PHONY: all test synthgui fpu fpu_pipe cosim iop_cosim cluster system hwtest board ctl bit bit_iop bit_ddr system_ddr cache clean

all: test

$(SIMLIB):
	$(MAKE) -C $(SIM)/sim_lib build

obj_fpu/Vcray_fpu: rtl/cray_fpu.sv tb/tb_fpu.cpp $(SIMLIB)
	verilator $(VFLAGS) --Mdir obj_fpu rtl/cray_fpu.sv tb/tb_fpu.cpp -CFLAGS "$(CFLAGS)" -LDFLAGS "$(LDFLAGS)" >obj_fpu.log 2>&1 || (cat obj_fpu.log; false)

obj_fpu_pipe/Vcray_fpu_pipe: rtl/cray_fpu_pipe.sv tb/tb_fpu_pipe.cpp $(SIMLIB)
	verilator $(VFLAGS) --Mdir obj_fpu_pipe rtl/cray_fpu_pipe.sv tb/tb_fpu_pipe.cpp -CFLAGS "$(CFLAGS)" -LDFLAGS "$(LDFLAGS)" >obj_fpu_pipe.log 2>&1 || (cat obj_fpu_pipe.log; false)

obj_compat/Vtb_top: $(RTL_CPU) tb/boost_timer_shim.cpp tb/tb_cosim.cpp tb/golden.h tb/xmp_asm.h tb/rtl_driver.h tb/xmp_image.h $(SIMLIB)
	verilator $(VFLAGS) -GSIM_COMPAT=1\'b1 --top-module tb_top --Mdir obj_compat $(RTL_CPU) tb/tb_cosim.cpp tb/boost_timer_shim.cpp \
	    -CFLAGS "$(CFLAGS)" -LDFLAGS "$(LDFLAGS)" >obj_compat.log 2>&1 || (cat obj_compat.log; false)

obj_hw/Vtb_top: $(RTL_CPU) tb/boost_timer_shim.cpp tb/tb_hw.cpp tb/xmp_asm.h tb/rtl_driver.h tb/xmp_image.h $(SIMLIB)
	verilator $(VFLAGS) -GSIM_COMPAT=1\'b0 --top-module tb_top --Mdir obj_hw $(RTL_CPU) tb/tb_hw.cpp tb/boost_timer_shim.cpp \
	    -CFLAGS "$(CFLAGS)" -LDFLAGS "$(LDFLAGS)" >obj_hw.log 2>&1 || (cat obj_hw.log; false)

# IOP lock step against IopCpu_c in a full COS machine (IOP_DIR: a COS run directory set up by
# run_tmux cos_install; tb_iop.cfg is made there from its cos_117_tmux.cfg)
IOP_DIR  ?= $(abspath ..)
IOP_ARGS ?=
obj_iop/Viop_cpu: rtl/iop/iop_cpu.sv tb/tb_iop.cpp tb/boost_timer_shim.cpp $(SIMLIB)
	verilator $(VFLAGS) -GRTC_EXT=1\'b1 --top-module iop_cpu --Mdir obj_iop rtl/iop/iop_cpu.sv tb/tb_iop.cpp tb/boost_timer_shim.cpp \
	    -CFLAGS "$(CFLAGS)" -LDFLAGS "$(LDFLAGS)" >obj_iop.log 2>&1 || (cat obj_iop.log; false)

$(IOP_DIR)/tb_iop.cfg: $(IOP_DIR)/cos_117_tmux.cfg
	sed -e 's/InstructionBurstSize[[:space:]]*[0-9]*/InstructionBurstSize 1/' \
	    -e 's/^\([[:space:]]*\)TIChannelIdx\(.*\)/\1TIChannelIdx\2\n\1BasePort 23000/' $< > $@

iop_cosim: obj_iop/Viop_cpu $(IOP_DIR)/tb_iop.cfg
	./obj_iop/Viop_cpu $(IOP_DIR) tb_iop.cfg $(IOP_ARGS)

RTL_IOP  := rtl/iop/iop_cpu.sv rtl/iop/iop_lmem.sv rtl/iop/iop_mos.sv rtl/iop/iop_craych.sv rtl/iop/iop_hostmem.sv rtl/iop/iop_cluster.sv

# buffer memory image: the IOS (iop_kern.bin) and the buffer pokes of the COS configuration
obj_cluster/buf.hex: tools/mkbuf.py ../cos_117.cfg
	mkdir -p obj_cluster && python3 tools/mkbuf.py ../cos_117.cfg .. 65536 > $@

# the RTL IOP cluster deadstarting the IOS, with consoles only
obj_cluster/Viop_cluster: $(RTL_IOP) tb/tb_cluster.cpp obj_cluster/buf.hex
	verilator $(VFLAGS) -GBUF_INIT='"obj_cluster/buf.hex"' --top-module iop_cluster --Mdir obj_cluster $(RTL_IOP) tb/tb_cluster.cpp \
	    >obj_cluster.log 2>&1 || (cat obj_cluster.log; false)

# the IOS gets as far as loading its kernel from the deadstart tape (no Peripheral Expander here)
cluster: obj_cluster/Viop_cluster
	./obj_cluster/Viop_cluster --expect "MOS TEST COMPLETE" --expect "IOP-0 HALT 102"

# Cray CPU + IOP cluster + console, as built for the VC707 (vc707_iop_top)
# the device processor: PicoRV32 (z86_pc's copy), its program (fw/), lowRISC's SD host for the board
Z86_VC707 ?= $(HOME)/z86_pc/boards/vc707
PICORV32  ?= $(Z86_VC707)/rtl/third_party/picorv32.v
SDHOST_DIR ?= $(Z86_VC707)/third_party/lowrisc-fpga/board/vc707/src
SDHOST    := $(addprefix $(SDHOST_DIR)/,sd_crc_7.v sd_crc_16.v sd_cmd_serial_host.v sd_data_serial_host.sv sd_top.sv sd_periph.sv)
FW_HEX    := fw/build/ios_fw.hex
$(FW_HEX): fw/ios_fw.c fw/crt0.S fw/link.ld fw/Makefile
	$(MAKE) -C fw
RTL_XMPSYS = rtl/cray_fpu_pipe.sv rtl/cray_cpu.sv rtl/cray_cluster.sv rtl/cray_xmp_top.sv $(RTL_IOP) rtl/iop/iop_fwdev.sv \
             rtl/iop/iop_console.sv rtl/ios_ctl.sv rtl/mem_cache.sv rtl/ddr_bridge.sv rtl/xmp_system.sv
obj_system/Vxmp_system: $(RTL_XMPSYS) tb/tb_system.cpp tb/sd_host_model.h tb/picorv32.vlt obj_cluster/buf.hex $(FW_HEX)
	verilator $(VFLAGS) -GBUF_INIT='"obj_cluster/buf.hex"' -GFW_HEX='"$(FW_HEX)"' -GSIM=1\'b1 --top-module xmp_system --Mdir obj_system \
	    tb/picorv32.vlt $(PICORV32) $(RTL_XMPSYS) tb/tb_system.cpp \
	    >obj_system.log 2>&1 || (cat obj_system.log; false)

# the same with the simulator's memory sizes (cos_117.cfg: 4M words of central and of buffer memory),
# which the FPGA does not have in block RAM
obj_system_big/Vxmp_system: $(RTL_XMPSYS) tb/tb_system.cpp tb/sd_host_model.h tb/picorv32.vlt obj_cluster/buf.hex $(FW_HEX)
	verilator $(VFLAGS) -GBUF_INIT='"obj_cluster/buf.hex"' -GFW_HEX='"$(FW_HEX)"' -GSIM=1\'b1 -GMEM_AW=22 -GBUF_AW=22 \
	    --top-module xmp_system --Mdir obj_system_big tb/picorv32.vlt $(PICORV32) $(RTL_XMPSYS) tb/tb_system.cpp \
	    >obj_system_big.log 2>&1 || (cat obj_system_big.log; false)

# the DDR cache and bridge alone (tb/tb_cache.cpp): random traffic from three clients through a
# 16-line cache to the AXI model, every read checked against a reference memory
obj_cache/rom64.hex:
	mkdir -p obj_cache && python3 -c "import random; random.seed(3); print(''.join('%016x\\n' % random.getrandbits(64) for _ in range(64)), end='')" > $@
obj_cache/Vcache_tb_top: rtl/mem_cache.sv rtl/ddr_bridge.sv tb/cache_tb_top.sv tb/tb_cache.cpp tb/axi_mem_model.h obj_cache/rom64.hex
	verilator $(VFLAGS) -GROM_INIT='"obj_cache/rom64.hex"' --top-module cache_tb_top --Mdir obj_cache \
	    rtl/mem_cache.sv rtl/ddr_bridge.sv tb/cache_tb_top.sv tb/tb_cache.cpp -CFLAGS -I$(CURDIR)/tb \
	    >obj_cache.log 2>&1 || (cat obj_cache.log; false)
cache: obj_cache/Vcache_tb_top
	./obj_cache/Vcache_tb_top obj_cache/rom64.hex 1000000

# central and buffer memory in DDR (the MIG's AXI, modelled by tb/axi_mem_model.h) behind the block
# RAM cache, as the VC707 build with DDR has them; the buffer memory image must fit the cache's ROM
BUF_ROM_WORDS := 8192
obj_system_ddr/Vxmp_system: $(RTL_XMPSYS) tb/tb_system.cpp tb/sd_host_model.h tb/axi_mem_model.h tb/picorv32.vlt obj_cluster/buf.hex $(FW_HEX)
	test $$(wc -l < obj_cluster/buf.hex) -le $(BUF_ROM_WORDS) || (echo "buf.hex is bigger than the ROM"; false)
	verilator $(VFLAGS) -GBUF_INIT='"obj_cluster/buf.hex"' -GFW_HEX='"$(FW_HEX)"' -GSIM=1\'b1 -GMEM_AW=22 -GBUF_AW=22 \
	    -GEXT_MEM=1\'b1 -GBUF_INIT_WORDS=$(BUF_ROM_WORDS) -CFLAGS -DDDR_MODEL \
	    --top-module xmp_system --Mdir obj_system_ddr tb/picorv32.vlt $(PICORV32) $(RTL_XMPSYS) tb/tb_system.cpp \
	    >obj_system_ddr.log 2>&1 || (cat obj_system_ddr.log; false)

system_ddr: obj_system_ddr/Vxmp_system
	./obj_system_ddr/Vxmp_system --cycles 80000000 --expect "MOS TEST COMPLETE" --expect "IOP-0 HALT 102"

system: obj_system/Vxmp_system
	./obj_system/Vxmp_system --expect "MOS TEST COMPLETE" --expect "IOP-0 HALT 102"

RTL_SYS  := rtl/cray_fpu_pipe.sv rtl/cray_cpu.sv rtl/cray_cluster.sv rtl/cray_xmp_top.sv

# The model loads obj_board/demo_sim.hex (written by the test itself) through MEM_INIT.
obj_board/Vcray_xmp_top: $(RTL_SYS) tb/boost_timer_shim.cpp tb/tb_board.cpp tb/xmp_asm.h tb/xmp_image.h $(SIMLIB)
	verilator $(VFLAGS) -GMEM_INIT='"obj_board/demo_sim.hex"' --top-module cray_xmp_top --Mdir obj_board $(RTL_SYS) \
	    tb/tb_board.cpp tb/boost_timer_shim.cpp -CFLAGS "$(CFLAGS)" -LDFLAGS "$(LDFLAGS)" >obj_board.log 2>&1 || (cat obj_board.log; false)

BOARD    := board/vc707/uart.sv board/vc707/vc707_ctl.sv

# the VC707 controller (UART console, run sequencer) around the system, with a short UART bit time
obj_ctl/Vvc707_ctl: $(RTL_SYS) $(BOARD) tb/tb_ctl.cpp obj_board/Vcray_xmp_top
	verilator $(VFLAGS) -GMEM_INIT='"obj_board/demo_sim.hex"' -GUART_DIV=8 --top-module vc707_ctl --Mdir obj_ctl \
	    $(RTL_SYS) $(BOARD) tb/tb_ctl.cpp >obj_ctl.log 2>&1 || (cat obj_ctl.log; false)

fpu: obj_fpu/Vcray_fpu
	./obj_fpu/Vcray_fpu $(FPU_ITERS) 1

fpu_pipe: obj_fpu_pipe/Vcray_fpu_pipe
	./obj_fpu_pipe/Vcray_fpu_pipe $(FPU_ITERS) 1

cosim: obj_compat/Vtb_top
	./obj_compat/Vtb_top --seeds $(COSIM_SEEDS) --insts $(COSIM_INSTS)

hwtest: obj_hw/Vtb_top
	./obj_hw/Vtb_top

board: obj_board/Vcray_xmp_top
	./obj_board/Vcray_xmp_top board/vc707/demo.hex obj_board/demo_sim.hex

ctl: board obj_ctl/Vvc707_ctl
	./obj_ctl/Vvc707_ctl

test: fpu fpu_pipe cosim hwtest board ctl

# install as a synthgui project (open flow: Verilator synthesis, nextpnr, Project X-Ray)
SYNTHGUI ?= $(HOME)/synthgui
SYS_DIV  ?= 20.000
CLK_HZ   ?= 50000000
synthgui: board
	board/vc707/synthgui_project.py $(SYNTHGUI) $(SYS_DIV) $(CLK_HZ)

bit: board ctl
	cd board/vc707 && vivado -mode batch -nojournal -log build/vivado.log -source build.tcl

# Cray CPU + IOP cluster (IOS in buffer memory, MIOP console on the UART)
bit_iop: system
	mkdir -p board/vc707/build_iop && cp obj_cluster/buf.hex board/vc707/build_iop/buf.hex && cp $(FW_HEX) board/vc707/build_iop/ios_fw.hex
	cd board/vc707 && vivado -mode batch -nojournal -log build_iop/vivado.log -source build_iop.tcl \
	    -tclargs $(PICORV32) $(SDHOST_DIR) $(Z86_VC707)/rtl/third_party

# the same with central and buffer memory in the DDR3 (cva6's MIG) behind the block RAM cache
MIG_DIR ?= $(HOME)/cva6/corev_apu/fpga/xilinx/xlnx_mig_7_ddr3/xlnx_mig_7_ddr3.srcs/sources_1/ip/xlnx_mig_7_ddr3
bit_ddr: system_ddr
	test $$(wc -l < obj_cluster/buf.hex) -le $(BUF_ROM_WORDS) || (echo "buf.hex is bigger than the ROM"; false)
	mkdir -p board/vc707/build_ddr && cp obj_cluster/buf.hex board/vc707/build_ddr/buf.hex && cp $(FW_HEX) board/vc707/build_ddr/ios_fw.hex
	cd board/vc707 && vivado -mode batch -nojournal -log build_ddr/vivado.log -source build_ddr.tcl \
	    -tclargs $(PICORV32) $(SDHOST_DIR) $(Z86_VC707)/rtl/third_party $(MIG_DIR)

clean:
	rm -rf obj_iop obj_cluster obj_cache obj_system obj_system_big obj_system_ddr board/vc707/build_ddr obj_fpu obj_fpu_pipe obj_compat obj_hw obj_board obj_ctl obj_*.log board/vc707/build board/vc707/build_iop
