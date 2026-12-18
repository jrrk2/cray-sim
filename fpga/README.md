# Cray X-MP CPU in an FPGA

A synthesizable SystemVerilog implementation of one Cray X-MP CPU (X mode, XMP1 configuration)
and of its I/O processors (IOPs). Both are checked instruction by instruction against this
repository's C++ simulator (`simulator/sim_lib`, `SoftCpu_c` and `IopCpu_c`). The first target
is a Xilinx **VC707** board (XC7VX485T) with main memory in block RAM.

## Layout

| Path | Contents |
|---|---|
| `rtl/cray_cpu.sv` | CPU: instruction fetch and decode, A/S/B/T/V registers, exchange sequence, interrupts and programmable clock, memory protection, scalar, block, strided and gather/scatter memory, vector unit, monitor instructions, cluster and channel ports |
| `rtl/cray_fpu_pipe.sv` | Pipelined floating-point units with bit-exact Cray arithmetic and the X-MP's latencies: add/subtract (6 clocks), full, rounded and half-precision multiply and reciprocal iteration (7), reciprocal approximation (14). One operation enters per clock. The CPU uses this one |
| `rtl/cray_fpu.sv` | The earlier iterative unit (about 13 clocks per multiply), kept as a smaller alternative; still tested by `make fpu` |
| `rtl/cray_cluster.sv` | Inter-CPU cluster shared registers (SB, ST, SM semaphores) and deadlock detection |
| `rtl/cray_xmp_top.sv` | System: CPU, clusters, block-RAM main memory, real-time clock, programmable-clock prescaler, memory load port, channel port |
| `rtl/iop/iop_cpu.sv` | IOP CPU: the 16-bit I/O processor (A, C, B, P, 512 operand registers, interrupt enable with its delayed set) and its built-in channels IOR, PFR, PXS (program exit stack), LME and RTC; four clocks per instruction |
| `rtl/iop/iop_cluster.sv` | IOP cluster: three IOPs (MIOP, BIOP, XIOP) with 64K-parcel local memories (`iop_lmem.sv`), the shared buffer memory and MOS channel (`iop_mos.sv`, also the deadstart load), the IOP-to-IOP links, the CI/CO channel pair to the Cray CPU with its master clear and deadstart (`iop_craych.sv`), HIA/HOA into Cray memory (`iop_hostmem.sv`), and a device port for every other channel |
| `rtl/xmp_system.sv` | Cray CPU + IOP cluster joined as in the simulator's `Mainframe_c`, with one MIOP console as a byte stream |
| `tools/mkbuf.py` | Buffer memory image (the IOS `iop_kern.bin` and buffer pokes of a simulator configuration) for `$readmemh` |
| `board/vc707/` | VC707 top (MMCM 200→100 MHz, buttons, LEDs), UART console and run sequencer, pin constraints, Vivado build script; `vc707_open_top.sv`, `vc707_open.xdc` and `synthgui_project.py` for the open-source flow |
| `tb/` | Verilator test benches; the reference model is the simulator library itself |

## Tests

```
make test     # all of the below
make fpu      # 300,000 random and edge-case operands per run, iterative FPU vs. cray_float.cpp
make fpu_pipe # the same operands streamed one per clock through the pipelined units
make cosim    # 200 random programs x 3,000 slots, lock-step against SoftCpu_c
make hwtest   # 12 directed tests of hardware-mode behaviour and external interfaces
make board    # the complete VC707 system running the self-checking demo
make ctl      # the VC707 controller: UART console, repeated runs, master clear
make iop_cosim # IOP lock-step against IopCpu_c through a full COS deadstart (IOP_DIR=<COS run dir>)
make cluster  # the RTL IOP cluster deadstarting the IOS, consoles only
make system   # Cray CPU + IOP cluster + console, as built for the board
make bit      # Vivado synthesis, place & route and bitstream for the VC707
make bit_iop  # the same for the Cray CPU + IOP cluster (vc707_iop_top)
make synthgui # install the design as a synthgui project (open-source flow, below)
```

The benches link `simulator/_lib/linux_release/libsim_lib.a`, which `make` builds first.
`tb/boost_timer_shim.cpp` stands in for `libboost_timer` on systems that have only its
headers.

* **FPU differential** (`tb_fpu.cpp`): every operation is compared bit for bit with
  `CFloat_t` and the simulator's multiply and reciprocal routines.
* **Co-simulation** (`tb_cosim.cpp`): each test builds two random programs (a user context,
  and a user or monitor context) that exchange with each other on exits, errors and
  interrupts. They use every instruction group, with random modes, protection windows (some
  deliberately short, to raise range errors), clusters, programmable-clock interrupts and
  injected I/O, inter-processor and deadlock interrupts. After every slot the bench compares
  all of the architectural state: P, A, S, B, T, all 512 V elements, VL, VM, XA,
  IBA/ILA/DBA/DLA, mode, flags, cluster number, PS, EAM, VNU, ESVL, the programmable-clock
  state, reset state, test-and-set blocking, the shared registers and the RTC. It compares
  all of memory every 64 slots. On a mismatch it prints the differing fields and the last
  12 slots. Planted RTL bugs (off-by-one limits, wrong exchange-packet fields, a missing
  absolute value, PCI flag handling, VNU handling and others) were each caught. The one
  planted bug the bench missed (compress-index saturation) cannot be reached
  architecturally.
* **Hardware-mode tests** (`tb_hw.cpp`, a `SIM_COMPAT=0` build): behaviour that deliberately
  differs from the simulator (below), plus the channel, RTC, IPI, XA, cluster, master clear
  and I/O-interrupt paths. The first three tests fail when run against the
  simulator-compatible build, which shows they check those differences.
* **IOP co-simulation** (`tb_iop.cpp`): the whole machine runs as `cray_sim` runs it, from
  a COS configuration (CPU, IOP cluster, disks, deadstart tape, consoles), with every IOP at
  an instruction burst of one. Each working IOP (0, 1 and 3) has an RTL copy that executes
  every instruction its reference executes; afterwards A, C, B, P, I and its pending set, E,
  the exit stack, PFR and PXS state and the written operand register are compared (all 512
  operand registers every 64K instructions), and stores must write what the reference
  wrote. The reference's channel status drives the RTL's interrupts and channel tests, and
  every I/O instruction to an outside channel must reach the RTL I/O port with the channel,
  function and A the reference used. The consoles are driven over their TCP ports with
  `run_tmux`'s `cos_deadstart` script, so the run goes from the IOS deadstart through COS
  startup. The simulator's clock is wall time; here it is a virtual clock (80 ns a loop), so
  runs are deterministic. `IOP_DIR` must be a COS run directory where `run_tmux
  cos_install` has been done; the bench writes `tb_iop.cfg` there.
* **Cluster and system tests** (`tb_cluster.cpp`, `tb_system.cpp`): the RTL cluster
  deadstarts from the buffer memory image. The IOS runs its MOS test, deadstarts the BIOP
  and XIOP through the IOP links, prints `MOS TEST COMPLETE`, and then tries to load its
  kernel from the deadstart tape through the Peripheral Expander. With no expander it stops
  with `IOP-0 HALT 102` (an expander timeout). That is as far as the IOS can get without
  devices; the tests check both messages.
* **Board test** (`tb_board.cpp`): the VC707 system top, including its block-RAM memory, runs
  the demo program. The demo does a vector SAXPY, checks the results against values
  computed by the simulator's FP code, and runs a scalar sum loop, 50 times over. A copy of
  the demo with one expected value corrupted must reach the failure path. The test also
  writes `board/vc707/demo.hex`, which is loaded into block RAM by the bitstream.

## Running on the VC707

`make bit` writes `board/vc707/build/cray_xmp_vc707.bit` (100 MHz, timing met). To load it:
`openFPGALoader --cable digilent board/vc707/build/cray_xmp_vc707.bit`. The demo runs once by
itself after configuration.

The board's USB-UART (CP2103, 115200 8N1) is a console for the run sequencer (`board/vc707/vc707_ctl.sv`):

```
Cray X-MP on VC707: d = deadstart, m = master clear
PASS 0003c26d                     <- result and CPU clocks from deadstart to terminate (hex)
```

`d` (or the centre button) master clears the CPU, restores the deadstart exchange packet that the
previous deadstart overwrote (the sequencer copies words 0-15 at power-up), and deadstarts. `m`
(or the north button) master clears. On the board the demo takes 246,381 clocks, the same count
the Verilator model of the identical design gives (`make ctl`).

| LED | Meaning |
|---|---|
| 0 | program running |
| 1 | the program reached the terminate marker (demo passed) |
| 2 | a channel instruction was issued (the demo's failure signal) |
| 3 | MMCM locked |
| 7 | heartbeat |

Memory is 256K words (2 MB) of block RAM, preloaded from `demo.hex`. To run a different program,
write a `$readmemh` image (one 64-bit word per line, deadstart exchange packet at word 0, XA = 0)
and pass it as `MEM_INIT`. Master clear keeps XA, as in the simulator, so with any other XA a
repeated deadstart would exchange with a different packet.

## The `SIM_COMPAT` parameter

`SIM_COMPAT=1` reproduces the simulator exactly, which is what the co-simulation needs.
`SIM_COMPAT=0` (used by the board build) follows the hardware where the simulator
deviates from it:

| | SIM_COMPAT=1 (simulator) | SIM_COMPAT=0 (hardware) |
|---|---|---|
| FP range error (exponent overflow) | never raised | sets mode FPS, and the FPE flag if FP interrupts are enabled |
| `0162`/`0163` vector half-precision multiply | full precision | half precision, the same as scalar `0065` |
| `0153 Vi Vj,Vj>Ak` with i == j | uses elements already overwritten | uses the original elements |

## Open-source flow (synthgui)

`make synthgui` (with `SYNTHGUI=~/synthgui` by default) copies the sources into
`projects/vc707_cray-src/` and writes `projects/vc707_cray.json`. The flow is
verilator-synthesis, nextpnr-himbaechel and Project X-Ray. The top level for it is
`board/vc707/vc707_open_top.sv`. It differs from the Vivado top only in its clocking: an
MMCME2_ADV whose output divider is `SYS_DIV` (default 20, 50 MHz). Set
`make synthgui SYS_DIV=10 CLK_HZ=100000000` for 100 MHz. To run it headless:

```
cd ~/synthgui && QT_QPA_PLATFORM=offscreen build/synthgui --project projects/vc707_cray.json --run synth,pnr,sta
```

A few constructs are written in a plainer form than they could be, for the synthesiser's sake:
reset values are spelt out rather than set in a `for` loop, and the cluster semaphores are
updated a whole word at a time.

## Implementation notes and limitations

* **Single CPU; IOPs without devices.** The IOP cluster implements everything inside the
  I/O subsystem (IOPs, buffer memory, MOS, links, the Cray channels and HIA/HOA), but the
  devices (Peripheral Expander and deadstart tape, DD-29 disks, BMX, concentrator, all but
  one console) are only a port. Booting COS needs them, served by hardware models or by
  software (the simulator's device code on a soft CPU), and more main memory than block
  RAM holds: the CPU and DMA memory ports are request/acknowledge interfaces, so a DDR
  controller can replace the block RAM. The cluster logic supports the deadlock interrupt,
  but there is only one CPU to block.
* **Size.** `make bit_iop` (Vivado 2020.1, 100 MHz, timing met with WNS +0.052 ns, WHS
  +0.057 ns): 23,092 LUTs, 9,652 flip-flops, 738 RAMB36. The Cray CPU and its 256K-word
  memory take 15,498 LUTs and 512 RAMB36. The three-IOP cluster takes 7,413 LUTs and 224
  RAMB36: about 1,800 LUTs and one RAMB18 (operand registers) per IOP CPU, 32 RAMB36 per local
  memory, and 128 RAMB36 for the 64K-word buffer memory.
* **IOP timing.** An IOP takes four clocks per instruction plus the wait for an outside
  channel. MOS transfers hold the IOP until they finish, as the simulator's do; CI/CO and
  HIA/HOA move their words behind the instruction and end with done and an interrupt. The
  IOP real-time clock counts `RTC_DIV` clocks per tick.
* **Scalar instructions are sequential; vector floating point streams.** Each scalar
  instruction, or each vector element of an integer or memory instruction, takes a few
  cycles. A floating-point vector instruction issues one element per clock into the
  pipelined units and writes results back as they emerge, so a 64-element multiply takes
  about 64 + 7 clocks. Only one vector instruction runs at a time: there is no chaining or
  overlap between functional units yet. The design matches the simulator's architectural
  behaviour, not the X-MP's timing.
* **Interrupt timing.** Like the simulator with a burst size of 0, interrupts are checked
  before every instruction. The programmable clock decrements once per slot in which
  `pci_tick` is set. The test benches set it in every slot, as the simulator does. On the
  board, `pci_tick` comes from a clock prescaler (`PCI_DIVIDE`), so ticks that arrive
  during a long vector instruction count only once.
* `0073` with k=1 and j=4 or j=7 (the simulator's host-communication extensions) is a no-op.
* Unknown opcodes are one-parcel no-ops, as in the simulator with throwing disabled.
