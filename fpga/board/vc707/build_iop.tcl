# Non-project Vivado build: Cray X-MP CPU + RTL IOP cluster for the VC707:  make bit_iop  (from fpga/)
set here  [file normalize [file dirname [info script]]]
set rtl   [file normalize $here/../../rtl]
set out   $here/build_iop
file mkdir $out
# from the Makefile: PicoRV32, lowRISC's SD host sources and the directory of its sd_defines.h
lassign $argv picorv32 sdhost_dir sd_incdir

read_verilog -sv [list $rtl/cray_fpu_pipe.sv $rtl/cray_cpu.sv $rtl/cray_cluster.sv $rtl/cray_xmp_top.sv \
    $rtl/iop/iop_cpu.sv $rtl/iop/iop_lmem.sv $rtl/iop/iop_mos.sv $rtl/iop/iop_craych.sv $rtl/iop/iop_hostmem.sv \
    $rtl/iop/iop_cluster.sv $rtl/iop/iop_fwdev.sv $rtl/iop/iop_console.sv $rtl/ios_ctl.sv $rtl/xmp_system.sv $here/uart.sv $here/vc707_iop_top.sv]
read_verilog $picorv32
read_verilog [list $sdhost_dir/sd_crc_7.v $sdhost_dir/sd_crc_16.v $sdhost_dir/sd_cmd_serial_host.v]
read_verilog -sv [list $sdhost_dir/sd_data_serial_host.sv $sdhost_dir/sd_top.sv $sdhost_dir/sd_periph.sv]
read_xdc $here/vc707.xdc
read_xdc $here/vc707_sd.xdc

synth_design -top vc707_iop_top -part xc7vx485tffg1761-2 -include_dirs $sd_incdir \
    -generic BUF_INIT=$out/buf.hex -generic FW_HEX=$out/ios_fw.hex
report_utilization -file $out/utilization_synth.rpt
write_checkpoint -force $out/synth.dcp

opt_design
place_design
phys_opt_design
route_design
report_utilization    -file $out/utilization.rpt
report_utilization    -hierarchical -hierarchical_depth 4 -file $out/utilization_hier.rpt
report_timing_summary -max_paths 20 -file $out/timing.rpt
write_checkpoint -force $out/routed.dcp
write_bitstream  -force $out/cray_xmp_ios_vc707.bit

set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]
puts "CRAY_IOS_BUILD_DONE WNS=$wns WHS=$whs"
