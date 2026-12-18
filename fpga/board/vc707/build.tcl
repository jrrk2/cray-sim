# Non-project Vivado build of the Cray X-MP for the VC707:  make bit  (from fpga/)
set here  [file normalize [file dirname [info script]]]
set rtl   [file normalize $here/../../rtl]
set out   $here/build
file mkdir $out

read_verilog -sv [list $rtl/cray_fpu_pipe.sv $rtl/cray_cpu.sv $rtl/cray_cluster.sv $rtl/cray_xmp_top.sv $here/uart.sv $here/vc707_ctl.sv $here/vc707_top.sv]
read_xdc $here/vc707.xdc

synth_design -top vc707_top -part xc7vx485tffg1761-2 -generic MEM_INIT=$here/demo.hex
report_utilization -file $out/utilization_synth.rpt
write_checkpoint -force $out/synth.dcp

opt_design
place_design
phys_opt_design
route_design
report_utilization    -file $out/utilization.rpt
report_utilization    -hierarchical -hierarchical_depth 3 -file $out/utilization_hier.rpt
report_timing_summary -max_paths 20 -file $out/timing.rpt
write_checkpoint -force $out/routed.dcp
write_bitstream  -force $out/cray_xmp_vc707.bit

set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
puts "CRAY_BUILD_DONE WNS=$wns"
