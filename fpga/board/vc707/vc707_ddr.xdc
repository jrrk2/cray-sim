# VC707 pins for vc707_ddr_top: as vc707.xdc, less the 200 MHz clock, which the MIG's own constraints
# (xlnx_mig_7_ddr3.xdc, read with its IP) place and clock, as they do the DDR3 pins
# CPU_RESET push button (active high)
set_property PACKAGE_PIN AV40 [get_ports cpu_reset]
set_property IOSTANDARD LVCMOS18 [get_ports cpu_reset]
set_false_path -from [get_ports cpu_reset]

# GPIO push buttons: C = deadstart, N = master clear (active high)
set_property PACKAGE_PIN AV39 [get_ports btn_c]
set_property PACKAGE_PIN AR40 [get_ports btn_n]
set_property IOSTANDARD LVCMOS18 [get_ports {btn_c btn_n}]
set_false_path -from [get_ports {btn_c btn_n}]

# USB-UART (CP2103): FPGA transmit and receive
set_property PACKAGE_PIN AU36 [get_ports uart_tx]
set_property PACKAGE_PIN AU33 [get_ports uart_rx]
set_property IOSTANDARD LVCMOS18 [get_ports {uart_tx uart_rx}]
set_false_path -to [get_ports uart_tx]
set_false_path -from [get_ports uart_rx]

# GPIO LEDs
set_property PACKAGE_PIN AM39 [get_ports {led[0]}]
set_property PACKAGE_PIN AN39 [get_ports {led[1]}]
set_property PACKAGE_PIN AR37 [get_ports {led[2]}]
set_property PACKAGE_PIN AT37 [get_ports {led[3]}]
set_property PACKAGE_PIN AR35 [get_ports {led[4]}]
set_property PACKAGE_PIN AP41 [get_ports {led[5]}]
set_property PACKAGE_PIN AP42 [get_ports {led[6]}]
set_property PACKAGE_PIN AU39 [get_ports {led[7]}]
set_property IOSTANDARD LVCMOS18 [get_ports {led[*]}]
set_false_path -to [get_ports {led[*]}]

set_property CFGBVS GND [current_design]
set_property CONFIG_VOLTAGE 1.8 [current_design]
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]

# the bridge's crossings between the system clock (100 MHz, from ui_clk) and the MIG's ui_clk:
# toggles through two ASYNC_REG flops, data held steady a handshake ahead of them
set clk_sys [get_clocks -of_objects [get_pins u_mmcm/CLKOUT0]]
set clk_ui  [get_clocks -of_objects [get_pins u_ddr/ui_clk]]
set_max_delay -datapath_only -from $clk_sys -to $clk_ui  5.0
set_max_delay -datapath_only -from $clk_ui  -to $clk_sys 5.0

# Do not hold the start-up sequence for the DCI impedance match (the MIG's pins use DCI): on this
# board it never reports a match and the FPGA would stay unconfigured, DONE low (cva6's vc707.xdc)
set_property BITSTREAM.STARTUP.MATCH_CYCLE NoWait [current_design]
