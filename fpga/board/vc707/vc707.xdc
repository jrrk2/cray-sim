# Xilinx VC707 (XC7VX485T-2FFG1761) pins, from the Vivado VC707 board file (rev 1.4)

# 200 MHz system clock (LVDS)
set_property PACKAGE_PIN E19 [get_ports sysclk_p]
set_property PACKAGE_PIN E18 [get_ports sysclk_n]
set_property IOSTANDARD LVDS [get_ports {sysclk_p sysclk_n}]
create_clock -period 5.000 -name sysclk [get_ports sysclk_p]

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
