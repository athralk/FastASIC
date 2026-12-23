# 200 MHz with the fabric's internal paths excluded
create_clock -name clk -period 5 [get_ports clk]
set_input_delay 0.5 -clock clk [all_inputs -no_clocks]
set_output_delay 0.5 -clock clk [all_outputs]
set_false_path -through [get_pins fab_mux4_1_*/X]
set_false_path -through [get_pins fab_mux2_1_*/X]
set_disable_timing [get_cells fab_cfg_*]     ;# configuration latches are static while running
