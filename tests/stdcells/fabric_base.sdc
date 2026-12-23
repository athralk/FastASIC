# 200 MHz, no exceptions: the mux chain fails
create_clock -name clk -period 5 [get_ports clk]
set_input_delay 0.5 -clock clk [all_inputs -no_clocks]
set_output_delay 0.5 -clock clk [all_outputs]
