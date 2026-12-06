# A 600 ps hold uncertainty: register-to-register paths fail hold, for lsta -fix-hold
create_clock -name clk -period 10 [get_ports clk]
set_clock_uncertainty -hold 0.6 [get_clocks clk]
set_input_delay 0 -clock clk [all_inputs -no_clocks]
set_output_delay 0 -clock clk [all_outputs]
set_load 0.006 [all_outputs]
