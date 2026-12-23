# LibreLane's base.sdc with the IHP sg13cmos5l defaults, as the Tiny Tapeout GDS action uses it (60 MHz)
set period 16.667
create_clock -name clk -period $period [get_ports clk]
set_propagated_clock [get_clocks clk]
set_clock_uncertainty 0.25 [get_clocks clk]
set_clock_transition 0.15 [get_clocks clk]
set_input_delay [expr $period * 0.20] -clock clk [all_inputs -no_clocks]
set_output_delay [expr $period * 0.20] -clock clk [all_outputs]
set_load 0.006 [all_outputs]
set_driving_cell -lib_cell sg13cmos5l_buf_4 -pin X [all_inputs -no_clocks]
set_timing_derate -early 0.95
set_timing_derate -late 1.05
