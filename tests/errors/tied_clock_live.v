// expect-error: must come straight from a top-level input (gated or derived clocks are not supported)
module flop (input clk, input d, output reg q); always @(posedge clk) q <= d; endmodule
module m (input d, output q); flop u (.clk(1'b0), .d(d), .q(q)); endmodule
