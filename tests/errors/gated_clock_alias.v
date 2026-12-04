// expect-error: must come straight from a top-level input (gated or derived clocks are not supported)
module m (input clk, input en, input d, output reg q);
    wire g;
    assign g = clk & en;
    always @(posedge g) q <= d;
endmodule
