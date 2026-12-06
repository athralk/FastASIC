// expect-error: must be a 1-bit input port or a wire assigned from one
module m (input clk, input d, output reg q);
    reg c;
    always @(posedge clk) c <= ~c;
    always @(posedge c) q <= d;
endmodule
