// Clock and reset reach the flip-flops through wires, as Hardcaml writes them
// (assign _77 = clk;), on both edges, with an alias of an alias
module clock_alias (input clk, input rst_n, input [3:0] d, output reg [3:0] q, output reg [3:0] qn);
    wire _77, _78, _rst;
    assign _77 = clk;
    assign _78 = _77;
    assign _rst = rst_n;
    always @(posedge _78 or negedge _rst)
        if (!_rst) q <= 4'd0;
        else q <= q + d;
    always @(negedge _77) qn <= q ^ d;
endmodule
