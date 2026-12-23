// Standard cells written in the RTL: four configuration latches and a mux4, kept as they are
module t (input clk, input [3:0] d, input g, input [1:0] s, output y, output q);
    wire l0, l1, l2, l3;
    sg13cmos5l_dlhq_1 c0 (.D(d[0]), .GATE(g), .Q(l0));
    sg13cmos5l_dlhq_1 c1 (.D(d[1]), .GATE(g), .Q(l1));
    sg13cmos5l_dlhq_1 c2 (.D(d[2]), .GATE(g), .Q(l2));
    sg13cmos5l_dlhq_1 c3 (.D(d[3]), .GATE(g), .Q(l3));
    sg13cmos5l_mux4_1 m (.A0(l0), .A1(l1), .A2(l2), .A3(l3), .S0(s[0]), .S1(s[1]), .X(y));
    reg r; always @(posedge clk) r <= y; assign q = r;
endmodule
