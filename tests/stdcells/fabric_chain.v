// A feed-forward chain of 24 kept mux4 cells (an eFPGA's routing) between two registers, with
// configuration latches on the selects, and an ordinary register-to-register path next to it.
// Without timing exceptions the chain fails at 5 ns; with them only the ordinary path is timed.
module fabric_chain (input clk, input [7:0] cfg_d, input cfg_we, input din, input [3:0] a, output dout, output [3:0] b);
    reg r_in, r_out;
    reg [3:0] ra, rb;
    reg [7:0] cfg_q;
    reg we_q;
    always @(posedge clk) begin cfg_q <= cfg_d; we_q <= cfg_we; r_in <= din; ra <= a; end
    wire s0, s1;
    sg13cmos5l_dlhq_1 fab_cfg_0_0 (.D(cfg_q[0]), .GATE(we_q), .Q(s0));
    sg13cmos5l_dlhq_1 fab_cfg_0_1 (.D(cfg_q[1]), .GATE(we_q), .Q(s1));
    wire [24:0] w;
    assign w[0] = r_in;
    sg13cmos5l_mux4_1 fab_mux4_1_0 (.A0(w[0]), .A1(cfg_q[2]), .A2(w[0]), .A3(cfg_q[5]), .S0(s0), .S1(s1), .X(w[1]));
    sg13cmos5l_mux4_1 fab_mux4_1_1 (.A0(w[1]), .A1(cfg_q[3]), .A2(w[1]), .A3(cfg_q[6]), .S0(s0), .S1(s1), .X(w[2]));
    sg13cmos5l_mux4_1 fab_mux4_1_2 (.A0(w[2]), .A1(cfg_q[4]), .A2(w[2]), .A3(cfg_q[7]), .S0(s0), .S1(s1), .X(w[3]));
    sg13cmos5l_mux4_1 fab_mux4_1_3 (.A0(w[3]), .A1(cfg_q[5]), .A2(w[3]), .A3(cfg_q[0]), .S0(s0), .S1(s1), .X(w[4]));
    sg13cmos5l_mux4_1 fab_mux4_1_4 (.A0(w[4]), .A1(cfg_q[6]), .A2(w[4]), .A3(cfg_q[1]), .S0(s0), .S1(s1), .X(w[5]));
    sg13cmos5l_mux4_1 fab_mux4_1_5 (.A0(w[5]), .A1(cfg_q[7]), .A2(w[5]), .A3(cfg_q[2]), .S0(s0), .S1(s1), .X(w[6]));
    sg13cmos5l_mux4_1 fab_mux4_1_6 (.A0(w[6]), .A1(cfg_q[0]), .A2(w[6]), .A3(cfg_q[3]), .S0(s0), .S1(s1), .X(w[7]));
    sg13cmos5l_mux4_1 fab_mux4_1_7 (.A0(w[7]), .A1(cfg_q[1]), .A2(w[7]), .A3(cfg_q[4]), .S0(s0), .S1(s1), .X(w[8]));
    sg13cmos5l_mux4_1 fab_mux4_1_8 (.A0(w[8]), .A1(cfg_q[2]), .A2(w[8]), .A3(cfg_q[5]), .S0(s0), .S1(s1), .X(w[9]));
    sg13cmos5l_mux4_1 fab_mux4_1_9 (.A0(w[9]), .A1(cfg_q[3]), .A2(w[9]), .A3(cfg_q[6]), .S0(s0), .S1(s1), .X(w[10]));
    sg13cmos5l_mux4_1 fab_mux4_1_10 (.A0(w[10]), .A1(cfg_q[4]), .A2(w[10]), .A3(cfg_q[7]), .S0(s0), .S1(s1), .X(w[11]));
    sg13cmos5l_mux4_1 fab_mux4_1_11 (.A0(w[11]), .A1(cfg_q[5]), .A2(w[11]), .A3(cfg_q[0]), .S0(s0), .S1(s1), .X(w[12]));
    sg13cmos5l_mux4_1 fab_mux4_1_12 (.A0(w[12]), .A1(cfg_q[6]), .A2(w[12]), .A3(cfg_q[1]), .S0(s0), .S1(s1), .X(w[13]));
    sg13cmos5l_mux4_1 fab_mux4_1_13 (.A0(w[13]), .A1(cfg_q[7]), .A2(w[13]), .A3(cfg_q[2]), .S0(s0), .S1(s1), .X(w[14]));
    sg13cmos5l_mux4_1 fab_mux4_1_14 (.A0(w[14]), .A1(cfg_q[0]), .A2(w[14]), .A3(cfg_q[3]), .S0(s0), .S1(s1), .X(w[15]));
    sg13cmos5l_mux4_1 fab_mux4_1_15 (.A0(w[15]), .A1(cfg_q[1]), .A2(w[15]), .A3(cfg_q[4]), .S0(s0), .S1(s1), .X(w[16]));
    sg13cmos5l_mux4_1 fab_mux4_1_16 (.A0(w[16]), .A1(cfg_q[2]), .A2(w[16]), .A3(cfg_q[5]), .S0(s0), .S1(s1), .X(w[17]));
    sg13cmos5l_mux4_1 fab_mux4_1_17 (.A0(w[17]), .A1(cfg_q[3]), .A2(w[17]), .A3(cfg_q[6]), .S0(s0), .S1(s1), .X(w[18]));
    sg13cmos5l_mux4_1 fab_mux4_1_18 (.A0(w[18]), .A1(cfg_q[4]), .A2(w[18]), .A3(cfg_q[7]), .S0(s0), .S1(s1), .X(w[19]));
    sg13cmos5l_mux4_1 fab_mux4_1_19 (.A0(w[19]), .A1(cfg_q[5]), .A2(w[19]), .A3(cfg_q[0]), .S0(s0), .S1(s1), .X(w[20]));
    sg13cmos5l_mux4_1 fab_mux4_1_20 (.A0(w[20]), .A1(cfg_q[6]), .A2(w[20]), .A3(cfg_q[1]), .S0(s0), .S1(s1), .X(w[21]));
    sg13cmos5l_mux4_1 fab_mux4_1_21 (.A0(w[21]), .A1(cfg_q[7]), .A2(w[21]), .A3(cfg_q[2]), .S0(s0), .S1(s1), .X(w[22]));
    sg13cmos5l_mux4_1 fab_mux4_1_22 (.A0(w[22]), .A1(cfg_q[0]), .A2(w[22]), .A3(cfg_q[3]), .S0(s0), .S1(s1), .X(w[23]));
    sg13cmos5l_mux4_1 fab_mux4_1_23 (.A0(w[23]), .A1(cfg_q[1]), .A2(w[23]), .A3(cfg_q[4]), .S0(s0), .S1(s1), .X(w[24]));
    always @(posedge clk) begin r_out <= w[24]; rb <= ra + 4'd3; end
    assign dout = r_out;
    assign b = rb;
endmodule
