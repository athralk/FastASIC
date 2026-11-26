// T1: Metal1 row-stitch forest (torture for droute R1).
//
// Falsifies the stale assumption "every signal net needs Metal2+ and 2+ vias"
// (research/rules/physical_rules.md section 1.1). Sixteen lanes of eight
// two-input gates; every net is 2-pin cell-to-cell and shared only with the
// immediate neighbour lane, so the placer can put both ends in one row and
// droute can stitch them on intra-row M1 tracks 2..7 with zero vias
// (research/rules/physical_rules.md rule R1).
//
// Kill metric: via count (>= 20% below OpenROAD TritonRoute at DRC 0) plus
// routed wire length in um from fastpnr.log. Ablation: -no-m1-stitch.
module t1_m1_stitch (
    input  [15:0] a, b,
    output [15:0] y
);
    wire [15:0] w_and, w_xor, w_or, w_nand, w_mux, w_xor2, w_or2;

    genvar i;
    generate
        for (i = 0; i < 16; i = i + 1) begin : lane
            localparam integer L = (i + 15) % 16; // left neighbour lane
            localparam integer R = (i + 1) % 16;  // right neighbour lane
            assign w_and[i]  = a[i] & b[i];
            assign w_xor[i]  = w_and[i] ^ w_and[R]; // neighbour share, fanout 2
            assign w_or[i]   = w_xor[i] | a[L];
            assign w_nand[i] = ~(w_or[i] & b[R]);
            assign w_mux[i]  = w_nand[i] ^ w_xor[L];
            assign w_xor2[i] = w_mux[i] ^ b[i];
            assign w_or2[i]  = w_xor2[i] | w_nand[R];
            assign y[i]      = w_or2[i] ^ w_mux[L];
        end
    endgenerate
endmodule
