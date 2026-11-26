// T2: pin-access wall + M2 cross-pad coloring (torture for droute R2).
//
// Falsifies the stale assumption "two different nets may never use adjacent
// nodes of one track" (research/rules/physical_rules.md section 1.2). On M2,
// cross-pad pairs (Via1_XX/Via2_XX) on the same track sit 0.42 - 0.21 = 0.21 um
// apart (legal); only same-y adjacent-track cross pairs (0.19 < 0.21) stay
// illegal, and M3 keeps the strict rule. 248 complex gates (AOI221 + OAI221 +
// mux + second-rank AOI) pile single-access pins onto the M1 pin band
// (track 4, y = 1.68 um), forcing adjacent-node M2 via pairs that only
// cross-pad coloring certifies (research/rules/physical_rules.md rule R2).
//
// Kill metric: KLayout DRC errors + unconnected/conflict count (both must be
// 0). Ablation: -no-m2-cross.
module t2_pin_access (
    input  [79:0] a, b, c, d, e,
    input  [39:0] s,
    output [79:0] y_aoi, y_oai,
    output [39:0] y_mux,
    output [47:0] y2
);
    genvar i;
    generate
        // 80x AOI221: maps to sg13cmos5l_a221oi_1 (Y = ~((A1&A2)|(B1&B2)|C1))
        for (i = 0; i < 80; i = i + 1) begin : aoi_wall
            assign y_aoi[i] = ~((a[i] & b[i]) | (c[i] & d[i]) | e[i]);
        end
        // 80x OAI221: Y = ~(((A|B)&(C|D))|E)
        for (i = 0; i < 80; i = i + 1) begin : oai_wall
            assign y_oai[i] = ~(((a[i] | b[i]) & (c[i] | d[i])) | e[i]);
        end
        // 40x mux over neighbouring AOI/OAI outputs (mux4 cells)
        for (i = 0; i < 40; i = i + 1) begin : mux_wall
            assign y_mux[i] = s[i] ? (y_aoi[2*i] ^ y_oai[2*i])
                                   : (y_aoi[2*i+1] ^ y_oai[2*i+1]);
        end
        // 48x second-rank AOI221: dense local fanout back into the wall
        for (i = 0; i < 48; i = i + 1) begin : aoi_rank2
            assign y2[i] = ~((y_aoi[i] & y_oai[i+32]) | (y_mux[i % 40] & e[i]) | a[i]);
        end
    endgenerate
endmodule
