// String literals, wide (over 64-bit) parameters, and indexed part selects with a variable base
// (every window stays inside its vector: bits outside read X in Verilog)
module strings_windows (input [3:0] idx, input [2:0] sh, input [15:0] v,
                        output [7:0] ch, output [7:0] key_byte, output [3:0] win_up, output [3:0] win_down,
                        output [7:0] asc);
    localparam [8*11-1:0] WORD = "STAR BATTLE";                 // 88 bits
    localparam KEY = {8'h4d, 8'had, 8'hfb, 8'h83, 8'h13, 8'h79, 8'h1c, 8'hb5, 8'h79};   // 72 bits, no range
    reg [0:15] rev;                                              // an ascending vector

    function [7:0] text;
        input [8*11-1:0] s;
        input [3:0] k;
        text = s[8*(10-k) +: 8];
    endfunction

    assign ch = text(WORD, idx > 4'd10 ? 4'd10 : idx);
    assign key_byte = KEY[8*idx[2:0] +: 8];
    assign win_up = v[sh +: 4];
    assign win_down = v[{1'b0, sh} + 4'd3 -: 4];
    always @* rev = v;
    assign asc = rev[sh +: 8];
endmodule
