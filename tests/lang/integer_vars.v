// Integers as variables, selects of loop variables and parameters, and blocking temporaries
// assigned and read inside if / case branches
module integer_vars (input [15:0] x, input [2:0] sel,
                     output reg [4:0] lz, output reg [5:0] top_pos, output reg [15:0] y,
                     output reg [4:0] last_n, output [3:0] pnib);
    localparam [7:0] P = 8'hA5;

    // leading zeros, with a bit select of the loop variable
    function [4:0] clz16;
        input [15:0] v;
        integer k;
        begin
            clz16 = 5'd16;
            for (k = 0; k < 16; k = k + 1) if (v[k]) clz16 = 5'd15 - k[4:0];
        end
    endfunction

    // position of the highest set bit, kept in an integer variable (it depends on the data)
    function [5:0] top_bit;
        input [15:0] v;
        integer p, i;
        begin
            p = -1;
            for (i = 0; i < 16; i = i + 1) if (v[i]) p = i;
            top_bit = (p < 0) ? 6'd63 : p[5:0];
        end
    endfunction

    integer n;
    reg [15:0] t;
    always @* begin
        lz = clz16(x);
        top_pos = top_bit(x);
        if (sel[0]) begin
            t = x + 16'd3;
            y = t ^ {t[7:0], t[15:8]};
        end else begin
            case (sel[2:1])
                2'd0: begin t = ~x; y = t + 16'd1; end
                2'd1: begin t = x << 2; y = t | x; end
                default: begin t = x; y = t; end
            endcase
        end
        n = 0;
        for (n = 0; n < 7; n = n + 2) ;   // n keeps its last value (8) after the loop
        last_n = n[4:0];
    end

    assign pnib = P[7:4] ^ x[3:0];
endmodule
