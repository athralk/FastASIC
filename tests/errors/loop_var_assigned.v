// expect-error: for-loop variable 'i' cannot be assigned inside its loop
module m (input [3:0] a, output reg y);
    integer i;
    always @* begin
        y = 1'b0;
        for (i = 0; i < 4; i = i + 1) begin y = y ^ a[i]; i = i + 1; end
    end
endmodule
