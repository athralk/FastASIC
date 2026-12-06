// expect-error: integer 'i' is read outside a for loop but never assigned
module m (input [3:0] a, output y);
    integer i;
    assign y = a[i];
endmodule
