// A clocked block with a blocking temporary inside a branch, a register the asynchronous
// reset leaves alone (it keeps its value during reset), and a pipeline register that a
// parameter bypasses, with its clock tied off
module branch_stage #(parameter PIPE = 0) (input clk, input [7:0] d, output [7:0] q);
    reg [7:0] r;
    always @(posedge clk) r <= d;
    assign q = PIPE ? r : d;
endmodule

module branch_temps (input clk, input rst, input go, input [7:0] a, b,
                     output reg [7:0] y, output reg [7:0] hold, output [7:0] z);
    reg [7:0] t;
    always @(posedge clk or posedge rst) begin
        if (rst) y <= 8'd0;            // hold is not reset
        else if (go) begin
            t = a + b;
            y <= t ^ a;
            hold <= t;
        end
    end
    branch_stage #(.PIPE(0)) s (.clk(1'b0), .d(a ^ b), .q(z));
endmodule
