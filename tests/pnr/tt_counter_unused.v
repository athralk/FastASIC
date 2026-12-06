// The Tiny Tapeout counter with an unused input (ena) and outputs tied to a constant (uio_oe):
// LVS must drop the unused pin and name tie-cell nets after their output pins
module tt_um_fastasic_counter_unused (
    input  wire [7:0] ui_in,    // ui_in[0] load, ui_in[1] count down, ui_in[7:2] load value
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);
    wire _clk, _rst_n;
    assign _clk = clk;
    assign _rst_n = rst_n;
    reg [15:0] count;
    always @(posedge _clk or negedge _rst_n) begin
        if (!_rst_n) count <= 16'd0;
        else if (ui_in[0]) count <= {uio_in, ui_in[7:2], 2'b00};
        else if (ui_in[1]) count <= count - 16'd1;
        else count <= count + 16'd1;
    end
    assign uo_out = count[7:0];
    assign uio_out = count[15:8];
    assign uio_oe = 8'hff;
endmodule
