// A Tiny Tapeout project with three SRAM memories of different shapes, for the tile flow with
// macros: 256 x 8, 256 x 16 and 512 x 32, each written and read through one address with a
// registered read, so synthesis maps them to RM_IHPSG13_1P_256x8_c3, _256x16_c2 and _512x32_c2.
//   uio_in[7:6]  0: shift ui_in into the address, 1: shift ui_in into the write data, else hold
//   uio_in[5]    write (else read) the memory chosen by uio_in[4:3] (0: 8-bit, 1: 16-bit, 2: 32-bit)
//   uio_in[2:0]  which byte of {q32, q16, q8} appears on uo_out
module tt_um_fastasic_sram (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);
    reg [8:0] addr;
    reg [31:0] wdata;
    always @(posedge clk) begin
        if (!rst_n) begin
            addr <= 9'd0;
            wdata <= 32'd0;
        end else if (uio_in[7:6] == 2'd0) addr <= {addr[0], ui_in};
        else if (uio_in[7:6] == 2'd1) wdata <= {wdata[23:0], ui_in};
    end
    wire we = uio_in[5];
    wire [1:0] sel = uio_in[4:3];

    reg [7:0] m8 [0:255];
    reg [7:0] q8;
    always @(posedge clk) begin
        if (we && sel == 2'd0) m8[addr[7:0]] <= wdata[7:0];
        else if (sel == 2'd0) q8 <= m8[addr[7:0]];
    end

    reg [15:0] m16 [0:255];
    reg [15:0] q16;
    always @(posedge clk) begin
        if (we && sel == 2'd1) m16[addr[7:0]] <= wdata[15:0];
        else if (sel == 2'd1) q16 <= m16[addr[7:0]];
    end

    reg [31:0] m32 [0:511];
    reg [31:0] q32;
    always @(posedge clk) begin
        if (we && sel == 2'd2) m32[addr] <= wdata;
        else if (sel == 2'd2) q32 <= m32[addr];
    end

    reg [7:0] out;
    always @(*) begin
        case (uio_in[2:0])
            3'd0: out = q8;
            3'd1: out = q16[7:0];
            3'd2: out = q16[15:8];
            3'd3: out = q32[7:0];
            3'd4: out = q32[15:8];
            3'd5: out = q32[23:16];
            3'd6: out = q32[31:24];
            default: out = 8'd0;
        endcase
    end
    assign uo_out = out;
    assign uio_out = 8'd0;
    assign uio_oe = 8'd0;
    wire _unused = &{ena, 1'b0};
endmodule
