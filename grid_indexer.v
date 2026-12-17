`timescale 1ns / 1ps

module grid_indexer (
    input  wire               aclk,
    input  wire               aresetn,

    input  wire signed [15:0] x_in,
    input  wire signed [15:0] y_in,
    input  wire signed [15:0] z_in,
    input  wire               valid_in,
    input  wire               last_in,

    output reg  [6:0]         gx_out,
    output reg  [6:0]         gy_out,
    output reg  [13:0]        bram_addr,
    output reg  signed [15:0] z_out,
    output reg                valid_out,
    output reg                last_out
);

    localparam signed [15:0] Y_OFFSET = 16'sd400; // +25.0 m in Q12.4

    wire signed [15:0] x_rel = x_in;
    wire signed [15:0] y_rel = y_in + Y_OFFSET;

    wire signed [15:0] gx_raw = x_rel >>> 3;
    wire signed [15:0] gy_raw = y_rel >>> 3;

    wire [6:0] gx_clamped = (gx_raw < 16'sd0)  ? 7'd0  :
                            (gx_raw > 16'sd99) ? 7'd99 : gx_raw[6:0];

    wire [6:0] gy_clamped = (gy_raw < 16'sd0)  ? 7'd0  :
                            (gy_raw > 16'sd99) ? 7'd99 : gy_raw[6:0];

    // Linear address = gx * 100 + gy (64 + 32 + 4 = 100)
    wire [13:0] addr_calc = ({7'd0, gx_clamped} << 6) +
                            ({7'd0, gx_clamped} << 5) +
                            ({7'd0, gx_clamped} << 2) +
                            {7'd0, gy_clamped};

    always @(posedge aclk) begin
        if (!aresetn) begin
            gx_out    <= 7'd0;
            gy_out    <= 7'd0;
            bram_addr <= 14'd0;
            z_out     <= 16'sd0;
            valid_out <= 1'b0;
            last_out  <= 1'b0;
        end else begin
            gx_out    <= gx_clamped;
            gy_out    <= gy_clamped;
            bram_addr <= addr_calc;
            z_out     <= z_in;
            valid_out <= valid_in;
            last_out  <= last_in;
        end
    end

endmodule