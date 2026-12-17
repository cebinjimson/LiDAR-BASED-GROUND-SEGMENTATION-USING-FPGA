`timescale 1ns / 1ps

module lidar_axi_parser (
    input  wire               aclk,
    input  wire               aresetn,

    // Slave AXI4-Stream Input
    input  wire [63:0]        s_axis_tdata,
    input  wire               s_axis_tvalid,
    output wire               s_axis_tready,
    input  wire               s_axis_tlast,

    // Unpacked Q12.4 Outputs
    output reg  signed [15:0] x_out,
    output reg  signed [15:0] y_out,
    output reg  signed [15:0] z_out,
    output reg  [15:0]        intensity_out,
    output reg                valid_out,
    output reg                last_out
);

    // Q12.4 ROI Bounds (value * 16)
    localparam signed [15:0] X_MIN = 16'sd0;     //   0.0 m
    localparam signed [15:0] X_MAX = 16'sd800;   //  50.0 m
    localparam signed [15:0] Y_MIN = -16'sd400;  // -25.0 m
    localparam signed [15:0] Y_MAX = 16'sd400;   // +25.0 m
    localparam signed [15:0] Z_MIN = -16'sd48;   //  -3.0 m
    localparam signed [15:0] Z_MAX = 16'sd32;    //  +2.0 m

    assign s_axis_tready = 1'b1;

    wire signed [15:0] x_in = s_axis_tdata[63:48];
    wire signed [15:0] y_in = s_axis_tdata[47:32];
    wire signed [15:0] z_in = s_axis_tdata[31:16];
    wire        [15:0] i_in = s_axis_tdata[15:0];

    wire in_roi = (x_in >= X_MIN) && (x_in <= X_MAX) &&
                  (y_in >= Y_MIN) && (y_in <= Y_MAX) &&
                  (z_in >= Z_MIN) && (z_in <= Z_MAX);

    always @(posedge aclk) begin
        if (!aresetn) begin
            x_out         <= 16'sd0;
            y_out         <= 16'sd0;
            z_out         <= 16'sd0;
            intensity_out <= 16'd0;
            valid_out     <= 1'b0;
            last_out      <= 1'b0;
        end else begin
            x_out         <= x_in;
            y_out         <= y_in;
            z_out         <= z_in;
            intensity_out <= i_in;
            valid_out     <= s_axis_tvalid && s_axis_tready && in_roi;
            last_out      <= s_axis_tvalid && s_axis_tready && s_axis_tlast;
        end
    end

endmodule