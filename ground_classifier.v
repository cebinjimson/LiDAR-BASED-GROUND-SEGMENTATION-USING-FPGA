`timescale 1ns / 1ps

module ground_classifier (
    input  wire               aclk,
    input  wire               aresetn,
    input  wire               pass_mode,

    input  wire signed [15:0] z_point_in,
    input  wire signed [15:0] z_min_in,
    input  wire [6:0]         gx_in,
    input  wire [6:0]         gy_in,
    input  wire               valid_in,
    input  wire               last_in,

    // Master AXI4-Stream Output (32-bit)
    output reg  [31:0]        m_axis_tdata,
    output reg                m_axis_tvalid,
    input  wire               m_axis_tready,
    output reg                m_axis_tlast
);

    localparam signed [16:0] T_GROUND_FX = 17'sd3; // 0.20 m * 16 = 3.2 -> 3

    // 17-bit signed subtraction prevents overflow
    wire signed [16:0] delta_z   = {z_point_in[15], z_point_in} - {z_min_in[15], z_min_in};
    wire               is_ground = (delta_z <= T_GROUND_FX);

    always @(posedge aclk) begin
        if (!aresetn) begin
            m_axis_tdata  <= 32'd0;
            m_axis_tvalid <= 1'b0;
            m_axis_tlast  <= 1'b0;
        end else begin
            if (valid_in && pass_mode) begin
                // Format: [31] ground_flag | [30:24] gx | [23:17] gy | [16:1] 0 | [0] valid=1
                m_axis_tdata  <= {is_ground, gx_in, gy_in, 16'd0, 1'b1};
                m_axis_tvalid <= 1'b1;
                m_axis_tlast  <= last_in;
            end else begin
                m_axis_tdata  <= 32'd0;
                m_axis_tvalid <= 1'b0;
                m_axis_tlast  <= 1'b0;
            end
        end
    end

endmodule