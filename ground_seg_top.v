`timescale 1ns / 1ps

module ground_seg_top (
    input  wire        aclk,
    input  wire        aresetn,

    input  wire        pass_mode,
    input  wire        clear_bram,
    output wire        bram_ready,

    // Slave AXI4-Stream Input (64-bit)
    input  wire [63:0] s_axis_tdata,
    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,
    input  wire        s_axis_tlast,

    // Master AXI4-Stream Output (32-bit)
    output wire [31:0] m_axis_tdata,
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,
    output wire        m_axis_tlast
);

    wire signed [15:0] s1_x, s1_y, s1_z;
    wire        [15:0] s1_intensity;
    wire               s1_valid, s1_last;

    wire        [6:0]  s2_gx, s2_gy;
    wire        [13:0] s2_addr;
    wire signed [15:0] s2_z;
    wire               s2_valid, s2_last;

    wire signed [15:0] s3_z_min;
    wire signed [15:0] s3_z_point;
    wire        [6:0]  s3_gx, s3_gy;
    wire               s3_valid, s3_last;

    lidar_axi_parser u_parser (
        .aclk          (aclk),
        .aresetn       (aresetn),
        .s_axis_tdata  (s_axis_tdata),
        .s_axis_tvalid (s_axis_tvalid && bram_ready),
        .s_axis_tready (s_axis_tready),
        .s_axis_tlast  (s_axis_tlast),
        .x_out         (s1_x),
        .y_out         (s1_y),
        .z_out         (s1_z),
        .intensity_out (s1_intensity),
        .valid_out     (s1_valid),
        .last_out      (s1_last)
    );

    grid_indexer u_indexer (
        .aclk      (aclk),
        .aresetn   (aresetn),
        .x_in      (s1_x),
        .y_in      (s1_y),
        .z_in      (s1_z),
        .valid_in  (s1_valid),
        .last_in   (s1_last),
        .gx_out    (s2_gx),
        .gy_out    (s2_gy),
        .bram_addr (s2_addr),
        .z_out     (s2_z),
        .valid_out (s2_valid),
        .last_out  (s2_last)
    );

    cell_height_ram u_ram (
        .aclk        (aclk),
        .aresetn     (aresetn),
        .clear_bram  (clear_bram),
        .pass_mode   (pass_mode),
        .bram_ready  (bram_ready),
        .addr_in     (s2_addr),
        .gx_in       (s2_gx),
        .gy_in       (s2_gy),
        .z_in        (s2_z),
        .valid_in    (s2_valid),
        .last_in     (s2_last),
        .z_min_out   (s3_z_min),
        .z_point_out (s3_z_point),
        .gx_out      (s3_gx),
        .gy_out      (s3_gy),
        .valid_out   (s3_valid),
        .last_out    (s3_last)
    );

    ground_classifier u_classifier (
        .aclk          (aclk),
        .aresetn       (aresetn),
        .pass_mode     (pass_mode),
        .z_point_in    (s3_z_point),
        .z_min_in      (s3_z_min),
        .gx_in         (s3_gx),
        .gy_in         (s3_gy),
        .valid_in      (s3_valid),
        .last_in       (s3_last),
        .m_axis_tdata  (m_axis_tdata),
        .m_axis_tvalid (m_axis_tvalid),
        .m_axis_tready (m_axis_tready),
        .m_axis_tlast  (m_axis_tlast)
    );

endmodule