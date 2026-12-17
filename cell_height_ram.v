`timescale 1ns / 1ps

module cell_height_ram (
    input  wire               aclk,
    input  wire               aresetn,

    input  wire               clear_bram,
    input  wire               pass_mode,   // 0 = Pass 1 (Accumulate min-Z), 1 = Pass 2 (Read min-Z)
    output wire               bram_ready,

    input  wire [13:0]        addr_in,
    input  wire [6:0]         gx_in,
    input  wire [6:0]         gy_in,
    input  wire signed [15:0] z_in,
    input  wire               valid_in,
    input  wire               last_in,

    output reg  signed [15:0] z_min_out,
    output reg  signed [15:0] z_point_out,
    output reg  [6:0]         gx_out,
    output reg  [6:0]         gy_out,
    output reg                valid_out,
    output reg                last_out
);

    localparam signed [15:0] Z_MAX_INIT = 16'sd32767;
    localparam [13:0]        TOTAL_CELLS = 14'd10000;

    // Infer Dual-Port Block RAM
    (* ram_style = "block" *) reg signed [15:0] z_mem [0:9999];

    // BRAM Clear State Machine
    reg        clearing;
    reg [13:0] clear_addr;
    assign bram_ready = !clearing && !clear_bram;

    always @(posedge aclk) begin
        if (!aresetn) begin
            clearing   <= 1'b1;
            clear_addr <= 14'd0;
        end else if (clear_bram && !clearing) begin
            clearing   <= 1'b1;
            clear_addr <= 14'd0;
        end else if (clearing) begin
            if (clear_addr == TOTAL_CELLS - 14'd1) begin
                clearing   <= 1'b0;
                clear_addr <= 14'd0;
            end else begin
                clear_addr <= clear_addr + 14'd1;
            end
        end
    end

    // Stage A: Synchronous BRAM Read + Pipeline Metadata Registers
    reg signed [15:0] bram_rdata;
    reg        [13:0] addr_d1;
    reg        [6:0]  gx_d1, gy_d1;
    reg signed [15:0] z_d1;
    reg               valid_d1, last_d1;

    // RAW Hazard Bypass Registers (stores the previous cycle's write)
    reg               prev_we;
    reg        [13:0] prev_waddr;
    reg signed [15:0] prev_wdata;

    always @(posedge aclk) begin
        bram_rdata <= z_mem[addr_in];

        if (!aresetn) begin
            addr_d1  <= 14'd0;
            gx_d1    <= 7'd0;
            gy_d1    <= 7'd0;
            z_d1     <= 16'sd0;
            valid_d1 <= 1'b0;
            last_d1  <= 1'b0;
        end else begin
            addr_d1  <= addr_in;
            gx_d1    <= gx_in;
            gy_d1    <= gy_in;
            z_d1     <= z_in;
            valid_d1 <= valid_in && bram_ready;
            last_d1  <= last_in  && bram_ready;
        end
    end

    // RAW Hazard Bypass Mux: if current cell was just updated on the previous cycle, use prev_wdata
    wire signed [15:0] current_cell_z = (prev_we && (prev_waddr == addr_d1)) ? prev_wdata : bram_rdata;
    wire               is_new_min     = valid_d1 && !pass_mode && (z_d1 < current_cell_z);

    // Stage B: BRAM Write-Back & Output Register
    always @(posedge aclk) begin
        if (clearing) begin
            z_mem[clear_addr] <= Z_MAX_INIT;
        end else if (is_new_min) begin
            z_mem[addr_d1] <= z_d1;
        end

        if (!aresetn || clearing) begin
            prev_we     <= 1'b0;
            prev_waddr  <= 14'd0;
            prev_wdata  <= Z_MAX_INIT;
            z_min_out   <= Z_MAX_INIT;
            z_point_out <= 16'sd0;
            gx_out      <= 7'd0;
            gy_out      <= 7'd0;
            valid_out   <= 1'b0;
            last_out    <= 1'b0;
        end else begin
            prev_we     <= is_new_min;
            prev_waddr  <= addr_d1;
            prev_wdata  <= z_d1;

            z_min_out   <= current_cell_z;
            z_point_out <= z_d1;
            gx_out      <= gx_d1;
            gy_out      <= gy_d1;
            valid_out   <= valid_d1;
            last_out    <= last_d1;
        end
    end

endmodule