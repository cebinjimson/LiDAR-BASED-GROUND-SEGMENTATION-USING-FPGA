`timescale 1ns / 1ps

module tb_ground_seg;

    localparam integer NUM_POINTS = 56658;
    localparam real    CLK_PERIOD = 10.0; // 100 MHz

    reg         aclk;
    reg         aresetn;
    reg         pass_mode;
    reg         clear_bram;
    wire        bram_ready;

    reg  [63:0] s_axis_tdata;
    reg         s_axis_tvalid;
    wire        s_axis_tready;
    reg         s_axis_tlast;

    wire [31:0] m_axis_tdata;
    wire        m_axis_tvalid;
    reg         m_axis_tready;
    wire        m_axis_tlast;

    reg [63:0] input_mem    [0:NUM_POINTS-1];
    reg [31:0] expected_mem [0:NUM_POINTS-1];

    integer i;
    integer out_idx;
    integer error_count;
    integer ground_count;

    // Instantiate Top-Level DUT
    ground_seg_top dut (
        .aclk          (aclk),
        .aresetn       (aresetn),
        .pass_mode     (pass_mode),
        .clear_bram    (clear_bram),
        .bram_ready    (bram_ready),
        .s_axis_tdata  (s_axis_tdata),
        .s_axis_tvalid (s_axis_tvalid),
        .s_axis_tready (s_axis_tready),
        .s_axis_tlast  (s_axis_tlast),
        .m_axis_tdata  (m_axis_tdata),
        .m_axis_tvalid (m_axis_tvalid),
        .m_axis_tready (m_axis_tready),
        .m_axis_tlast  (m_axis_tlast)
    );

    // 100 MHz Clock Generation
    initial aclk = 1'b0;
    always #(CLK_PERIOD / 2.0) aclk = ~aclk;

    // Output Verification Monitor (runs during Pass 2)
    always @(posedge aclk) begin
        if (!aresetn) begin
            out_idx      <= 0;
            error_count  <= 0;
            ground_count <= 0;
        end else if (m_axis_tvalid && m_axis_tready) begin
            if (m_axis_tdata !== expected_mem[out_idx]) begin
                if (error_count < 20) begin
                    $display("MISMATCH at point %0d: Expected %h, Got %h",
                             out_idx, expected_mem[out_idx], m_axis_tdata);
                end
                error_count <= error_count + 1;
            end
            if (m_axis_tdata[31] == 1'b1) begin
                ground_count <= ground_count + 1;
            end
            out_idx <= out_idx + 1;
        end
    end

    // Stimulus Driver
    initial begin
        $readmemh("input_stimulus.hex", input_mem);
        $readmemh("expected_output.hex", expected_mem);

        aresetn       = 1'b0;
        pass_mode     = 1'b0;
        clear_bram    = 1'b0;
        s_axis_tdata  = 64'd0;
        s_axis_tvalid = 1'b0;
        s_axis_tlast  = 1'b0;
        m_axis_tready = 1'b1;

        repeat (10) @(posedge aclk);
        aresetn = 1'b1;

        // Wait for automatic BRAM initialization (10,000 cycles)
        wait (bram_ready == 1'b1);
        @(posedge aclk);
        $display("[%0t] BRAM initialized. Starting Pass 1 (Minimum Elevation Accumulation)...", $time);

        // -----------------------------------------------------
        // PASS 1: Stream all 56,658 points to populate min-Z BRAM
        // -----------------------------------------------------
        pass_mode = 1'b0;
        for (i = 0; i < NUM_POINTS; i = i + 1) begin
            @(posedge aclk);
            s_axis_tdata  <= input_mem[i];
            s_axis_tvalid <= 1'b1;
            s_axis_tlast  <= (i == NUM_POINTS - 1);
        end

        @(posedge aclk);
        s_axis_tvalid <= 1'b0;
        s_axis_tlast  <= 1'b0;

        // Flush pipeline (10 cycles)
        repeat (10) @(posedge aclk);
        $display("[%0t] Pass 1 complete. Starting Pass 2 (Ground Classification)...", $time);

        // -----------------------------------------------------
        // PASS 2: Stream all 56,658 points for classification
        // -----------------------------------------------------
        pass_mode = 1'b1;
        for (i = 0; i < NUM_POINTS; i = i + 1) begin
            @(posedge aclk);
            s_axis_tdata  <= input_mem[i];
            s_axis_tvalid <= 1'b1;
            s_axis_tlast  <= (i == NUM_POINTS - 1);
        end

        @(posedge aclk);
        s_axis_tvalid <= 1'b0;
        s_axis_tlast  <= 1'b0;

        // Wait for final pipeline outputs to drain
        repeat (20) @(posedge aclk);

        $display("=========================================================");
        $display("VERIFICATION SUMMARY:");
        $display("  Points Verified : %0d / %0d", out_idx, NUM_POINTS);
        $display("  Ground Points   : %0d", ground_count);
        $display("  Total Mismatches: %0d", error_count);
        if ((out_idx == NUM_POINTS) && (error_count == 0))
            $display("  STATUS          : TEST PASSED (100%% BIT-EXACT MATCH)");
        else
            $display("  STATUS          : TEST FAILED");
        $display("=========================================================");

        $finish;
    end
    initial begin
    $dumpfile("ground_seg.vcd");
    $dumpvars(1, tb_ground_seg);
end

endmodule