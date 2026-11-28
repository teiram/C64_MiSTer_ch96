`timescale 1ns/1ps

// No-stall contract regression. The C64 phase machine has no memory wait input:
// sysCycle and its phase-derived enablePixel pulses must advance on every
// clk_ref edge even while a forced PSRAM read is in flight. Base RAM must answer
// from BRAM at the fixed phase; non-base prefetches must already be installed
// when the matching ce asserts. Reduced calibration settings keep this bounded.

`ifndef T_NS
  `define T_NS 7.8125
`endif
`define TACLK_NS 3.5
`define DFWD_NS 1.0
`define DBACK_NS 1.0
`define DSKEW_NS 0.3

module psram_pad_chain_no_stall (
    input  wire        sclk,
    input  wire        ce_n,
    input  wire [3:0]  sio_out,
    input  wire [3:0]  sio_oe,
    output wire [3:0]  sio_in
);
    reg sclk_d = 1'b0;
    reg       ce_d = 1'b1;
    reg [3:0] fwd = 4'bzzzz;
    reg [3:0] back = 4'b0;
    tri [3:0] sio_dev;

    always @(sclk)              sclk_d <= #(`DFWD_NS) sclk;
    always @(ce_n)              ce_d   <= #(`DFWD_NS + `DSKEW_NS) ce_n;
    always @(sio_out or sio_oe) fwd    <= #(`DFWD_NS + `DSKEW_NS)
                                          ((sio_oe != 4'h0) ? sio_out : 4'bzzzz);
    assign sio_dev = fwd;
    always @(sio_dev) back <= #(`DBACK_NS) sio_dev;
    assign sio_in = back;

    aps6404l_model #(
        .DEPTH(1 << 23),
        .TACLK_NS(`TACLK_NS),
        .TOH_NS(0.0),
        .WAIT_EB(5)
    ) mem (
        .sclk(sclk_d), .ce_n(ce_d), .sio(sio_dev)
    );
endmodule

module tb_no_stall;
    reg clk = 1'b0;
    reg clk_ref = 1'b0;
    reg scanclk = 1'b0;
    always #(`T_NS/2) clk = ~clk;
    always #15.8 clk_ref = ~clk_ref;
    always #10.0 scanclk = ~scanclk;

    real phi = 1.1719;
    reg cap_r = 1'b0;
    always @(clk) cap_r <= #(phi) clk;
    wire clk_cap = cap_r;

    wire        psram_sclk, psram_ce_n;
    wire  [3:0] psram_sio_out, psram_sio_oe, psram_sio_in;
    wire        psram2_sclk, psram2_ce_n;
    wire  [3:0] psram2_sio_out, psram2_sio_oe, psram2_sio_in;

    psram_pad_chain_no_stall c1 (
        .sclk(psram_sclk), .ce_n(psram_ce_n),
        .sio_out(psram_sio_out), .sio_oe(psram_sio_oe), .sio_in(psram_sio_in)
    );
    psram_pad_chain_no_stall c2 (
        .sclk(psram2_sclk), .ce_n(psram2_ce_n),
        .sio_out(psram2_sio_out), .sio_oe(psram2_sio_oe), .sio_in(psram2_sio_in)
    );

    reg init = 1'b1;
    wire pll_phase_done = 1'b1;
    wire pll_phase_en, pll_updn;
    wire [4:0] pll_cntsel;
    wire cal_done, cal_fail, cal_busy;
    wire [63:0] cal_status;
    wire cal_ready;

    reg  [24:0] addr_r = 25'd0;
    reg  [7:0]  din_r = 8'd0;
    wire [7:0]  dout;
    reg         ce_task = 1'b0;
    reg         we_r = 1'b0;
    reg         phase_mode = 1'b0;
    reg         pref_vic_r = 1'b0, pref_vc_r = 1'b0, pref_cpu_r = 1'b0;
    reg  [24:0] pref_addr_r = 25'd0;
    wire        prefetch_hit, busy;

    // Free-running fpga64 phase counter. No stall input exists, exactly as in
    // the original SDRAM-based core. CYCLE_CPUC is 28 and CYCLE_VIC0 is 12.
    reg [4:0] pre = 5'd0;
    wire [4:0] sys = pre;
    wire pixel_en = (sys == 5'd12);
    wire ce = ce_task || (phase_mode && (sys == 5'd28));

    always @(posedge clk_ref) begin
        if (pre == 5'd31) pre <= 5'd0;
        else pre <= pre + 5'd1;
    end

    psram_sdram #(
        .S(20),
        .PWRUP_CYCLES(2000),
        .RST_CYCLES(400),
        .MID_CYCLES(20),
        .CAL_WORDS(4),
        .CAL_PASSES(1)
    ) dut (
        .PSRAM_SCLK(psram_sclk), .PSRAM_CE_N(psram_ce_n),
        .PSRAM_SIO_OUT(psram_sio_out), .PSRAM_SIO_OE(psram_sio_oe),
        .PSRAM_SIO_IN(psram_sio_in),
        .PSRAM2_SCLK(psram2_sclk), .PSRAM2_CE_N(psram2_ce_n),
        .PSRAM2_SIO_OUT(psram2_sio_out), .PSRAM2_SIO_OE(psram2_sio_oe),
        .PSRAM2_SIO_IN(psram2_sio_in),
        .init(init), .clk(clk), .clk_ref(clk_ref), .clk_cap(clk_cap),
        .scanclk(scanclk), .pll_phase_done(pll_phase_done),
        .pll_phase_en(pll_phase_en), .pll_updn(pll_updn),
        .pll_cntsel(pll_cntsel),
        .cal_done(cal_done), .cal_fail(cal_fail), .cal_busy(cal_busy),
        .cal_status(cal_status), .cal_ready(cal_ready),
        .addr(addr_r), .din(din_r), .dout(dout),
        .ce(ce), .we(we_r), .refresh(1'b0),
        .pref_vic(pref_vic_r), .pref_vc(pref_vc_r), .pref_cpu(pref_cpu_r),
        .pref_addr(pref_addr_r),
        .prefetch_hit(prefetch_hit), .busy(busy)
    );

    integer errors = 0;
    integer tracked_cycles = 0;
    integer busy_cycles = 0;
    integer pixel_pulses = 0;
    integer pixel_errors = 0;
    integer phase_errors = 0;
    integer last_pixel_at = -1;
    reg     tracking = 1'b0;
    reg [4:0] last_pre = 5'd0;
    reg [4:0] expected_pre;

    always @(posedge clk_ref) begin
        if (tracking) begin
            tracked_cycles = tracked_cycles + 1;
            expected_pre = (last_pre == 5'd31) ? 5'd0 : (last_pre + 5'd1);
            if (pre !== expected_pre) begin
                $display("FAIL @%0t: phase froze/repeated at %0d (expected %0d)",
                         $time, pre, expected_pre);
                phase_errors = phase_errors + 1;
            end
            if (busy) busy_cycles = busy_cycles + 1;
            if (pixel_en) begin
                pixel_pulses = pixel_pulses + 1;
                if (last_pixel_at >= 0 && (tracked_cycles - last_pixel_at) != 32) begin
                    $display("FAIL @%0t: pixel pulse spacing %0d cycles",
                             $time, tracked_cycles - last_pixel_at);
                    pixel_errors = pixel_errors + 1;
                end
                last_pixel_at = tracked_cycles;
            end
        end
        last_pre <= pre;
    end

    task automatic check(input cond, input string tag);
        begin
            if (!cond) begin
                $display("FAIL @%0t: %0s", $time, tag);
                errors = errors + 1;
            end else begin
                $display("PASS @%0t: %0s", $time, tag);
            end
        end
    endtask

    task automatic host_write(input [24:0] a, input [7:0] d);
        begin
            @(posedge clk_ref);
            addr_r = a; din_r = d; we_r = 1'b1; ce_task = 1'b1;
            @(posedge clk_ref);
            ce_task = 1'b0; we_r = 1'b0;
            if (a[24:16] != 9'd0) begin
                wait (busy === 1'b1);
                wait (busy === 1'b0);
            end
            repeat (3) @(posedge clk_ref);
        end
    endtask

    task automatic phase_read(input [24:0] a, input [7:0] expected,
                              input fixed_phase, input base_read,
                              input string tag);
        reg [7:0] got;
        reg       old_tgl;
        begin
            old_tgl = dut.res_f_tgl;
            wait (sys == 5'd27);
            addr_r = a; din_r = 8'd0; we_r = 1'b0; phase_mode = 1'b1;
            @(posedge clk_ref); // enter CYCLE_CPUC; ce is high after this edge
            #1;
            @(posedge clk_ref); // bridge sees the ce edge and updates dout
            #1;
            phase_mode = 1'b0;
            if (fixed_phase) begin
                if (base_read) begin
                    @(posedge clk_ref); // BRAM synchronous result installs
                    #1;
                end
                got = dout;
                check(got === expected, tag);
            end
            if (!fixed_phase) begin
                wait (busy === 1'b1);
                wait (busy === 1'b0);
                wait (dut.res_f_tgl !== old_tgl);
                repeat (4) @(posedge clk_ref);
                got = dout;
                check(got === expected, tag);
            end
        end
    endtask

    initial begin
        #2000;
        @(posedge clk);
        init = 1'b0;
        wait (cal_ready);
        check(cal_fail === 1'b0, "PSRAM calibration completed");
        repeat (4) @(posedge clk_ref);
        last_pre = pre;
        tracking = 1'b1;

        // Forced non-base read: PSRAM is busy, but CYCLE_CPUC must not stretch.
        host_write(25'h010030, 8'hA7);
        phase_read(25'h010030, 8'hA7, 1'b0, 1'b0,
                   "forced non-base read posted without holding sysCycle");
        check(busy_cycles > 0, "forced PSRAM path was exercised");

        // Base read: one-edge BRAM delivery at the fixed ce sample phase.
        host_write(25'h000123, 8'h5A);
        phase_read(25'h000123, 8'h5A, 1'b1, 1'b1,
                   "BRAM base read delivered at fixed phase");

        // Non-base prefetch: slot must be installed before the CPUC read.
        host_write(25'h010031, 8'h6E);
        @(posedge clk_ref);
        pref_addr_r = 25'h010031;
        pref_vic_r = 1'b1;
        @(posedge clk_ref);
        @(posedge clk_ref);
        pref_vic_r = 1'b0;
        repeat (3) @(posedge clk_ref);
        phase_read(25'h010031, 8'h6E, 1'b1, 1'b0,
                   "non-base prefetch hit with no forced read");

        repeat (64) @(posedge clk_ref);
        check(phase_errors == 0, "sysCycle advanced every clk_ref edge");
        check(pixel_errors == 0, "enablePixel pulses stayed 32 cycles apart");
        check(pixel_pulses >= 2, "enablePixel pulses observed");
        $display("RESULT: %0d errors, %0d phase errors, %0d pixel errors, %0d busy cycles",
                 errors, phase_errors, pixel_errors, busy_cycles);
        if (errors != 0 || phase_errors != 0 || pixel_errors != 0) $fatal(1);
        $finish;
    end

    initial begin
        #4000000;
        $display("FAIL: timeout");
        $fatal(1);
    end
endmodule
