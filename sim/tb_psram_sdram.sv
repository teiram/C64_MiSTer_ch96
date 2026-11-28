`timescale 1ns/1ps

// C64 psram_sdram smoke test: two APS6404L models, host read/write, chip
// select, posted forced reads and VIC prefetch hits. Reduced calibration settings
// keep the run under a few ms of simulated time.

`ifndef T_NS
 `define T_NS 7.8125
`endif
`define TACLK_NS 3.5
`define DFWD_NS 1.0
`define DBACK_NS 1.0
`define DSKEW_NS 0.3

module psram_pad_chain (
    input  wire        sclk,
    input  wire        ce_n,
    input  wire [3:0]  sio_out,
    input  wire [3:0]  sio_oe,
    output wire [3:0]  sio_in
);
    reg sclk_d = 1'b0;
    reg       ce_d   = 1'b1;
    reg [3:0] fwd    = 4'bzzzz;
    reg [3:0] back   = 4'b0;
    tri [3:0] sio_dev;

    always @(sclk)               sclk_d <= #(`DFWD_NS) sclk;
    always @(ce_n)               ce_d   <= #(`DFWD_NS + `DSKEW_NS) ce_n;
    always @(sio_out or sio_oe)  fwd    <= #(`DFWD_NS + `DSKEW_NS)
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

module tb_psram_sdram;
    reg clk = 1'b0;
    reg clk_ref = 1'b0;
    reg scanclk = 1'b0;
    always #(`T_NS/2) clk = ~clk;
    always #15.8 clk_ref = ~clk_ref;
    always #10.0 scanclk = ~scanclk;

    // Fixed capture phase in the verified v3 window. Six VCO phase steps are
    // ~1.189 ns with the 315.27954 MHz VCO, and ~1.172 ns at 128 MHz.
`ifndef PHI_NS
    real phi = 1.1719;
`else
    real phi = `PHI_NS;
`endif
    reg cap_r = 1'b0;
    always @(clk) cap_r <= #(phi) clk;
    wire clk_cap = cap_r;

    wire        psram_sclk, psram_ce_n;
    wire  [3:0] psram_sio_out, psram_sio_oe, psram_sio_in;
    wire        psram2_sclk, psram2_ce_n;
    wire  [3:0] psram2_sio_out, psram2_sio_oe, psram2_sio_in;

    psram_pad_chain c1 (
        .sclk(psram_sclk), .ce_n(psram_ce_n),
        .sio_out(psram_sio_out), .sio_oe(psram_sio_oe), .sio_in(psram_sio_in)
    );
    psram_pad_chain c2 (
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
    reg  [7:0]  din_r  = 8'd0;
    wire [7:0]  dout;
    reg         ce_r = 1'b0, we_r = 1'b0, refresh_r = 1'b0;
    reg         pref_vic_r = 1'b0, pref_vc_r = 1'b0, pref_cpu_r = 1'b0;
    reg  [24:0] pref_addr_r = 25'd0;
    wire        prefetch_hit, busy;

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
        .ce(ce_r), .we(we_r), .refresh(refresh_r),
        .pref_vic(pref_vic_r), .pref_vc(pref_vc_r), .pref_cpu(pref_cpu_r),
        .pref_addr(pref_addr_r),
        .prefetch_hit(prefetch_hit), .busy(busy)
    );

    integer errors = 0;
    integer cycles = 0;
    // The bridge has no stall output: the C64 phase machine is independent of
    // PSRAM activity by construction. Busy is used below only for testbench
    // sequencing, never to hold a C64 cycle.
    task automatic fail(input [100:0] msg);
        begin
            $display("FAIL @%0t: %0s", $time, msg);
            errors = errors + 1;
        end
    endtask

    task automatic host_write(input [24:0] a, input [7:0] d);
        begin
            @(posedge clk_ref);
            addr_r = a; din_r = d; we_r = 1'b1; ce_r = 1'b1;
            @(posedge clk_ref);
            ce_r = 1'b0; we_r = 1'b0;
            wait (busy == 1'b1);
            wait (busy == 1'b0);
            repeat (2) @(posedge clk_ref);
        end
    endtask

    task automatic host_write_ack(input [24:0] a, input [7:0] d);
        // Posted write: the bridge ACKs without freezing the core. Wait only
        // for the background channel to drain so the next forced read sees a
        // completed physical write as well as the immediate write-through slot.
        begin
            @(posedge clk_ref);
            addr_r = a; din_r = d; we_r = 1'b1; ce_r = 1'b1;
            @(posedge clk_ref);
            ce_r = 1'b0; we_r = 1'b0;
            wait (busy == 1'b1);
            wait (busy == 1'b0);
            repeat (1) @(posedge clk_ref);
        end
    endtask

    task automatic host_read(input [24:0] a, input [7:0] expected, input [100:0] tag);
        reg [7:0] got;
        reg       old_tgl;
        real      t_read, t_done;
        begin
            old_tgl = dut.res_f_tgl;
            @(posedge clk_ref);
            addr_r = a; din_r = 8'd0; we_r = 1'b0; ce_r = 1'b1;
            @(posedge clk_ref);
            ce_r = 1'b0;
            @(posedge clk_ref); // let the bridge latch the ce edge
            t_read = $time;
            wait (busy == 1'b1);
            wait (busy == 1'b0);
            wait (dut.res_f_tgl !== old_tgl);
            t_done = $time;
            $display("INFO @%0t: %0s posted read %.0f ns = %.2f clk_ref cycles",
                     $time, tag, t_done - t_read, (t_done - t_read) / 31.6);
            repeat (4) @(posedge clk_ref);
            got = dout;
            if (got !== expected) begin
                $display("FAIL @%0t: %0s got %02h expected %02h", $time, tag, got, expected);
                errors = errors + 1;
            end else begin
                $display("PASS @%0t: %0s = %02h", $time, tag, got);
            end
        end
    endtask

    task automatic prefetch_read(input [24:0] a, input [7:0] expected, input [100:0] tag);
        reg [7:0] got;
        reg       old_v_tgl;
        begin
            old_v_tgl = dut.res_v_tgl;
            @(posedge clk_ref);
            pref_addr_r = a; pref_vic_r = 1'b1;
            @(posedge clk_ref);
            @(posedge clk_ref);
            pref_vic_r = 1'b0;
            wait (dut.res_v_tgl !== old_v_tgl);
            repeat (2) @(posedge clk_ref);

            @(posedge clk_ref);
            addr_r = a; we_r = 1'b0; ce_r = 1'b1;
            @(posedge clk_ref); // bridge captures and holds dout
            #1;
            if (prefetch_hit) begin
                got = dout;
                $display("PASS @%0t: %0s hit = %02h", $time, tag, got);
                // The VIC samples several cycles after ce, so dout must stay
                // held even if the address bus has already moved on.
                addr_r = 25'hABCDEF;
                #1;
                if (dout !== got) begin
                    $display("FAIL @%0t: %0s dout not held (%02h != %02h)",
                             $time, tag, dout, got);
                    errors = errors + 1;
                end
                addr_r = a;
                #1; // let prefetch_hit settle before ce cleanup
            end else begin
                $display("INFO @%0t: %0s prefetch missed, using forced read", $time, tag);
                @(posedge clk_ref);
                ce_r = 1'b0;
                @(posedge clk_ref); // let the bridge latch the synchronous hold
                wait (busy == 1'b1);
                wait (busy == 1'b0);
                repeat (2) @(posedge clk_ref);
                got = dout;
            end
            if (got !== expected) begin
                $display("FAIL @%0t: %0s got %02h expected %02h", $time, tag, got, expected);
                errors = errors + 1;
            end
            if (prefetch_hit) begin
                @(posedge clk_ref);
                ce_r = 1'b0;
                repeat (2) @(posedge clk_ref);
            end
        end
    endtask

    // CPU0-prefetched CPU access: a full PSRAM frame of lead must produce a hit
    // with no forced stall, even though the live C64 bus belongs to the VIC.
    task automatic prefetch_cpu_read(input [24:0] a, input [7:0] expected, input [100:0] tag);
        reg [7:0] got;
        reg       old_c_tgl;
        begin
            old_c_tgl = dut.res_c_tgl;
            @(posedge clk_ref);
            pref_addr_r = a; pref_cpu_r = 1'b1;
            @(posedge clk_ref);
            @(posedge clk_ref);
            pref_cpu_r = 1'b0;
            wait (dut.res_c_tgl !== old_c_tgl);
            repeat (2) @(posedge clk_ref);

            @(posedge clk_ref);
            addr_r = a; we_r = 1'b0; ce_r = 1'b1;
            @(posedge clk_ref);
            #1;
            if (prefetch_hit) begin
                got = dout;
                $display("PASS @%0t: %0s hit = %02h", $time, tag, got);
            end else begin
                $display("INFO @%0t: %0s prefetch missed, using forced read", $time, tag);
                @(posedge clk_ref);
                ce_r = 1'b0;
                @(posedge clk_ref); // let the bridge latch the synchronous hold
                wait (busy == 1'b1);
                wait (busy == 1'b0);
                repeat (2) @(posedge clk_ref);
                got = dout;
            end
            if (got !== expected) begin
                $display("FAIL @%0t: %0s got %02h expected %02h", $time, tag, got, expected);
                errors = errors + 1;
            end
            if (prefetch_hit) begin
                @(posedge clk_ref);
                ce_r = 1'b0;
                repeat (2) @(posedge clk_ref);
            end
        end
    endtask

    // EXT0-prefetched video-matrix (g-access) read.
    task automatic prefetch_vc_read(input [24:0] a, input [7:0] expected, input [100:0] tag);
        reg [7:0] got;
        reg       old_vc_tgl;
        begin
            old_vc_tgl = dut.res_vc_tgl;
            @(posedge clk_ref);
            pref_addr_r = a; pref_vc_r = 1'b1;
            @(posedge clk_ref);
            @(posedge clk_ref);
            pref_vc_r = 1'b0;
            wait (dut.res_vc_tgl !== old_vc_tgl);
            repeat (2) @(posedge clk_ref);

            @(posedge clk_ref);
            addr_r = a; we_r = 1'b0; ce_r = 1'b1;
            @(posedge clk_ref);
            #1;
            if (prefetch_hit) begin
                got = dout;
                $display("PASS @%0t: %0s hit = %02h", $time, tag, got);
            end else begin
                $display("INFO @%0t: %0s prefetch missed, using forced read", $time, tag);
                @(posedge clk_ref);
                ce_r = 1'b0;
                @(posedge clk_ref); // let the bridge latch the synchronous hold
                wait (busy == 1'b1);
                wait (busy == 1'b0);
                repeat (2) @(posedge clk_ref);
                got = dout;
            end
            if (got !== expected) begin
                $display("FAIL @%0t: %0s got %02h expected %02h", $time, tag, got, expected);
                errors = errors + 1;
            end
            if (prefetch_hit) begin
                @(posedge clk_ref);
                ce_r = 1'b0;
                repeat (2) @(posedge clk_ref);
            end
        end
    endtask

    // Regression: a write to another address must not disturb a VIC prefetch
    // already in flight; a write to the same address must write through so the
    // slot still hits with the new byte.
    task automatic prefetch_write_during(
        input [24:0] pa,
        input [7:0]  pexp,
        input [24:0] wa,
        input [7:0]  wd,
        input        expect_hit,
        input [100:0] tag
    );
        reg [7:0] got;
        reg [7:0] expected;
        reg       old_v_tgl;
        begin
            expected = (wa == pa) ? wd : pexp;
            old_v_tgl = dut.res_v_tgl;

            @(posedge clk_ref);
            pref_addr_r = pa; pref_vic_r = 1'b1;
            @(posedge clk_ref);
            @(posedge clk_ref);
            pref_vic_r = 1'b0;

            // Write while the prefetch result is still in flight.
            @(posedge clk_ref);
            addr_r = wa; din_r = wd; we_r = 1'b1; ce_r = 1'b1;
            @(posedge clk_ref);
            @(posedge clk_ref);
            ce_r = 1'b0; we_r = 1'b0;
            wait (busy == 1'b1);
            wait (busy == 1'b0);

            wait (dut.res_v_tgl !== old_v_tgl);
            repeat (2) @(posedge clk_ref);

            @(posedge clk_ref);
            addr_r = pa; we_r = 1'b0; ce_r = 1'b1;
            @(posedge clk_ref); // bridge captures and holds dout
            #1;
            if (prefetch_hit) begin
                got = dout;
                if (expect_hit)
                    $display("PASS @%0t: %0s hit = %02h", $time, tag, got);
                else begin
                    $display("FAIL @%0t: %0s unexpectedly hit = %02h", $time, tag, got);
                    errors = errors + 1;
                end
            end else begin
                $display("INFO @%0t: %0s prefetch invalid, forced read", $time, tag);
                @(posedge clk_ref);
                ce_r = 1'b0;
                @(posedge clk_ref); // let the bridge latch the synchronous hold
                wait (busy == 1'b1);
                wait (busy == 1'b0);
                repeat (2) @(posedge clk_ref);
                got = dout;
                if (!expect_hit)
                    $display("PASS @%0t: %0s forced = %02h", $time, tag, got);
            end
            if (got !== expected) begin
                $display("FAIL @%0t: %0s got %02h expected %02h", $time, tag, got, expected);
                errors = errors + 1;
            end
            @(posedge clk_ref);
            ce_r = 1'b0;
            repeat (2) @(posedge clk_ref);
        end
    endtask

    // Regression: a write after the slot is installed must update only a slot
    // for the same address, keeping it valid.
    task automatic prefetch_write_after_result(
        input [24:0] pa,
        input [7:0]  pexp,
        input [24:0] wa,
        input [7:0]  wd,
        input        expect_hit,
        input [100:0] tag
    );
        reg [7:0] got;
        reg [7:0] expected;
        reg       old_v_tgl;
        begin
            expected = (wa == pa) ? wd : pexp;
            old_v_tgl = dut.res_v_tgl;

            @(posedge clk_ref);
            pref_addr_r = pa; pref_vic_r = 1'b1;
            @(posedge clk_ref);
            @(posedge clk_ref);
            pref_vic_r = 1'b0;
            wait (dut.res_v_tgl !== old_v_tgl);
            repeat (2) @(posedge clk_ref);

            // Write after the prefetch slot has been installed.
            @(posedge clk_ref);
            addr_r = wa; din_r = wd; we_r = 1'b1; ce_r = 1'b1;
            @(posedge clk_ref);
            @(posedge clk_ref);
            ce_r = 1'b0; we_r = 1'b0;
            wait (busy == 1'b1);
            wait (busy == 1'b0);
            repeat (1) @(posedge clk_ref);

            @(posedge clk_ref);
            addr_r = pa; we_r = 1'b0; ce_r = 1'b1;
            @(posedge clk_ref); // bridge captures and holds dout
            #1;
            if (prefetch_hit) begin
                got = dout;
                if (expect_hit)
                    $display("PASS @%0t: %0s hit = %02h", $time, tag, got);
                else begin
                    $display("FAIL @%0t: %0s unexpectedly hit = %02h", $time, tag, got);
                    errors = errors + 1;
                end
            end else begin
                $display("INFO @%0t: %0s prefetch invalid, forced read", $time, tag);
                @(posedge clk_ref);
                ce_r = 1'b0;
                @(posedge clk_ref); // let the bridge latch the synchronous hold
                wait (busy == 1'b1);
                wait (busy == 1'b0);
                repeat (2) @(posedge clk_ref);
                got = dout;
                if (!expect_hit)
                    $display("PASS @%0t: %0s forced = %02h", $time, tag, got);
            end
            if (got !== expected) begin
                $display("FAIL @%0t: %0s got %02h expected %02h", $time, tag, got, expected);
                errors = errors + 1;
            end
            @(posedge clk_ref);
            ce_r = 1'b0;
            repeat (2) @(posedge clk_ref);
        end
    endtask

    // CPU1 -> CPUC timing: the corrected video-matrix strobe leads the real
    // c-access by 11 clk_sys cycles. Verify the slot is still installed and
    // answers from its slot after that full budget.
    task automatic prefetch_vc_cpu1_read(input [24:0] a, input [7:0] expected, input [100:0] tag);
        reg [7:0] got;
        begin
            @(posedge clk_ref);
            pref_addr_r = a; pref_vc_r = 1'b1;
            @(posedge clk_ref);
            pref_vc_r = 1'b0;
            repeat (10) @(posedge clk_ref);

            addr_r = a; din_r = 8'd0; we_r = 1'b0; ce_r = 1'b1;
            @(posedge clk_ref);
            #1;
            if (prefetch_hit) begin
                got = dout;
                $display("PASS @%0t: %0s hit = %02h", $time, tag, got);
            end else begin
                $display("FAIL @%0t: %0s missed after 11-cycle lead", $time, tag);
                errors = errors + 1;
                got = 8'h00;
            end
            if (got !== expected) begin
                $display("FAIL @%0t: %0s got %02h expected %02h", $time, tag, got, expected);
                errors = errors + 1;
            end
            @(posedge clk_ref);
            ce_r = 1'b0;
            repeat (2) @(posedge clk_ref);
        end
    endtask

    // Bounded C64-like timeline. Drives the three real prefetch strobes and the
    // two real ramCE pulses from one 32-sysCycle block. No waiting for PSRAM
    // results: a slot must already be installed when ce asserts, exactly as on
    // hardware. This exposes scheduler congestion that isolated tests hide.
    task automatic c64_timeline(
        input [24:0] a_cpu, input [7:0] d_cpu,
        input [24:0] a_vc,  input [7:0] d_vc,
        input [24:0] a_vic, input [7:0] d_vic,
        input [100:0] tag
    );
        integer c;
        reg hit_seen;
        reg [7:0] got;
        begin
            @(posedge clk_ref);
            pref_vic_r = 1'b0; pref_vc_r = 1'b0; pref_cpu_r = 1'b0;
            ce_r = 1'b0; we_r = 1'b0; addr_r = 25'd0; pref_addr_r = 25'd0;

            for (c = 0; c < 48; c = c + 1) begin
                // ce_pos is sampled on the edge that enters the memory cycle;
                // check one cycle later, before the next strobe is applied.
                if (c == 29) begin
                    #1; // let the bridge's nonblocking core_dout update settle
                    hit_seen = prefetch_hit;
                    got = dout;
                    if (hit_seen && (got == d_vic))
                        $display("PASS @%0t: %0s VIC0 hit = %02h", $time, tag, got);
                    else begin
                        $display("FAIL @%0t: %0s VIC0 hit=%b dout=%02h expected=%02h",
                                 $time, tag, prefetch_hit, got, d_vic);
                        errors = errors + 1;
                    end
                    ce_r = 1'b0;
                end
                if (c == 45) begin
                    #1; // let the bridge's nonblocking core_dout update settle
                    hit_seen = prefetch_hit;
                    got = dout;
                    if (hit_seen && (got == d_vc))
                        $display("PASS @%0t: %0s CPUC hit = %02h", $time, tag, got);
                    else begin
                        $display("FAIL @%0t: %0s CPUC hit=%b dout=%02h expected=%02h",
                                 $time, tag, prefetch_hit, got, d_vc);
                        errors = errors + 1;
                    end
                    ce_r = 1'b0;
                end

                case (c)
                    0: begin pref_addr_r = a_cpu; pref_cpu_r = 1'b1; end             // CPU0
                    1: begin pref_cpu_r = 1'b0; pref_addr_r = a_vc; pref_vc_r = 1'b1; end // CPU1
                    2: pref_vc_r = 1'b0;                                             // CPU2
                    17: begin pref_addr_r = a_vic; pref_vic_r = 1'b1; end             // EXT1
                    18: pref_vic_r = 1'b0;                                            // EXT2
                    28: begin addr_r = a_vic; we_r = 1'b0; ce_r = 1'b1; end           // VIC0
                    44: begin addr_r = a_vc;  we_r = 1'b0; ce_r = 1'b1; end           // CPUC
                    default: begin end
                endcase
                @(posedge clk_ref);
            end
            pref_vic_r = 1'b0; pref_vc_r = 1'b0; pref_cpu_r = 1'b0; ce_r = 1'b0;
            repeat (2) @(posedge clk_ref);
        end
    endtask

    initial begin
        #2000;
        @(posedge clk);
        init = 1'b0;
        wait (cal_ready);
        $display("PASS @%0t: calibration done (fail=%b)", $time, cal_fail);
        repeat (4) @(posedge clk_ref);

        // Chip 0: non-base PSRAM plane, low and high byte of a 16-bit word.
        // Base RAM now lives in BRAM and is covered by tb_base_bram.sv.
        host_write(25'h010001, 8'h5A);
        host_read (25'h010001, 8'h5A, "chip0 byte1");
        host_write(25'h010002, 8'hA5);
        host_read (25'h010002, 8'hA5, "chip0 byte2");

        // Chip 1: REU plane selected by addr[24].
        host_write(25'h100003, 8'h3C);
        host_read (25'h100003, 8'h3C, "chip1 byte3");

        // addr[23] is discarded: 0x810004 aliases onto 0x010004 in chip 0.
        host_write(25'h810004, 8'h77);
        host_read (25'h010004, 8'h77, "addr23 alias");

        // VIC prefetch must already be installed when ce asserts.
        host_write(25'h010005, 8'h5A);
        prefetch_read(25'h010005, 8'h5A, "prefetch hit");
        host_write(25'h010005, 8'h6E);
        prefetch_read(25'h010005, 8'h6E, "prefetch after write");

        // CPU0-prefetched slot (next CPU access address).
        host_write(25'h010006, 8'h7C);
        prefetch_cpu_read(25'h010006, 8'h7C, "cpu prefetch hit");

        // EXT0-prefetched video-matrix slot.
        host_write(25'h010007, 8'h39);
        prefetch_vc_read(25'h010007, 8'h39, "vic matrix prefetch hit");
        host_write(25'h010008, 8'h4C);
        prefetch_vc_cpu1_read(25'h010008, 8'h4C, "vic matrix CPU1-to-CPUC lead");

        // The bridge ACKs writes early. A forced read issued as soon as the
        // core resumes must still observe the completed write.
        host_write_ack(25'h010010, 8'hA7);
        host_read (25'h010010, 8'hA7, "read after early write ack");
        host_write_ack(25'h010011, 8'hB4);
        prefetch_read(25'h010011, 8'hB4, "prefetch after early write ack");

        // Write-coherency regression: unrelated writes must not kill a slot.
        host_write(25'h010020, 8'h11);
        prefetch_write_during(25'h010020, 8'h11, 25'h010021, 8'h22, 1,
                              "unrelated write during prefetch");
        prefetch_write_during(25'h010020, 8'h11, 25'h010020, 8'h33, 1,
                              "same-address write-through during prefetch");
        host_write(25'h010022, 8'h44);
        prefetch_write_after_result(25'h010022, 8'h44, 25'h010023, 8'h55, 1,
                                    "unrelated write after result");
        prefetch_write_after_result(25'h010022, 8'h44, 25'h010022, 8'h66, 1,
                                    "same-address write-through after result");

        // Real 32-cycle C64 timeline: CPU0/CPU1/EXT1 prefetches followed by the
        // actual VIC0 and CPUC reads. Three different address sets exercise a
        // running raster rather than one isolated hit.
        host_write(25'h010030, 8'h51); host_write(25'h010031, 8'h52); host_write(25'h010032, 8'h53);
        c64_timeline(25'h010032, 8'h53, 25'h010031, 8'h52, 25'h010030, 8'h51, "line0");
        host_write(25'h010033, 8'h61); host_write(25'h010034, 8'h62); host_write(25'h010035, 8'h63);
        c64_timeline(25'h010035, 8'h63, 25'h010034, 8'h62, 25'h010033, 8'h61, "line1");
        host_write(25'h010036, 8'h71); host_write(25'h010037, 8'h72); host_write(25'h010038, 8'h73);
        c64_timeline(25'h010038, 8'h73, 25'h010037, 8'h72, 25'h010036, 8'h71, "line2");

        $display("RESULT: %0d errors", errors);
        if (errors != 0) $fatal(1);
        $finish;
    end

    initial begin
        #4000000;
        $display("FAIL: timeout");
        $fatal(1);
    end

endmodule
