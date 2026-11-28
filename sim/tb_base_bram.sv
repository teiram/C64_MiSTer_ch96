`timescale 1ns/1ps

// C64 BRAM base-RAM regression. Reduced calibration settings keep the run
// bounded; synthesis parameters are untouched.

`ifndef T_NS
 `define T_NS 7.8125
`endif
`define TACLK_NS 3.5
`define DFWD_NS 1.0
`define DBACK_NS 1.0
`define DSKEW_NS 0.3

module psram_pad_chain_bram (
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

module tb_base_bram;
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

    psram_pad_chain_bram c1 (
        .sclk(psram_sclk), .ce_n(psram_ce_n),
        .sio_out(psram_sio_out), .sio_oe(psram_sio_oe), .sio_in(psram_sio_in)
    );
    psram_pad_chain_bram c2 (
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
    reg         ce_r = 1'b0, we_r = 1'b0;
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
        .ce(ce_r), .we(we_r), .refresh(1'b0),
        .pref_vic(pref_vic_r), .pref_vc(pref_vc_r), .pref_cpu(pref_cpu_r),
        .pref_addr(pref_addr_r),
        .prefetch_hit(prefetch_hit), .busy(busy)
    );

    integer errors = 0;

    task automatic fail(input string msg);
        begin
            $display("FAIL @%0t: %0s", $time, msg);
            errors = errors + 1;
        end
    endtask

    task automatic pass(input string msg);
        begin
            $display("PASS @%0t: %0s", $time, msg);
        end
    endtask

    function [2:0] all_toggles;
        input dummy;
        begin
            all_toggles = {dut.res_v_tgl, dut.res_vc_tgl, dut.res_c_tgl};
        end
    endfunction

    task automatic check_no_psram(input [2:0] tgl_before, input string tag);
        begin
            if (all_toggles(1'b0) !== tgl_before) fail({tag, ": PSRAM result toggled"});
            if (busy !== 1'b0) fail({tag, ": PSRAM busy asserted"});
        end
    endtask

    // Base write must be local: no busy assertion, no PSRAM result.
    task automatic bram_write(input [24:0] a, input [7:0] d, input string tag);
        reg [2:0] tgl;
        begin
            tgl = all_toggles(1'b0);
            @(posedge clk_ref);
            addr_r = a; din_r = d; we_r = 1'b1; ce_r = 1'b1;
            #1;
            @(posedge clk_ref); // bridge latches the write
            #1;
            @(posedge clk_ref);
            ce_r = 1'b0; we_r = 1'b0;
            #1;
            repeat (2) @(posedge clk_ref);
            check_no_psram(tgl, tag);
        end
    endtask

    // Forced base read: one synchronous BRAM read, no PSRAM request and no stall.
    task automatic bram_forced_read(input [24:0] a, input [7:0] expected,
                                    input string tag);
        reg [7:0] got;
        reg [2:0] tgl;
        begin
            tgl = all_toggles(1'b0);
            @(posedge clk_ref);
            addr_r = a; din_r = 8'd0; we_r = 1'b0; ce_r = 1'b1;
            #1;
            @(posedge clk_ref); // bridge latches read
            #1;
            @(posedge clk_ref); // synchronous BRAM result installs into dout
            #1;
            got = dout;
            ce_r = 1'b0;
            #1;
            if (got !== expected) begin
                $display("FAIL @%0t: %0s got %02h expected %02h",
                         $time, tag, got, expected);
                errors = errors + 1;
            end else begin
                pass(tag);
            end
            check_no_psram(tgl, tag);
            repeat (2) @(posedge clk_ref);
        end
    endtask

    // strobe: 0=VIC g-access, 1=VIC c-access/video matrix, 2=CPU next address.
    task automatic bram_prefetch_read(input integer strobe,
                                      input [24:0] a, input [7:0] expected,
                                      input string tag);
        reg [7:0] got;
        reg [2:0] tgl;
        begin
            tgl = all_toggles(1'b0);
            @(posedge clk_ref);
            pref_addr_r = a;
            if (strobe == 0) pref_vic_r = 1'b1;
            else if (strobe == 1) pref_vc_r = 1'b1;
            else pref_cpu_r = 1'b1;
            #1;
            @(posedge clk_ref); // bridge sees the prefetch strobe
            #1;
            @(posedge clk_ref); // BRAM result installs into the slot
            #1;
            if (strobe == 0) pref_vic_r = 1'b0;
            else if (strobe == 1) pref_vc_r = 1'b0;
            else pref_cpu_r = 1'b0;
            #1;
            repeat (3) @(posedge clk_ref);

            @(posedge clk_ref);
            addr_r = a; din_r = 8'd0; we_r = 1'b0; ce_r = 1'b1;
            #1;
            @(posedge clk_ref);
            #1;
            if (!prefetch_hit) begin
                $display("FAIL @%0t: %0s hit=%b ce=%b armed=%b ced=%b",
                         $time, tag, prefetch_hit, ce_r, dut.ce_armed, dut.ce_d);
                errors = errors + 1;
                got = 8'h00;
            end else begin
                got = dout;
            end
            if (got !== expected) begin
                $display("FAIL @%0t: %0s got %02h expected %02h",
                         $time, tag, got, expected);
                errors = errors + 1;
            end else begin
                pass(tag);
            end
            @(posedge clk_ref);
            ce_r = 1'b0;
            #1;
            repeat (2) @(posedge clk_ref);
            check_no_psram(tgl, tag);
        end
    endtask

    // Write on the same clk_ref edge that installs the BRAM prefetch result.
    task automatic bram_write_during_prefetch(input [24:0] a,
                                              input [7:0] old_d,
                                              input [7:0] wd,
                                              input string tag);
        reg [7:0] got;
        reg [2:0] tgl;
        begin
            bram_write(a, old_d, "prefill before in-flight write");
            tgl = all_toggles(1'b0);
            @(posedge clk_ref);
            pref_addr_r = a; pref_vic_r = 1'b1;
            #1;
            @(posedge clk_ref); // BRAM read issued
            #1;
            pref_vic_r = 1'b0;
            addr_r = a; din_r = wd; we_r = 1'b1; ce_r = 1'b1;
            #1;
            @(posedge clk_ref); // result install collides with this write
            #1;
            @(posedge clk_ref);
            ce_r = 1'b0; we_r = 1'b0;
            #1;
            repeat (1) @(posedge clk_ref);

            @(posedge clk_ref);
            addr_r = a; we_r = 1'b0; ce_r = 1'b1;
            #1;
            @(posedge clk_ref);
            #1;
            got = dout;
            if (!prefetch_hit || got !== wd) begin
                $display("FAIL @%0t: %0s hit=%b got=%02h expected=%02h",
                         $time, tag, prefetch_hit, got, wd);
                errors = errors + 1;
            end else begin
                pass(tag);
            end
            @(posedge clk_ref);
            ce_r = 1'b0;
            #1;
            repeat (2) @(posedge clk_ref);
            check_no_psram(tgl, tag);
        end
    endtask

    // Real 32-cycle C64-like timeline, but all three reads are in BRAM.
    task automatic bram_timeline(input [24:0] a_cpu, input [7:0] d_cpu,
                                 input [24:0] a_vc,  input [7:0] d_vc,
                                 input [24:0] a_vic, input [7:0] d_vic,
                                 input string tag);
        integer c;
        reg [2:0] tgl;
        begin
            tgl = all_toggles(1'b0);
            @(posedge clk_ref);
            pref_vic_r = 1'b0; pref_vc_r = 1'b0; pref_cpu_r = 1'b0;
            ce_r = 1'b0; we_r = 1'b0; addr_r = 25'd0; pref_addr_r = 25'd0;
            #1;

            for (c = 0; c < 48; c = c + 1) begin
                if (c == 29) begin
                    #1;
                    if (!prefetch_hit || dout !== d_vic) begin
                        $display("FAIL @%0t: %0s VIC0 hit=%b dout=%02h expected=%02h",
                                 $time, tag, prefetch_hit, dout, d_vic);
                        errors = errors + 1;
                    end else begin
                        pass({tag, " VIC0"});
                    end
                    ce_r = 1'b0;
                end
                if (c == 45) begin
                    #1;
                    if (!prefetch_hit || dout !== d_vc) begin
                        $display("FAIL @%0t: %0s CPUC hit=%b dout=%02h expected=%02h",
                                 $time, tag, prefetch_hit, dout, d_vc);
                        errors = errors + 1;
                    end else begin
                        pass({tag, " CPUC"});
                    end
                    ce_r = 1'b0;
                end

                case (c)
                    0:  begin pref_addr_r = a_cpu; pref_cpu_r = 1'b1; end
                    1:  begin pref_cpu_r = 1'b0; pref_addr_r = a_vc; pref_vc_r = 1'b1; end
                    2:  pref_vc_r = 1'b0;
                    17: begin pref_addr_r = a_vic; pref_vic_r = 1'b1; end
                    18: pref_vic_r = 1'b0;
                    28: begin addr_r = a_vic; we_r = 1'b0; ce_r = 1'b1; end
                    44: begin addr_r = a_vc;  we_r = 1'b0; ce_r = 1'b1; end
                    default: begin end
                endcase
                #1;
                @(posedge clk_ref);
            end
            pref_vic_r = 1'b0; pref_vc_r = 1'b0; pref_cpu_r = 1'b0; ce_r = 1'b0;
            #1;
            repeat (2) @(posedge clk_ref);
            check_no_psram(tgl, tag);
        end
    endtask

    // Non-base reference path: proves PSRAM still works above 0xFFFF.
    task automatic psram_write(input [24:0] a, input [7:0] d);
        begin
            @(posedge clk_ref);
            addr_r = a; din_r = d; we_r = 1'b1; ce_r = 1'b1;
            #1;
            @(posedge clk_ref); // bridge latches the write
            #1;
            @(posedge clk_ref);
            ce_r = 1'b0; we_r = 1'b0;
            #1;
            wait (busy === 1'b1);
            wait (busy === 1'b0);
            repeat (2) @(posedge clk_ref);
        end
    endtask

    task automatic psram_read(input [24:0] a, input [7:0] expected,
                              input string tag);
        reg [7:0] got;
        reg       old_tgl;
        begin
            old_tgl = dut.res_f_tgl;
            @(posedge clk_ref);
            addr_r = a; din_r = 8'd0; we_r = 1'b0; ce_r = 1'b1;
            #1;
            @(posedge clk_ref);
            ce_r = 1'b0;
            #1;
            wait (busy === 1'b1);
            wait (busy === 1'b0);
            wait (dut.res_f_tgl !== old_tgl);
            repeat (4) @(posedge clk_ref);
            got = dout;
            if (got !== expected) begin
                $display("FAIL @%0t: %0s got %02h expected %02h",
                         $time, tag, got, expected);
                errors = errors + 1;
            end else begin
                pass(tag);
            end
        end
    endtask

    initial begin
        #2000;
        @(posedge clk);
        init = 1'b0;
        wait (cal_ready);
        repeat (4) @(posedge clk_ref);
        pass("calibration done");

        bram_write(25'h000123, 8'h5A, "BRAM write 0123");
        bram_forced_read(25'h000123, 8'h5A, "BRAM forced read 0123");

        bram_write(25'h000040, 8'h11, "BRAM VIC prefetch prefill");
        bram_prefetch_read(0, 25'h000040, 8'h11, "BRAM VIC g-access prefetch");
        bram_write(25'h000041, 8'h22, "BRAM VIC matrix prefill");
        bram_prefetch_read(1, 25'h000041, 8'h22, "BRAM VIC c-access prefetch");
        bram_write(25'h000042, 8'h33, "BRAM CPU prefetch prefill");
        bram_prefetch_read(2, 25'h000042, 8'h33, "BRAM CPU prefetch");

        bram_write_during_prefetch(25'h000050, 8'h44, 8'h55,
                                   "BRAM write during prefetch");

        bram_write(25'h00FFFF, 8'hA5, "BRAM last byte write");
        bram_forced_read(25'h00FFFF, 8'hA5, "BRAM last byte read");

        // addr[16] is the exact BRAM/PSRAM boundary.
        psram_write(25'h010000, 8'h6C);
        psram_read (25'h010000, 8'h6C, "PSRAM first non-base byte");
        bram_write(25'h000000, 8'h5E, "BRAM first byte write");
        bram_forced_read(25'h000000, 8'h5E, "BRAM first byte reads independently");

        // A base write must not clobber the PSRAM byte at the same low address.
        psram_write(25'h010034, 8'h77);
        bram_write(25'h000034, 8'hAA, "BRAM alias write");
        psram_read (25'h010034, 8'h77, "PSRAM alias was not touched");
        bram_forced_read(25'h000034, 8'hAA, "BRAM alias readback");

        bram_write(25'h000060, 8'h71, "timeline prefill 60");
        bram_write(25'h000061, 8'h72, "timeline prefill 61");
        bram_write(25'h000062, 8'h73, "timeline prefill 62");
        bram_timeline(25'h000062, 8'h73, 25'h000061, 8'h72,
                      25'h000060, 8'h71, "BRAM timeline");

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
