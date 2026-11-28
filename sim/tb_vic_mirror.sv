`timescale 1ns/1ps

// Transaction-level scheduling proof for the mirrored/dedicated-VIC option.
//
// Two models see the same C64-like traffic:
//
//   baseline  : one global PSRAM scheduler, VIC misses queue behind writes.
//   mirrored  : writes are posted and mirrored to both chips; PSRAM2 is
//               reserved for VIC reads with a high-priority read slot, so
//               writes on either chip cannot delay a VIC prefetch.
//
// Neither model has a stall input: the C64 phase machine always runs.
//
// This is a scheduling test, not a signal-integrity test.  It intentionally
// uses WR_CYCLES/RD_CYCLES close to the real APS6404L frames:
//   write = 10 QPI clocks + gap, read = 18 clocks + 5 drain clocks.
// All timings are expressed in 128 MHz PSRAM clocks (4 per C64 sysCycle).

`define QLEN 1024
`define WR_CYCLES 12
`define RD_CYCLES 24
`define SYS_DIV 4
`define N_CYCLES 128
`define COLD_BASE 8'hC0
`define COLD_LAST 8'hCF

module baseline_mem (
    input  wire        clk,
    input  wire        sys_tick,
    input  wire        start_write,
    input  wire        start_vic,
    input  wire [7:0]  waddr,
    input  wire [7:0]  wdata,
    input  wire [7:0]  vaddr,
    output reg         vic_done,
    output reg  [7:0]  vic_data,
    output reg  [7:0]  vic_addr_o
);
    reg [1:0] qkind [0:`QLEN-1];
    reg [7:0] qa    [0:`QLEN-1];
    reg [7:0] qd    [0:`QLEN-1];
    reg [5:0] qrem  [0:`QLEN-1];
    integer head = 0, tail = 0, count = 0;

    reg [7:0] mem   [0:255];
    reg [7:0] slot  [0:255];
    reg       svalid[0:255];

    integer k;
    initial begin
        for (k = 0; k < 256; k = k + 1) begin
            if ((k >= $unsigned(`COLD_BASE)) && (k <= $unsigned(`COLD_LAST)))
                mem[k] = 8'h50 ^ k[7:0];
            else
                mem[k] = 8'hA0 + (k % 16);
            slot[k] = 8'hFF;
            svalid[k] = 1'b0;
        end
    end

    task automatic push_op(input [1:0] kind, input [7:0] a, input [7:0] d, input [5:0] n);
        qkind[tail] = kind;
        qa[tail]    = a;
        qd[tail]    = d;
        qrem[tail]  = n;
        tail = (tail + 1) % `QLEN;
        count = count + 1;
    endtask

    always @(posedge clk) begin
        vic_done = 1'b0;

        if (sys_tick && start_write) begin
            mem[waddr] = wdata;
            slot[waddr] = wdata;
            svalid[waddr] = 1'b1;
            push_op(2'd1, waddr, wdata, `WR_CYCLES);
        end

        if (sys_tick && start_vic) begin
            if (svalid[vaddr]) begin
                vic_done = 1'b1;
                vic_data = slot[vaddr];
                vic_addr_o = vaddr;
            end else begin
                push_op(2'd2, vaddr, 8'd0, `RD_CYCLES);
            end
        end

        if (count > 0) begin
            qrem[head] = qrem[head] - 6'd1;
            if (qrem[head] == 6'd0) begin
                if (qkind[head] == 2'd2) begin
                    vic_done = 1'b1;
                    vic_data = mem[qa[head]];
                    vic_addr_o = qa[head];
                end
                head = (head + 1) % `QLEN;
                count = count - 1;
            end
        end

    end
endmodule

module mirrored_mem (
    input  wire        clk,
    input  wire        sys_tick,
    input  wire        start_write,
    input  wire        start_vic,
    input  wire [7:0]  waddr,
    input  wire [7:0]  wdata,
    input  wire [7:0]  vaddr,
    output reg         vic_done,
    output reg  [7:0]  vic_data,
    output reg  [7:0]  vic_addr_o
);
    // Chip 1: CPU/host traffic.  Chip 2: mirrored writes + VIC reads.
    reg [1:0] q1kind [0:`QLEN-1];
    reg [7:0] q1a    [0:`QLEN-1];
    reg [5:0] q1rem  [0:`QLEN-1];
    integer h1 = 0, t1 = 0, c1 = 0;

    reg [1:0] q2kind [0:`QLEN-1];
    reg [7:0] q2a    [0:`QLEN-1];
    reg [5:0] q2rem  [0:`QLEN-1];
    integer h2 = 0, t2 = 0, c2 = 0;

    // The VIC read is kept outside the chip-2 write queue so mirrored writes
    // cannot push it past the 11-sysCycle prefetch deadline.
    reg        vr_active = 1'b0;
    reg [7:0]  vr_addr   = 8'd0;
    reg [5:0]  vr_rem    = 6'd0;

    reg [7:0] mem1 [0:255];
    reg [7:0] mem2 [0:255];
    reg [7:0] slot[0:255];
    reg       svalid[0:255];

    integer k;
    initial begin
        for (k = 0; k < 256; k = k + 1) begin
            if ((k >= $unsigned(`COLD_BASE)) && (k <= $unsigned(`COLD_LAST)))
                mem1[k] = 8'h50 ^ k[7:0];
            else
                mem1[k] = 8'hA0 + (k % 16);
            mem2[k] = mem1[k];
            slot[k] = 8'hFF;
            svalid[k] = 1'b0;
        end
    end

    task automatic push1(input [7:0] a, input [5:0] n);
        q1kind[t1] = 2'd1; q1a[t1] = a; q1rem[t1] = n;
        t1 = (t1 + 1) % `QLEN; c1 = c1 + 1;
    endtask
    task automatic push2(input [7:0] a, input [5:0] n);
        q2kind[t2] = 2'd1; q2a[t2] = a; q2rem[t2] = n;
        t2 = (t2 + 1) % `QLEN; c2 = c2 + 1;
    endtask


    always @(posedge clk) begin
        vic_done = 1'b0;

        if (sys_tick && start_write) begin
            // Logical write-through to both chips and the VIC slot is
            // immediate; the physical QPI writes are background traffic.
            mem1[waddr] = wdata;
            mem2[waddr] = wdata;
            slot[waddr] = wdata;
            svalid[waddr] = 1'b1;
            push1(waddr, `WR_CYCLES);
            push2(waddr, `WR_CYCLES);
        end

        if (sys_tick && start_vic) begin
            if (svalid[vaddr]) begin
                vic_done = 1'b1;
                vic_data = slot[vaddr];
                vic_addr_o = vaddr;
            end else if (!vr_active) begin
                vr_active = 1'b1;
                vr_addr = vaddr;
                vr_rem = `RD_CYCLES;
            end
        end

        if (vr_active) begin
            vr_rem = vr_rem - 6'd1;
            if (vr_rem == 6'd0) begin
                vic_done = 1'b1;
                vic_data = mem2[vr_addr];
                vic_addr_o = vr_addr;
                vr_active = 1'b0;
            end
        end

        if (c1 > 0) begin
            q1rem[h1] = q1rem[h1] - 6'd1;
            if (q1rem[h1] == 6'd0) begin
                h1 = (h1 + 1) % `QLEN; c1 = c1 - 1;
            end
        end
        if (c2 > 0) begin
            q2rem[h2] = q2rem[h2] - 6'd1;
            if (q2rem[h2] == 6'd0) begin
                h2 = (h2 + 1) % `QLEN; c2 = c2 - 1;
            end
        end
    end
endmodule

module tb_vic_mirror;
    localparam real CLK_NS = 7.8125;

    reg clk = 1'b0;
    always #(CLK_NS / 2.0) clk = ~clk;

    reg [1:0] div = 2'd0;
    always @(posedge clk) div <= div + 2'd1;
    wire sys_tick = (div == 2'd3);

    integer i = 0;
    wire [7:0] warm_addr = i[7:0] % 8'd192;
    wire [7:0] cold_addr = $unsigned(`COLD_BASE) + ((i / 32) % 16);
    wire       cold_tick = (i % 32 == 0);

    wire [7:0] waddr = warm_addr;
    wire [7:0] wdata = 8'hA0 + (i[7:0] % 16);
    wire [7:0] vaddr = cold_tick ? cold_addr : warm_addr;

    wire base_done, mir_done;
    wire [7:0] base_vdata, mir_vdata;
    wire [7:0] base_vaddr, mir_vaddr;

    baseline_mem baseline (
        .clk(clk), .sys_tick(sys_tick),
        .start_write(sys_tick), .start_vic(sys_tick),
        .waddr(waddr), .wdata(wdata), .vaddr(vaddr),
        .vic_done(base_done),
        .vic_data(base_vdata), .vic_addr_o(base_vaddr)
    );

    mirrored_mem mirrored (
        .clk(clk), .sys_tick(sys_tick),
        .start_write(sys_tick), .start_vic(sys_tick),
        .waddr(waddr), .wdata(wdata), .vaddr(vaddr),
        .vic_done(mir_done),
        .vic_data(mir_vdata), .vic_addr_o(mir_vaddr)
    );

    integer issue_time [0:255];
    integer errors = 0, base_late = 0, mir_late = 0;
    integer sys_cycles = 0;

    function automatic [7:0] expected(input [7:0] a);
        if ((a >= $unsigned(`COLD_BASE)) && (a <= $unsigned(`COLD_LAST)))
            expected = 8'h50 ^ a;
        else
            expected = 8'hA0 + (a % 16);
    endfunction

    task automatic check_one(input [7:0] a, input [7:0] d, input late_flag, input is_mir);
        if (d !== expected(a)) begin
            $display("ERROR %s: addr=%h got=%h want=%h",
                     is_mir ? "mirrored" : "baseline", a, d, expected(a));
            errors = errors + 1;
        end
        if (late_flag) begin
            if (is_mir) mir_late = mir_late + 1;
            else base_late = base_late + 1;
        end
    endtask

    integer k;
    initial begin
        for (k = 0; k < 256; k = k + 1) issue_time[k] = 0;
    end

    always @(posedge clk) begin
        if (sys_tick) begin
            issue_time[waddr] <= i;
            issue_time[vaddr] <= i;
            sys_cycles = sys_cycles + 1;
            i = i + 1;
        end
    end

    always @(negedge clk) begin
        if (base_done)
            check_one(base_vaddr, base_vdata, (i > issue_time[base_vaddr] + 11), 1'b0);
        if (mir_done)
            check_one(mir_vaddr, mir_vdata, (i > issue_time[mir_vaddr] + 11), 1'b1);
    end

    initial begin
        wait (i >= `N_CYCLES);
        repeat (200) @(posedge clk);

        $display("sys cycles          : %0d", sys_cycles);
        $display("baseline late VIC reads: %0d", base_late);
        $display("mirrored late VIC reads: %0d", mir_late);
        $display("data errors          : %0d", errors);

        if ((errors == 0) && (base_late > 0) && (mir_late == 0))
            $display("RESULT: 0 errors");
        else
            $display("RESULT: FAILED");

        $finish;
    end
endmodule
