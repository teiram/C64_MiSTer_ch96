`timescale 1ns/1ps

// psram_sdram -- C64 SDRAM-compatible front end for two APS6404L QPI PSRAMs.
//
// The legacy C64 core expects a fixed-latency SDRAM on a byte-plane address:
//   addr[24] = byte lane / chip select, addr[23:0] = word address.
// This bridge keeps that port, but PSRAM reads are much slower than the C64's
// 3-4 sysCycle memory window. Two mechanisms cover that:
//
//   1. Early prefetch slots for VIC character (EXT1), VIC video-matrix (CPU1),
//      and CPU (CPU0) reads. The fpga64 core exports the exact address plus its
//      decoded bus context, so the cartridge translates that address rather
//      than whatever address happens to be on the live bus.
//   2. Fixed-latency delivery into dout. The C64/VIC cannot wait for memory, so
//      there is no stall/ready handshake: dout is always presented at the same
//      phase the original SDRAM presented it.
//
// C64 base RAM (addr[24:16] == 0) lives in an internal 64K x 8 M10K BRAM. The
// memory is isolated in c64_base_ram so Quartus infers altsyncram reliably;
// adding a reset override or wrapping the array in bridge control logic makes
// Quartus infer registers instead. CPU/HPS writes update the BRAM immediately
// and never touch either PSRAM chip.
//
// Mapping for everything else (2 x 8 MiB):
//   chip 1 = addr[24]=1 REU high byte plane, CPU prefetch, cart/REU/TAP traffic
//   chip 2 = VIC prefetches and forced VIC reads for non-base addresses
//
// SDRAM refresh is ignored: PSRAM self-refreshes.

// Isolated one-edge synchronous RAM. Keep this module free of resets, gating
// and bridge-side bookkeeping: that is the form Quartus maps to M10K.
module c64_base_ram (
    input  wire        clk,
    input  wire        we,
    input  wire [15:0] waddr,
    input  wire [15:0] raddr,
    input  wire [7:0]  din,
    output reg  [7:0]  q
);
    (* ramstyle = "M10K" *) reg [7:0] mem [0:16'hFFFF];

    always @(posedge clk) begin
        if (we) mem[waddr] <= din;
        q <= mem[raddr];
    end
endmodule

module psram_chan #(
    parameter integer OP_TMO = 16384
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        cal_busy,

    // One posted operation at a time from the top-level arbiter. The request
    // stays asserted until op_ack_tgl changes with the matching op_ack_kind.
    input  wire        op_req,
    input  wire [2:0]  op_kind,     // 1 forced, 2 VIC, 3 VIC-matrix, 4 CPU, 5 mirror write
    input  wire        op_write,
    input  wire [24:0] op_addr,
    input  wire [7:0]  op_din,
    output reg         op_ack_tgl,
    output reg  [2:0]  op_ack_kind,
    output wire        busy,

    // Single result stream; the top level routes it by op_kind.
    output reg         res_tgl,
    output reg  [2:0]  res_kind,
    output reg  [24:0] res_addr,
    output reg  [7:0]  res_data,

    // The APS6404L controller driven by this channel.
    input  wire        ps_ready,
    input  wire [15:0] ps_dout,
    output reg  [22:0] ps_addr,
    output reg  [1:0]  ps_wtbt,
    output reg  [15:0] ps_din,
    output reg         ps_rd,
    output reg         ps_we
);
    localparam integer QLEN = 16;
    localparam [1:0] E_IDLE = 2'd0, E_RDY = 2'd1, E_LOW = 2'd2, E_HIGH = 2'd3;

    reg [1:0]  est = E_IDLE;
    reg [2:0]  qkind [0:QLEN-1];
    reg        qwr   [0:QLEN-1];
    reg [24:0] qaddr [0:QLEN-1];
    reg [7:0]  qdin  [0:QLEN-1];
    integer head = 0, tail = 0, count = 0;

    reg [2:0]  ckind = 3'd0;
    reg        cwr = 1'b0;
    reg [24:0] caddr = 25'd0;
    reg [7:0]  cdin = 8'd0;
    reg [15:0] tmo = 16'd0;

    // Forced reads and VIC reads jump the write queue. CPU prefetches and
    // mirrored writes stay behind them.
    wire high_pri = (op_kind == 3'd1) || (op_kind == 3'd2) || (op_kind == 3'd3);

    assign busy = (count > 0) || (est != E_IDLE);

    integer n;
    always @(posedge clk) begin
        if (!rst_n) begin
            est <= E_IDLE;
            head <= 0; tail <= 0; count <= 0;
            ckind <= 3'd0; cwr <= 1'b0; caddr <= 25'd0; cdin <= 8'd0;
            tmo <= 16'd0;
            op_ack_tgl <= 1'b0; op_ack_kind <= 3'd0;
            res_tgl <= 1'b0; res_kind <= 3'd0; res_addr <= 25'd0; res_data <= 8'hFF;
            ps_addr <= 23'd0; ps_wtbt <= 2'b00; ps_din <= 16'h0000;
            ps_rd <= 1'b0; ps_we <= 1'b0;
            for (n = 0; n < QLEN; n = n + 1) begin
                qkind[n] = 3'd0; qwr[n] = 1'b0;
                qaddr[n] = 25'd0; qdin[n] = 8'd0;
            end
        end else if (cal_busy) begin
            est <= E_IDLE;
            tmo <= 16'd0;
            ps_rd <= 1'b0; ps_we <= 1'b0;
        end else begin
            ps_rd <= 1'b0;
            ps_we <= 1'b0;

            case (est)
                E_IDLE: if (op_req && (count < QLEN)) begin
                    if (high_pri && (count > 0)) begin
                        head = (head + QLEN - 1) % QLEN;
                        qkind[head] = op_kind;
                        qwr[head]   = op_write;
                        qaddr[head] = op_addr;
                        qdin[head]  = op_din;
                        count = count + 1;
                    end else begin
                        qkind[tail] = op_kind;
                        qwr[tail]   = op_write;
                        qaddr[tail] = op_addr;
                        qdin[tail]  = op_din;
                        tail = (tail + 1) % QLEN;
                        count = count + 1;
                    end

                    ckind = qkind[head];
                    cwr   = qwr[head];
                    caddr = qaddr[head];
                    cdin  = qdin[head];
                    head = (head + 1) % QLEN;
                    count = count - 1;

                    op_ack_tgl  <= ~op_ack_tgl;
                    op_ack_kind <= ckind;
                    tmo <= 16'd0;
                    est <= E_RDY;
                end

                E_RDY: if (ps_ready) begin
                    ps_addr <= caddr[22:0];
                    ps_wtbt <= 2'b00;
                    ps_din  <= {8'h00, cdin};
                    ps_rd   <= ~cwr;
                    ps_we   <= cwr;
                    tmo <= 16'd0;
                    est <= E_LOW;
                end else if (tmo >= OP_TMO[15:0]) begin
                    if (!cwr) begin
                        res_data <= 8'hFF; res_addr <= caddr;
                        res_kind <= ckind; res_tgl <= ~res_tgl;
                    end
                    tmo <= 16'd0; est <= E_IDLE;
                end else begin
                    tmo <= tmo + 16'd1;
                end

                E_LOW: if (!ps_ready) begin
                    tmo <= 16'd0;
                    est <= E_HIGH;
                end else if (tmo >= 16'd31) begin
                    if (!cwr) begin
                        res_data <= 8'hFF; res_addr <= caddr;
                        res_kind <= ckind; res_tgl <= ~res_tgl;
                    end
                    tmo <= 16'd0; est <= E_IDLE;
                end else begin
                    tmo <= tmo + 16'd1;
                end

                E_HIGH: if (ps_ready) begin
                    if (!cwr) begin
                        res_data <= ps_dout[7:0]; res_addr <= caddr;
                        res_kind <= ckind; res_tgl <= ~res_tgl;
                    end
                    tmo <= 16'd0;
                    est <= E_IDLE;
                end else if (tmo >= OP_TMO[15:0]) begin
                    if (!cwr) begin
                        res_data <= 8'hFF; res_addr <= caddr;
                        res_kind <= ckind; res_tgl <= ~res_tgl;
                    end
                    tmo <= 16'd0; est <= E_IDLE;
                end else begin
                    tmo <= tmo + 16'd1;
                end

                default: est <= E_IDLE;
            endcase
        end
    end
endmodule

module psram_sdram #(
    parameter integer S            = 20,
    parameter [22:0]  CAL_BASE     = 23'h2F0000,
    parameter [4:0]   DPS_CNTL     = 5'd2,
    parameter         DPS_DIRUP    = 1'b1,
    parameter integer OP_TMO       = 16384,
    parameter integer PWRUP_CYCLES = 30000,
    parameter integer RST_CYCLES   = 4000,
    parameter integer MID_CYCLES   = 100,
    parameter integer CAL_WORDS    = 16,
    parameter integer CAL_PASSES   = 4
) (
    // ---- physical PSRAM pads, chip 1: SIO 33/19/17/34, CLK 54, CE# 48 ----
    output              PSRAM_SCLK,
    output              PSRAM_CE_N,
    output        [3:0] PSRAM_SIO_OUT,
    output        [3:0] PSRAM_SIO_OE,
    input         [3:0] PSRAM_SIO_IN,

    // ---- physical PSRAM pads, chip 2: SIO 29/27/53/30, CLK 28, CE# 23 ----
    output              PSRAM2_SCLK,
    output              PSRAM2_CE_N,
    output        [3:0] PSRAM2_SIO_OUT,
    output        [3:0] PSRAM2_SIO_OE,
    input         [3:0] PSRAM2_SIO_IN,

    // ---- clocks / calibration plumbing ----
    input               init,       // held while the PSRAM PLL is unlocked
    input               clk,        // 128 MHz fabric + both SCLK pads
    input               clk_ref,    // C64 clk_sys, host side of this bridge
    input               clk_cap,    // phase-shifted 128 MHz capture clock
    input               scanclk,    // 50 MHz PLL reference for DPS
    input               pll_phase_done,
    output              pll_phase_en,
    output              pll_updn,
    output        [4:0] pll_cntsel,
    output              cal_done,
    output              cal_fail,
    output              cal_busy,
    output       [63:0] cal_status,
    output              cal_ready,  // cal_done synchronised into clk_ref

    // ---- core-facing SDRAM-compatible port (clk_ref domain) ----
    input         [24:0] addr,
    input         [7:0]  din,
    output        [7:0]  dout,
    input                ce,
    input                we,
    input                refresh,   // unused: PSRAM self-refreshes

    // ---- early prefetch strobes from fpga64 (clk_ref domain) ----
    input                pref_vic,  // EXT1: VIC character-generator address
    input                pref_vc,   // CPU1: VIC video-matrix address
    input                pref_cpu,  // CPU0: translated CPU address
    input         [24:0] pref_addr, // registered prefetch address from c64.sv

    // ---- status outputs (clk_ref domain) ----
    output               prefetch_hit, // current ce is answered by a prefetch slot
    output               busy          // any PSRAM activity, for ioctl_wait
);

    assign PSRAM_SCLK  = clk;
    assign PSRAM2_SCLK = clk;

    wire rst_n = ~init;

    // ======================================================================
    // PSRAM controllers + shared calibration (Amstrad v3 rig)
    // ======================================================================
    wire        p1_ready, p2_ready;
    wire [15:0] p1_dout, p2_dout;
    wire [22:0] p1_addr, p2_addr;
    wire [1:0]  p1_wtbt, p2_wtbt;
    wire [15:0] p1_din, p2_din;
    wire        p1_rd, p1_we, p2_rd, p2_we;

    wire [22:0] cal_addr;
    wire [1:0]  cal_wtbt;
    wire [15:0] cal_din;
    wire        cal_rd1, cal_we1, cal_rd2, cal_we2;
    wire [2:0]  cal_c;

    psram #(
        .PWRUP_CYCLES(PWRUP_CYCLES),
        .RST_CYCLES(RST_CYCLES),
        .MID_CYCLES(MID_CYCLES),
        .LEAN(1)
    ) psram1 (
        .clk(clk), .reset(~rst_n), .init(init),
        .ce_n(PSRAM_CE_N), .sio_out(PSRAM_SIO_OUT),
        .sio_oe(PSRAM_SIO_OE), .sio_in(PSRAM_SIO_IN),
        .clk_cap(clk_cap), .cap_sel(cal_c),
        .ready(p1_ready),
        .addr(cal_busy ? cal_addr : p1_addr),
        .wtbt(cal_busy ? cal_wtbt : p1_wtbt),
        .rd  (cal_busy ? cal_rd1  : p1_rd),
        .we  (cal_busy ? cal_we1  : p1_we),
        .din (cal_busy ? cal_din  : p1_din),
        .dout(p1_dout)
    );

    psram #(
        .PWRUP_CYCLES(PWRUP_CYCLES),
        .RST_CYCLES(RST_CYCLES),
        .MID_CYCLES(MID_CYCLES),
        .LEAN(1)
    ) psram2 (
        .clk(clk), .reset(~rst_n), .init(init),
        .ce_n(PSRAM2_CE_N), .sio_out(PSRAM2_SIO_OUT),
        .sio_oe(PSRAM2_SIO_OE), .sio_in(PSRAM2_SIO_IN),
        .clk_cap(clk_cap), .cap_sel(cal_c),
        .ready(p2_ready),
        .addr(cal_busy ? cal_addr : p2_addr),
        .wtbt(cal_busy ? cal_wtbt : p2_wtbt),
        .rd  (cal_busy ? cal_rd2  : p2_rd),
        .we  (cal_busy ? cal_we2  : p2_we),
        .din (cal_busy ? cal_din  : p2_din),
        .dout(p2_dout)
    );

    reg clk_det = 1'b0;
    always @(posedge clk_cap) clk_det <= clk;

    wire dps_phase_en, dps_updn;
    wire dps_req_tgl, dps_req_up, dps_done_tgl, dps_err;

    psram_cal3 #(
        .BASE_ADDR(CAL_BASE),
        .N_WORDS(CAL_WORDS),
        .PASSES(CAL_PASSES),
        .S(S),
        .DEF_C(3'd3)
    ) cal (
        .clk(clk), .rst_n(rst_n), .recal(1'b0),
        .ready1(p1_ready), .dout1(p1_dout), .rd1(cal_rd1), .we1(cal_we1),
        .ready2(p2_ready), .dout2(p2_dout), .rd2(cal_rd2), .we2(cal_we2),
        .addr(cal_addr), .wtbt(cal_wtbt), .din(cal_din),
        .cap_c(cal_c),
        .dps_req_tgl(dps_req_tgl), .dps_req_up(dps_req_up),
        .dps_done_tgl(dps_done_tgl), .dps_err(dps_err),
        .clk_det(clk_det),
        .busy(cal_busy), .done(cal_done), .fail(cal_fail), .status(cal_status)
    );

    psram_dps #(
        .CNTSEL(DPS_CNTL),
        .DIR_UP(DPS_DIRUP)
    ) dps (
        .scanclk(scanclk), .rst_n(rst_n),
        .req_tgl(dps_req_tgl), .req_up(dps_req_up),
        .done_tgl(dps_done_tgl), .err(dps_err),
        .phase_en(dps_phase_en), .updn(dps_updn),
        .cntsel(pll_cntsel), .phase_done(pll_phase_done)
    );

    assign pll_phase_en = dps_phase_en;
    assign pll_updn     = dps_updn;

    // ======================================================================
    // clk_ref domain: posted host latches, prefetch slots, fixed-latency dout
    // ======================================================================
    reg cd0 = 1'b0, cd1 = 1'b0;
    wire cal_ready_s = cd1;
    assign cal_ready = cal_ready_s;

    // C64 base RAM occupies addr[24:16] == 0. Everything at 0x010000 and above
    // remains in PSRAM (cartridge RAM/ROM, REU, TAP, HPS images).
    wire base_addr = (addr[24:16]  == 9'd0);
    wire base_pref = (pref_addr[24:16] == 9'd0);

    reg [7:0]  res_f_data = 8'hFF, res_v_data = 8'hFF,
               res_vc_data = 8'hFF, res_c_data = 8'hFF;
    reg [24:0] res_f_addr = 25'd0, res_v_addr = 25'd0,
               res_vc_addr = 25'd0, res_c_addr = 25'd0;
    reg        res_f_tgl = 1'b0, res_v_tgl = 1'b0,
               res_vc_tgl = 1'b0, res_c_tgl = 1'b0;

    reg a0 = 1'b0, a1 = 1'b0;   // forced result toggle
    reg f0 = 1'b0, f1 = 1'b0;   // (kept name for compatibility)
    reg rv0 = 1'b0, rv1 = 1'b0;
    reg rvc0 = 1'b0, rvc1 = 1'b0;
    reg rc0 = 1'b0, rc1 = 1'b0;

    wire force_done_pulse = (f1 != f0);

    // Base-RAM decode is needed by the fixed-latency read path below; the BRAM
    // itself is placed after the ce/prefetch signals are declared.

    // Slot data and address. Writes to a pending or installed slot update the
    // slot immediately, so VIC never waits for the physical mirror write.
    reg [7:0]  pv_data = 8'hFF, pvc_data = 8'hFF,
               pc_data = 8'hFF, forced_data = 8'hFF;
    reg [24:0] pv_addr_r = 25'h1FFFFFF, pvc_addr_r = 25'h1FFFFFF,
               pc_addr_r = 25'h1FFFFFF;
    reg        pv_valid_r = 1'b0, pvc_valid_r = 1'b0, pc_valid_r = 1'b0;

    wire pv_hit  = pv_valid_r  && (addr == pv_addr_r);
    wire pvc_hit = pvc_valid_r && (addr == pvc_addr_r);
    wire pc_hit  = pc_valid_r  && (addr == pc_addr_r);
    assign prefetch_hit = pv_hit || pvc_hit || pc_hit;

    reg [7:0] core_dout = 8'hFF;
    assign dout = core_dout;

    reg ce_d = 1'b0;
    reg ce_armed = 1'b1;

    // Two posted host request latches: chip 1 (CPU/HPS/REU) and chip 2
    // (forced VIC reads, VIC prefetches, mirrored non-base writes). Base
    // writes are handled entirely by the BRAM below.
    reg [24:0] host_addr_a = 25'd0, host_addr_b = 25'd0;
    reg [7:0]  host_din_a  = 8'd0,  host_din_b  = 8'd0;
    reg        host_we_a   = 1'b0,  host_we_b   = 1'b0;
    reg        host_req_a  = 1'b0,  host_req_b  = 1'b0;

    reg [24:0] pv_launch_addr = 25'h1FFFFFF;
    reg [24:0] pvc_launch_addr = 25'h1FFFFFF;
    reg [24:0] pc_launch_addr = 25'h1FFFFFF;
    reg        pv_launch_pending = 1'b0, pvc_launch_pending = 1'b0,
               pc_launch_pending = 1'b0;
    reg [7:0]  pv_wr_data = 8'd0, pvc_wr_data = 8'd0, pc_wr_data = 8'd0;
    reg        pv_wr_fix = 1'b0, pvc_wr_fix = 1'b0, pc_wr_fix = 1'b0;
    reg        pv_pref_d = 1'b0, pvc_pref_d = 1'b0, pc_pref_d = 1'b0;
    // Registered two-stage edge detectors for the BRAM prefetch reads. They
    // avoid races between a same-edge strobe update and a direct edge test.
    reg        pv_base_q0 = 1'b0, pv_base_q1 = 1'b0;
    reg        pvc_base_q0 = 1'b0, pvc_base_q1 = 1'b0;
    reg        pc_base_q0 = 1'b0, pc_base_q1 = 1'b0;

    wire ce_valid = ce & ce_armed & rst_n;
    wire ce_pos   = ce_valid & ~ce_d;

    // Reads are never allowed to freeze the machine. A prefetch slot answers
    // its matching ce; a forced miss simply posts a PSRAM request and dout is
    // updated when that result returns. Base misses use the local BRAM below.

    wire pv_wr_launch  = ce_pos && we && pv_launch_pending  && (addr == pv_launch_addr);
    wire pvc_wr_launch = ce_pos && we && pvc_launch_pending && (addr == pvc_addr_r);
    wire pc_wr_launch  = ce_pos && we && pc_launch_pending  && (addr == pc_launch_addr);
    wire pv_wr_slot    = ce_pos && we && pv_valid_r  && (addr == pv_addr_r);
    wire pvc_wr_slot   = ce_pos && we && pvc_valid_r && (addr == pvc_addr_r);
    wire pc_wr_slot    = ce_pos && we && pc_valid_r  && (addr == pc_addr_r);

    // A live read whose VIC prefetch is still in flight is forced from the
    // VIC-dedicated chip; all other forced reads use chip 1.
    wire forced_vic = (pv_launch_pending && (addr == pv_launch_addr)) ||
                      (pvc_launch_pending && (addr == pvc_launch_addr));

    // ======================================================================
    // C64 base RAM in internal BRAM (addr[24:16] == 0)
    //
    // One synchronous read port is sufficient: the three prefetch strobes are
    // separated by many clk_sys cycles, and a forced base miss is rare. Writes
    // use the independent port and never reach either PSRAM chip.
    // ======================================================================
    wire [7:0] base_q;

    reg        base_rd_pending = 1'b0;
    reg [1:0]  base_rd_slot = 2'd0;
    reg [24:0] base_rd_addr = 25'd0;
    reg        base_rd_wr_fix = 1'b0;
    reg [7:0]  base_rd_wr_data = 8'h00;

    localparam [1:0] BR_VIC = 2'd0, BR_VC = 2'd1,
                     BR_CPU = 2'd2, BR_FORCED = 2'd3;

    wire bram_we = ce_pos && cal_ready_s && we && base_addr;
    wire base_forced_start = ce_pos && cal_ready_s && !we && base_addr && !prefetch_hit;
    wire vic_base_rise  = pv_base_q0  && !pv_base_q1  && base_pref && cal_ready_s;
    wire vc_base_rise   = pvc_base_q0 && !pvc_base_q1 && base_pref && cal_ready_s;
    wire cpu_base_rise  = pc_base_q0  && !pc_base_q1  && base_pref && cal_ready_s;
    wire bram_rd_active = base_forced_start || vic_base_rise ||
                          vc_base_rise || cpu_base_rise;

    wire [24:0] bram_rd_full = base_forced_start ? addr : pref_addr;
    wire [15:0] bram_raddr   = bram_rd_full[15:0];
    wire        bram_issue_collision = bram_we &&
                                       (addr[15:0] == bram_raddr);
    wire        bram_pending_collision = bram_we && base_rd_pending &&
                                         (addr[15:0] == base_rd_addr[15:0]);
    wire        bram_write_fix = bram_issue_collision || bram_pending_collision;
    wire        base_result_valid = base_rd_pending;
    wire [7:0]  base_result_data = bram_write_fix ? din :
                                   (base_rd_wr_fix ? base_rd_wr_data : base_q);

    c64_base_ram base_ram_u (
        .clk(clk_ref), .we(bram_we), .waddr(addr[15:0]),
        .raddr(bram_raddr), .din(din), .q(base_q)
    );

    always @(posedge clk_ref) begin
        if (init || !cal_ready_s) begin
            base_rd_pending <= 1'b0;
            base_rd_slot <= 2'd0;
            base_rd_addr <= 25'd0;
            base_rd_wr_fix <= 1'b0;
            base_rd_wr_data <= 8'h00;
        end else begin
            if (bram_rd_active) begin
                base_rd_pending <= 1'b1;
                base_rd_addr <= bram_rd_full;
                base_rd_wr_fix <= bram_write_fix;
                base_rd_wr_data <= din;
                if      (base_forced_start) base_rd_slot <= BR_FORCED;
                else if (vic_base_rise)     base_rd_slot <= BR_VIC;
                else if (vc_base_rise)      base_rd_slot <= BR_VC;
                else                        base_rd_slot <= BR_CPU;
            end else if (base_rd_pending) begin
                base_rd_pending <= 1'b0;
                if (bram_pending_collision) begin
                    base_rd_wr_fix <= 1'b1;
                    base_rd_wr_data <= din;
                end
            end
        end
    end

    // ---- channel result/ack synchronisers (clk -> clk_ref) ----
    wire        a_ack_tgl, b_ack_tgl;
    wire [2:0]  a_ack_kind, b_ack_kind;
    wire        a_busy, b_busy;
    wire        a_res_tgl, b_res_tgl;
    wire [2:0]  a_res_kind, b_res_kind;
    wire [24:0] a_res_addr, b_res_addr;
    wire [7:0]  a_res_data, b_res_data;

    reg aa0 = 1'b0, aa1 = 1'b0, ab0 = 1'b0, ab1 = 1'b0;
    wire aa_pulse = (aa1 != aa0);
    wire ab_pulse = (ab1 != ab0);

    reg fa0 = 1'b0, fa1 = 1'b0, fb0 = 1'b0, fb1 = 1'b0;
    reg [2:0] fa_kind = 3'd0, fb_kind = 3'd0;
    reg [24:0] fa_addr = 25'd0, fb_addr = 25'd0;
    reg [7:0] fa_data = 8'hFF, fb_data = 8'hFF;
    wire fa_pulse = (fa1 != fa0);
    wire fb_pulse = (fb1 != fb0);

    always @(posedge clk_ref) begin
        cd0 <= cal_done; cd1 <= cd0;

        aa0 <= a_ack_tgl; aa1 <= aa0;
        ab0 <= b_ack_tgl; ab1 <= ab0;

        fa0 <= a_res_tgl; fa1 <= fa0;
        fa_kind <= a_res_kind; fa_addr <= a_res_addr; fa_data <= a_res_data;
        fb0 <= b_res_tgl; fb1 <= fb0;
        fb_kind <= b_res_kind; fb_addr <= b_res_addr; fb_data <= b_res_data;

        if (aa_pulse && (a_ack_kind == 3'd1)) host_req_a <= 1'b0;
        if (ab_pulse && ((b_ack_kind == 3'd1) || (b_ack_kind == 3'd5)))
            host_req_b <= 1'b0;

        if (fa_pulse) begin
            case (fa_kind)
                3'd1: begin res_f_data <= fa_data; res_f_addr <= fa_addr; res_f_tgl <= ~res_f_tgl; end
                3'd4: begin res_c_data <= fa_data; res_c_addr <= fa_addr; res_c_tgl <= ~res_c_tgl; end
                default: begin end
            endcase
        end
        if (fb_pulse) begin
            case (fb_kind)
                3'd1: begin res_f_data <= fb_data; res_f_addr <= fb_addr; res_f_tgl <= ~res_f_tgl; end
                3'd2: begin res_v_data <= fb_data; res_v_addr <= fb_addr; res_v_tgl <= ~res_v_tgl; end
                3'd3: begin res_vc_data <= fb_data; res_vc_addr <= fb_addr; res_vc_tgl <= ~res_vc_tgl; end
                default: begin end
            endcase
        end

        if (rv1 != rv0) begin
            pv_data   <= pv_wr_fix ? pv_wr_data : res_v_data;
            pv_addr_r <= res_v_addr;
            pv_valid_r <= 1'b1;
            pv_launch_pending <= 1'b0;
            pv_wr_fix <= 1'b0;
        end
        if (rvc1 != rvc0) begin
            pvc_data   <= pvc_wr_fix ? pvc_wr_data : res_vc_data;
            pvc_addr_r <= res_vc_addr;
            pvc_valid_r <= 1'b1;
            pvc_launch_pending <= 1'b0;
            pvc_wr_fix <= 1'b0;
        end
        if (rc1 != rc0) begin
            pc_data   <= pc_wr_fix ? pc_wr_data : res_c_data;
            pc_addr_r <= res_c_addr;
            pc_valid_r <= 1'b1;
            pc_launch_pending <= 1'b0;
            pc_wr_fix <= 1'b0;
        end

        a0 <= res_f_tgl; a1 <= a0;
        f0 <= a0;        f1 <= f0;
        rv0 <= res_v_tgl;  rv1 <= rv0;
        rvc0 <= res_vc_tgl; rvc1 <= rvc0;
        rc0 <= res_c_tgl;  rc1 <= rc0;

        if (force_done_pulse) begin
            forced_data <= res_f_data;
            core_dout   <= res_f_data;
        end

        if (init || !cal_ready_s) begin
            ce_d <= 1'b0;
            ce_armed <= 1'b1;
            host_req_a <= 1'b0;
            host_req_b <= 1'b0;
            core_dout <= 8'hFF;
            res_f_tgl <= 1'b0; res_v_tgl <= 1'b0;
            res_vc_tgl <= 1'b0; res_c_tgl <= 1'b0;
            pv_valid_r <= 1'b0; pvc_valid_r <= 1'b0; pc_valid_r <= 1'b0;
            pv_launch_pending <= 1'b0; pvc_launch_pending <= 1'b0;
            pc_launch_pending <= 1'b0;
            pv_launch_addr <= 25'h1FFFFFF;
            pvc_launch_addr <= 25'h1FFFFFF;
            pc_launch_addr <= 25'h1FFFFFF;
            pv_wr_fix <= 1'b0; pvc_wr_fix <= 1'b0; pc_wr_fix <= 1'b0;
            pv_pref_d <= 1'b0; pvc_pref_d <= 1'b0; pc_pref_d <= 1'b0;
            pv_base_q0 <= 1'b0; pv_base_q1 <= 1'b0;
            pvc_base_q0 <= 1'b0; pvc_base_q1 <= 1'b0;
            pc_base_q0 <= 1'b0; pc_base_q1 <= 1'b0;
        end else begin
            // Capture the exact prefetch address in the core clock domain so
            // a write arriving during the in-flight window can write through
            // to the slot instead of being missed by the prefetch.
            // Base prefetches are filled from BRAM; only non-base addresses
            // allocate a PSRAM launch slot.
            if (pref_vic && !pv_pref_d && !base_pref) begin
                pv_launch_addr <= pref_addr;
                pv_launch_pending <= 1'b1;
            end
            if (pref_vc && !pvc_pref_d && !base_pref) begin
                pvc_launch_addr <= pref_addr;
                pvc_launch_pending <= 1'b1;
            end
            if (pref_cpu && !pc_pref_d && !base_pref) begin
                pc_launch_addr <= pref_addr;
                pc_launch_pending <= 1'b1;
            end
            pv_pref_d <= pref_vic;
            pvc_pref_d <= pref_vc;
            pc_pref_d <= pref_cpu;
            pv_base_q0 <= pref_vic;  pv_base_q1 <= pv_base_q0;
            pvc_base_q0 <= pref_vc;  pvc_base_q1 <= pvc_base_q0;
            pc_base_q0 <= pref_cpu;  pc_base_q1 <= pc_base_q0;

            ce_d <= ce_valid;

            if (ce_pos && cal_ready_s) begin
                if (!we && pv_hit) core_dout <= pv_data;
                else if (!we && pvc_hit) core_dout <= pvc_data;
                else if (!we && pc_hit) core_dout <= pc_data;

                if (we) begin
                    // Base writes land only in BRAM. Non-base addr[24]=0 writes
                    // are still mirrored so cartridge-mapped VIC reads that use
                    // chip 2 stay coherent.
                    if (!base_addr) begin
                        host_addr_a <= addr; host_din_a <= din;
                        host_we_a <= 1'b1; host_req_a <= 1'b1;
                        if (!addr[24]) begin
                            host_addr_b <= addr; host_din_b <= din;
                            host_we_b <= 1'b1; host_req_b <= 1'b1;
                        end
                    end
                end else if (!prefetch_hit && !base_addr) begin
                    if (forced_vic) begin
                        host_addr_b <= addr; host_din_b <= 8'd0;
                        host_we_b <= 1'b0; host_req_b <= 1'b1;
                    end else begin
                        host_addr_a <= addr; host_din_a <= 8'd0;
                        host_we_a <= 1'b0; host_req_a <= 1'b1;
                    end
                end
                ce_armed <= 1'b0;
            end

            // BRAM reads complete in one clk_ref cycle. Prefetch cases install
            // data into their slots; a forced base miss updates core_dout.
            if (base_result_valid) begin
                case (base_rd_slot)
                    BR_VIC: begin
                        pv_data <= base_result_data;
                        pv_addr_r <= base_rd_addr;
                        pv_valid_r <= 1'b1;
                    end
                    BR_VC: begin
                        pvc_data <= base_result_data;
                        pvc_addr_r <= base_rd_addr;
                        pvc_valid_r <= 1'b1;
                    end
                    BR_CPU: begin
                        pc_data <= base_result_data;
                        pc_addr_r <= base_rd_addr;
                        pc_valid_r <= 1'b1;
                    end
                    BR_FORCED: begin
                        forced_data <= base_result_data;
                        core_dout <= base_result_data;
                    end
                    default: begin end
                endcase
            end

            if (!ce) ce_armed <= 1'b1;

            if (pv_wr_launch) begin pv_wr_fix <= 1'b1; pv_wr_data <= din; end
            if (pvc_wr_launch) begin pvc_wr_fix <= 1'b1; pvc_wr_data <= din; end
            if (pc_wr_launch) begin pc_wr_fix <= 1'b1; pc_wr_data <= din; end

            if (pv_wr_slot) begin pv_data <= din; pv_valid_r <= 1'b1; end
            if (pvc_wr_slot) begin pvc_data <= din; pvc_valid_r <= 1'b1; end
            if (pc_wr_slot) begin pc_data <= din; pc_valid_r <= 1'b1; end

            if ((rv1 != rv0) && pv_wr_launch) begin pv_data <= din; pv_valid_r <= 1'b1; pv_wr_fix <= 1'b0; end
            if ((rvc1 != rvc0) && pvc_wr_launch) begin pvc_data <= din; pvc_valid_r <= 1'b1; pvc_wr_fix <= 1'b0; end
            if ((rc1 != rc0) && pc_wr_launch) begin pc_data <= din; pc_valid_r <= 1'b1; pc_wr_fix <= 1'b0; end
        end
    end

    // ======================================================================
    // Host request payloads -> 128 MHz domain (3-stage toggle/level sync)
    // ======================================================================
    reg hr_a0 = 1'b0, hr_a1 = 1'b0, hr_a2 = 1'b0;
    reg hw_a0 = 1'b0, hw_a1 = 1'b0, hw_a2 = 1'b0;
    reg [24:0] ha_a0 = 25'd0, ha_a1 = 25'd0, ha_a2 = 25'd0;
    reg [7:0]  hd_a0 = 8'd0,  hd_a1 = 8'd0,  hd_a2 = 8'd0;

    reg hr_b0 = 1'b0, hr_b1 = 1'b0, hr_b2 = 1'b0;
    reg hw_b0 = 1'b0, hw_b1 = 1'b0, hw_b2 = 1'b0;
    reg [24:0] ha_b0 = 25'd0, ha_b1 = 25'd0, ha_b2 = 25'd0;
    reg [7:0]  hd_b0 = 8'd0,  hd_b1 = 8'd0,  hd_b2 = 8'd0;

    always @(posedge clk) begin
        hr_a0 <= host_req_a; hr_a1 <= hr_a0; hr_a2 <= hr_a1;
        hw_a0 <= host_we_a;  hw_a1 <= hw_a0;  hw_a2 <= hw_a1;
        ha_a0 <= host_addr_a; ha_a1 <= ha_a0; ha_a2 <= ha_a1;
        hd_a0 <= host_din_a;  hd_a1 <= hd_a0;  hd_a2 <= hd_a1;

        hr_b0 <= host_req_b; hr_b1 <= hr_b0; hr_b2 <= hr_b1;
        hw_b0 <= host_we_b;  hw_b1 <= hw_b0;  hw_b2 <= hw_b1;
        ha_b0 <= host_addr_b; ha_b1 <= ha_b0; ha_b2 <= ha_b1;
        hd_b0 <= host_din_b;  hd_b1 <= hd_b0;  hd_b2 <= hd_b1;
    end

    wire host_req_a_128 = hr_a2;
    wire host_req_b_128 = hr_b2;

    // ======================================================================
    // Prefetch strobes -> 128 MHz domain and per-channel arbiters
    // ======================================================================
    reg pv_s0 = 1'b0, pv_s1 = 1'b0;
    reg pvc_s0 = 1'b0, pvc_s1 = 1'b0;
    reg pc_s0 = 1'b0, pc_s1 = 1'b0;
    reg bp_s0 = 1'b0, bp_s1 = 1'b0;  // prefetch address is in BRAM base window
    reg [24:0] pra0 = 25'd0;
    reg [24:0] pv_addr = 25'd0, pvc_addr = 25'd0, pc_addr = 25'd0;
    reg        pv_req = 1'b0, pvc_req = 1'b0, pc_req = 1'b0;
    reg        pv_inflight = 1'b0, pvc_inflight = 1'b0, pc_inflight = 1'b0;

    reg a_ack_d = 1'b0, b_ack_d = 1'b0;
    wire a_ack_pulse = (a_ack_tgl != a_ack_d);
    wire b_ack_pulse = (b_ack_tgl != b_ack_d);

    reg host_accepted_a = 1'b0, host_accepted_b = 1'b0;

    always @(posedge clk) begin
        a_ack_d <= a_ack_tgl;
        b_ack_d <= b_ack_tgl;

        if (!host_req_a_128) host_accepted_a <= 1'b0;
        if (!host_req_b_128) host_accepted_b <= 1'b0;

        if (a_ack_pulse && (a_ack_kind == 3'd1)) host_accepted_a <= 1'b1;
        if (b_ack_pulse && ((b_ack_kind == 3'd1) || (b_ack_kind == 3'd5)))
            host_accepted_b <= 1'b1;

        // The in-flight guard lives in the 128 MHz domain. Clear it on the
        // channel ACK, not on the result toggle: the result toggle is sampled
        // in clk_ref and must not drive a clk_ref-registered signal here.
        if (a_ack_pulse && (a_ack_kind == 3'd4)) begin
            pc_req <= 1'b0; pc_inflight <= 1'b0;
        end
        if (b_ack_pulse && (b_ack_kind == 3'd2)) begin
            pv_req <= 1'b0; pv_inflight <= 1'b0;
        end
        if (b_ack_pulse && (b_ack_kind == 3'd3)) begin
            pvc_req <= 1'b0; pvc_inflight <= 1'b0;
        end

        if (init) begin
            pv_s0 <= 1'b0; pv_s1 <= 1'b0;
            pvc_s0 <= 1'b0; pvc_s1 <= 1'b0;
            pc_s0 <= 1'b0; pc_s1 <= 1'b0;
            bp_s0 <= 1'b0; bp_s1 <= 1'b0;
            pra0 <= 25'd0;
            pv_addr <= 25'd0; pvc_addr <= 25'd0; pc_addr <= 25'd0;
            pv_req <= 1'b0; pvc_req <= 1'b0; pc_req <= 1'b0;
            pv_inflight <= 1'b0; pvc_inflight <= 1'b0; pc_inflight <= 1'b0;
            host_accepted_a <= 1'b0; host_accepted_b <= 1'b0;
        end else begin
            pv_s0  <= pref_vic;  pv_s1  <= pv_s0;
            pvc_s0 <= pref_vc;   pvc_s1 <= pvc_s0;
            pc_s0  <= pref_cpu;  pc_s1  <= pc_s0;
            bp_s0  <= base_pref; bp_s1 <= bp_s0;
            pra0   <= pref_addr;

            // bp_s0 is sampled on the same clk edge as pra0, so it describes
            // the address used by the launch condition one edge later.
            if (pv_s0 && !pv_s1 && !bp_s0 && !pv_inflight && !cal_busy) begin
                pv_addr <= pra0; pv_req <= 1'b1; pv_inflight <= 1'b1;
            end
            if (pvc_s0 && !pvc_s1 && !bp_s0 && !pvc_inflight && !cal_busy) begin
                pvc_addr <= pra0; pvc_req <= 1'b1; pvc_inflight <= 1'b1;
            end
            if (pc_s0 && !pc_s1 && !bp_s0 && !pc_inflight && !cal_busy) begin
                pc_addr <= pra0; pc_req <= 1'b1; pc_inflight <= 1'b1;
            end
        end
    end

    // Chip 1: forced CPU/HPS/REU operations first, then CPU prefetch.
    wire op_req_a = (host_req_a_128 && !host_accepted_a) || pc_req;
    wire [2:0] op_kind_a = (host_req_a_128 && !host_accepted_a) ? 3'd1 : 3'd4;
    wire op_write_a = (host_req_a_128 && !host_accepted_a) ? hw_a2 : 1'b0;
    wire [24:0] op_addr_a = (host_req_a_128 && !host_accepted_a) ? ha_a2 : pc_addr;
    wire [7:0] op_din_a = (host_req_a_128 && !host_accepted_a) ? hd_a2 : 8'd0;

    // Chip 2: forced VIC reads and VIC prefetches first; mirrored non-base
    // writes trail them. Base writes now stay in BRAM entirely.
    wire hb_live = host_req_b_128 && !host_accepted_b;
    wire hb_read = hb_live && !hw_b2;
    wire hb_write = hb_live && hw_b2;
    wire op_req_b = hb_read || pv_req || pvc_req || hb_write;
    wire [2:0] op_kind_b = hb_read ? 3'd1 :
                           pv_req  ? 3'd2 :
                           pvc_req ? 3'd3 : 3'd5;
    wire op_write_b = hb_write;
    wire [24:0] op_addr_b = hb_live ? ha_b2 :
                            pv_req  ? pv_addr :
                            pvc_req ? pvc_addr : 25'd0;
    wire [7:0] op_din_b = hb_live ? hd_b2 : 8'd0;

    psram_chan #(.OP_TMO(OP_TMO)) chan_a (
        .clk(clk), .rst_n(rst_n), .cal_busy(cal_busy),
        .op_req(op_req_a), .op_kind(op_kind_a), .op_write(op_write_a),
        .op_addr(op_addr_a), .op_din(op_din_a),
        .op_ack_tgl(a_ack_tgl), .op_ack_kind(a_ack_kind), .busy(a_busy),
        .res_tgl(a_res_tgl), .res_kind(a_res_kind),
        .res_addr(a_res_addr), .res_data(a_res_data),
        .ps_ready(p1_ready), .ps_dout(p1_dout),
        .ps_addr(p1_addr), .ps_wtbt(p1_wtbt), .ps_din(p1_din),
        .ps_rd(p1_rd), .ps_we(p1_we)
    );

    psram_chan #(.OP_TMO(OP_TMO)) chan_b (
        .clk(clk), .rst_n(rst_n), .cal_busy(cal_busy),
        .op_req(op_req_b), .op_kind(op_kind_b), .op_write(op_write_b),
        .op_addr(op_addr_b), .op_din(op_din_b),
        .op_ack_tgl(b_ack_tgl), .op_ack_kind(b_ack_kind), .busy(b_busy),
        .res_tgl(b_res_tgl), .res_kind(b_res_kind),
        .res_addr(b_res_addr), .res_data(b_res_data),
        .ps_ready(p2_ready), .ps_dout(p2_dout),
        .ps_addr(p2_addr), .ps_wtbt(p2_wtbt), .ps_din(p2_din),
        .ps_rd(p2_rd), .ps_we(p2_we)
    );

    // ======================================================================
    // Busy status into clk_ref. Diagnostic/future use only: c64.sv must not
    // feed this to ioctl_wait, because normal prefetches would block OSD/HPS.
    // ======================================================================
    wire busy_128 = cal_busy | a_busy | b_busy |
                    (host_req_a_128 && !host_accepted_a) |
                    (host_req_b_128 && !host_accepted_b) |
                    pv_inflight | pvc_inflight | pc_inflight;
    reg bs0 = 1'b0, bs1 = 1'b0;
    always @(posedge clk_ref) begin
        bs0 <= busy_128;
        bs1 <= bs0;
    end
    assign busy = bs1 || !cal_ready_s;

endmodule
