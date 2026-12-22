`default_nettype none

// Tiny Tapeout top level for WireSpec.
//
//   ui_in[0]  host SPI SCLK
//   ui_in[1]  host SPI MOSI
//   ui_in[2]  host SPI CS_N
//   ui_in[7:3] spare
//   uo_out[0] host SPI MISO
//   uo_out[1] running
//   uo_out[2] heartbeat
//   uo_out[3] fault (sticky)
//   uo_out[7:4] fault[3:0]
//   While the host streams the record, [2] is its strobe and [7:4] its data.
//   uio[7:0]  eight protocol pins (push-pull / open-drain, bidirectional)
module tt_um_wirespec (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);
    wire host_sclk = ui_in[0];
    wire host_mosi = ui_in[1];
    wire host_cs_n = ui_in[2];

    // ---- host control
    wire        run, host_rst, host_mon_clr;
    wire [7:0]  force_pins;
    wire        force_en;
    wire [15:0] host_data;
    wire        mon_lock;

    // ---- instruction store
    wire        imem_we, imem_rd;                // host requests
    wire [8:0]  imem_addr, imem_raddr;
    wire [23:0] imem_wdata;
    wire        core_mem_we;                     // core port
    wire [8:0]  core_mem_addr;
    wire [23:0] core_mem_wdata;
    wire [31:0] mem_rdata;

    // ---- rules
    wire        rule_we;
    wire [2:0]  rule_idx;
    wire [1:0]  rule_wsel;
    wire [23:0] rule_data, rule_rdata;
    wire [4:0]  rule_raddr;

    // ---- core
    wire [7:0]  out_shadow, oe, od, fault, pc;
    wire [15:0] cycle_lo;
    wire        core_halted, core_emit_we;
    wire [7:0]  core_emit_val;
    wire        core_mon_en, core_mon_clr;
    wire        core_rec_ev;
    wire [2:0]  core_rec_kind;
    wire [15:0] core_rec_payload;
    wire [31:0] core_cycle;

    // Firmware may turn the monitor on, but once the host sets the lock it can
    // neither turn it off nor clear a recorded failure.
    wire        mon_en_eff  = core_mon_en | mon_lock;
    wire        mon_clr_eff = (core_mon_clr & ~mon_lock) | host_mon_clr;

    // ---- replay recorder
    localparam REC_DEPTH = 256;
    localparam REC_AW = 8;
    wire [9:0]  rec_raddr;
    wire [31:0] rec_rd;
    wire        rec_rd_valid;
    wire        sram_men, sram_wen, sram_ren;
    wire [7:0]  sram_addr;
    wire [31:0] sram_din, sram_dout;
    wire [REC_AW:0] rec_count;
    wire        rec_full, rec_stopped;
    wire        rec_stream, so_strobe;
    wire [3:0]  so_data;

    // ---- monitor
    wire [7:0]  mon_fault;
    wire        mon_halt, fail_valid;
    wire [2:0]  fail_rule, fail_kind;
    wire [15:0] fail_cycle, fail_trig_cycle;
    wire [7:0]  fail_pins;


    wire all_stop  = core_halted | mon_halt;
    wire rst_n_eff = rst_n & ~host_rst;

    // Instruction memory has one port.  A host access takes it for a cycle and
    // leaves the core without its instruction for the next, so the core (with
    // the synchroniser and monitor) pauses for both.  Steps, not clocks, are
    // what the record counts, so a pause does not disturb replay.
    wire       host_mem = imem_we | imem_rd;
    reg        host_mem_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) host_mem_q <= 1'b1;
        else        host_mem_q <= host_mem;
    end
    wire       mem_stall = host_mem | host_mem_q;
    wire       ena_eff   = ena & run & ~all_stop & ~mem_stall;

    // pad value: host force_pins overrides, otherwise the pad input pin
    wire [7:0]  pin_wire = force_en ? force_pins : uio_in;

    // Two-flop synchroniser for externally driven values.  It shifts on every
    // step the monitor takes (and throughout reset, which fills it with the
    // pad value), so a run is deterministic per step.  Pins the chip drives
    // are taken from its own output registers with no added latency.
    reg  [7:0]  ext_s1, ext_s2;
    wire        sync_en = ~rst_n_eff | (ena & ~all_stop & ~mem_stall);
    always @(posedge clk) begin
        if (sync_en) begin
            ext_s1 <= pin_wire;
            ext_s2 <= ext_s1;
        end
    end
    wire [7:0]  pin_in = (oe & ~od & out_shadow)          // push-pull driven
                       | (oe &  od & out_shadow & ext_s2) // open-drain released
                       | (~oe & ext_s2);                  // input

    genvar i;
    generate
        for (i = 0; i < 8; i = i + 1) begin : pads
            assign uio_out[i] = od[i] ? 1'b0 : out_shadow[i];
            assign uio_oe[i]  = oe[i] & (od[i] ? ~out_shadow[i] : 1'b1);
        end
    endgenerate

    ws_core core (
        .clk(clk), .rst_n(rst_n_eff), .ena(ena_eff),
        .pins_sync(pin_in), .pins_wire(pin_in),
        .out_shadow(out_shadow), .oe(oe), .od(od),
        .halted(core_halted), .fault(fault), .cycle_lo(cycle_lo), .pc(pc),
        .mem_addr(core_mem_addr), .mem_we(core_mem_we), .mem_wdata(core_mem_wdata),
        .mem_rdata(mem_rdata[23:0]),
        .host_data(host_data),
        .mon_en(core_mon_en), .mon_clr(core_mon_clr),
        .emit_we(core_emit_we), .emit_val(core_emit_val),
        .rec_ev(core_rec_ev), .rec_kind(core_rec_kind), .rec_payload(core_rec_payload),
        .cycle_full(core_cycle)
    );

    ws_monitor monitor (
        .clk(clk), .rst_n(rst_n_eff), .ena(ena & ~all_stop & ~mem_stall),
        .pins(pin_in), .cycle(cycle_lo), .pc(pc),
        .mon_en(mon_en_eff), .mon_clr(mon_clr_eff),
        .rule_we(rule_we), .rule_idx(rule_idx), .rule_wsel(rule_wsel),
        .rule_data(rule_data), .rule_raddr(rule_raddr), .rule_rdata(rule_rdata),
        .fault(mon_fault), .halt_req(mon_halt),
        .fail_valid(fail_valid), .fail_rule(fail_rule), .fail_kind(fail_kind),
        .fail_cycle(fail_cycle), .fail_trig_cycle(fail_trig_cycle), .fail_pins(fail_pins)
    );

    wire [7:0] all_fault = fault | mon_fault;

    ws_rec #(.DEPTH(REC_DEPTH), .AW(REC_AW)) rec (
        .clk(clk), .rst_n(rst_n_eff), .ena(ena),
        .step(ena_eff), .ev(core_rec_ev), .kind(core_rec_kind), .payload(core_rec_payload),
        .stop(all_stop), .stop_payload({pc, all_fault}),
        .rd_addr(rec_raddr[REC_AW-1:0]), .rd_data(rec_rd), .rd_valid(rec_rd_valid),
        .sram_men(sram_men), .sram_wen(sram_wen), .sram_ren(sram_ren),
        .sram_addr(sram_addr), .sram_din(sram_din), .sram_dout(sram_dout),
        .count(rec_count), .full(rec_full), .stopped(rec_stopped),
        .stream(rec_stream), .so_data(so_data), .so_strobe(so_strobe)
    );

    // Instruction memory: 512 x 24 bits in two larger macros (the top byte of
    // the second is spare).  It is read on every cycle it is not written.
    wire        mem_wr   = imem_we | core_mem_we;
    wire [8:0]  mem_addr = imem_we ? imem_addr : imem_rd ? imem_raddr : core_mem_addr;
    wire [31:0] mem_din  = {8'h00, imem_we ? imem_wdata : core_mem_wdata};
    RM_IHPSG13_1P_512x16_c2_bm_bist imem_lo (
        .A_CLK(clk), .A_MEN(1'b1), .A_WEN(mem_wr), .A_REN(~mem_wr),
        .A_ADDR(mem_addr), .A_DIN(mem_din[15:0]), .A_DLY(1'b1),
        .A_DOUT(mem_rdata[15:0]), .A_BM(16'hFFFF),
        .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
        .A_BIST_REN(1'b0), .A_BIST_ADDR(9'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0)
    );
    RM_IHPSG13_1P_512x16_c2_bm_bist imem_hi (
        .A_CLK(clk), .A_MEN(1'b1), .A_WEN(mem_wr), .A_REN(~mem_wr),
        .A_ADDR(mem_addr), .A_DIN(mem_din[31:16]), .A_DLY(1'b1),
        .A_DOUT(mem_rdata[31:16]), .A_BM(16'hFFFF),
        .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
        .A_BIST_REN(1'b0), .A_BIST_ADDR(9'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0)
    );

    // The record buffer: two IHP 256x16 SRAM macros side by side.  The
    // instance names are referenced by MACROS and PDN_MACRO_CONNECTIONS in
    // src/config.json.
    RM_IHPSG13_1P_256x16_c2_bm_bist sram_lo (
        .A_CLK(clk), .A_MEN(sram_men), .A_WEN(sram_wen), .A_REN(sram_ren),
        .A_ADDR(sram_addr), .A_DIN(sram_din[15:0]), .A_DLY(1'b1),
        .A_DOUT(sram_dout[15:0]), .A_BM(16'hFFFF),
        .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
        .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0)
    );
    RM_IHPSG13_1P_256x16_c2_bm_bist sram_hi (
        .A_CLK(clk), .A_MEN(sram_men), .A_WEN(sram_wen), .A_REN(sram_ren),
        .A_ADDR(sram_addr), .A_DIN(sram_din[31:16]), .A_DLY(1'b1),
        .A_DOUT(sram_dout[31:16]), .A_BM(16'hFFFF),
        .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
        .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0)
    );

    ws_host host (
        .clk(clk), .rst_n(rst_n), .ena(ena),
        .sclk(host_sclk), .cs_n(host_cs_n), .mosi(host_mosi),
        .miso(uo_out[0]),
        .imem_we(imem_we), .imem_addr(imem_addr), .imem_wdata(imem_wdata),
        .imem_rd(imem_rd), .imem_raddr(imem_raddr), .imem_rdata(mem_rdata[23:0]),
        .rule_we(rule_we), .rule_idx(rule_idx), .rule_wsel(rule_wsel),
        .rule_data(rule_data), .rule_raddr(rule_raddr), .rule_rdata(rule_rdata),
        .run(run), .host_rst(host_rst), .mon_clr(host_mon_clr),
        .force_pins(force_pins), .force_en(force_en), .host_data(host_data),
        .mon_lock(mon_lock), .rec_stream(rec_stream),
        .rec_raddr(rec_raddr), .rec_rd_data(rec_rd), .rec_rd_valid(rec_rd_valid),
        .rec_stat({rec_stopped, rec_full, 11'b0, {(11-REC_AW-1){1'b0}}, rec_count}),
        .status_in({all_fault, core_halted, run, mon_en_eff, rec_full,
                    11'b0, mon_lock}),
        .cycle_in(cycle_lo), .pc_in(pc)
    );

    reg heartbeat;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) heartbeat <= 0;
        else if (ena) heartbeat <= heartbeat ^ 1'b1;
    end

    assign uo_out[1] = run;
    assign uo_out[2] = rec_stream ? so_strobe : heartbeat;
    assign uo_out[3] = (all_fault != 0);
    assign uo_out[7:4] = rec_stream ? so_data : all_fault[3:0];

endmodule

`default_nettype wire


