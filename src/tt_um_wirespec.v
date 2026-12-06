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
//   uio[7:0]  eight protocol pins (push-pull / open-drain, bidirectional)
module tt_um_wirespec #(
    parameter IMEM_WORDS = 128
) (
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
    wire        run, host_rst, host_mon_clr, trace_clear, trace_pop;
    wire [7:0]  force_pins;
    wire        force_en;
    wire [15:0] host_data;
    wire        mon_lock;

    // ---- instruction store
    wire        imem_we;
    wire [7:0]  imem_addr, imem_raddr;
    wire [23:0] imem_wdata, imem_rdata;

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
    localparam REC_DEPTH = 32;
    localparam REC_AW = 5;
    wire [9:0]  rec_raddr;
    wire [31:0] rec_rd;
    wire [REC_AW:0] rec_count;
    wire        rec_full, rec_stopped;

    // ---- monitor
    wire [7:0]  mon_fault;
    wire        mon_halt, fail_valid;
    wire [2:0]  fail_rule, fail_kind;
    wire [15:0] fail_cycle, fail_trig_cycle;
    wire [7:0]  fail_pins;

    // ---- trace
    wire [39:0] trace_rd;
    wire [5:0]  trace_count;
    wire        trace_overflow;

    wire all_stop  = core_halted | mon_halt;
    wire rst_n_eff = rst_n & ~host_rst;
    wire ena_eff   = ena & run & ~all_stop;

    // pad value: host force_pins overrides, otherwise the pad input pin
    wire [7:0]  pin_wire = force_en ? force_pins : uio_in;
    wire [7:0]  pin_in   = pin_wire;

    genvar i;
    generate
        for (i = 0; i < 8; i = i + 1) begin : pads
            assign uio_out[i] = od[i] ? 1'b0 : out_shadow[i];
            assign uio_oe[i]  = oe[i] & (od[i] ? ~out_shadow[i] : 1'b1);
        end
    endgenerate

    ws_core #(.IMEM_WORDS(IMEM_WORDS)) core (
        .clk(clk), .rst_n(rst_n_eff), .ena(ena_eff),
        .pins_sync(pin_in), .pins_wire(pin_wire),
        .out_shadow(out_shadow), .oe(oe), .od(od),
        .halted(core_halted), .fault(fault), .cycle_lo(cycle_lo), .pc(pc),
        .imem_we(imem_we), .imem_addr(imem_addr), .imem_wdata(imem_wdata),
        .imem_raddr(imem_raddr), .imem_rdata(imem_rdata),
        .host_data(host_data),
        .mon_en(core_mon_en), .mon_clr(core_mon_clr),
        .emit_we(core_emit_we), .emit_val(core_emit_val),
        .rec_ev(core_rec_ev), .rec_kind(core_rec_kind), .rec_payload(core_rec_payload),
        .cycle_full(core_cycle)
    );

    ws_monitor monitor (
        .clk(clk), .rst_n(rst_n_eff), .ena(ena & ~all_stop),
        .pins(pin_wire), .cycle(cycle_lo), .pc(pc),
        .mon_en(mon_en_eff), .mon_clr(mon_clr_eff),
        .rule_we(rule_we), .rule_idx(rule_idx), .rule_wsel(rule_wsel),
        .rule_data(rule_data), .rule_raddr(rule_raddr), .rule_rdata(rule_rdata),
        .fault(mon_fault), .halt_req(mon_halt),
        .fail_valid(fail_valid), .fail_rule(fail_rule), .fail_kind(fail_kind),
        .fail_cycle(fail_cycle), .fail_trig_cycle(fail_trig_cycle), .fail_pins(fail_pins)
    );

    // ---- trace push: monitor failure > EMIT > pin edge
    reg [7:0] prev_pins;
    wire edge_det = (pin_wire != prev_pins);
    reg  trace_push;
    reg  [7:0] trace_event;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prev_pins <= 8'h00;
        end else if (ena) begin
            prev_pins <= pin_wire;
        end
    end
    always @* begin
        if (fail_valid) begin
            trace_push = 1'b1; trace_event = 8'h03;   // monitor
        end else if (core_emit_we) begin
            trace_push = 1'b1; trace_event = 8'h01;   // emit
        end else if (edge_det) begin
            trace_push = 1'b1; trace_event = 8'h02;   // edge
        end else begin
            trace_push = 1'b0; trace_event = 8'h00;
        end
    end

    wire [39:0] trace_push_data = {cycle_lo, pin_wire, trace_event, pc};

    ws_trace trace (
        .clk(clk), .rst_n(rst_n_eff), .ena(ena),
        .clear(trace_clear), .push(trace_push), .push_data(trace_push_data),
        .rd_data(trace_rd), .rd_pop(trace_pop),
        .count(trace_count), .overflow(trace_overflow)
    );

    wire [7:0] all_fault = fault | mon_fault;

    ws_rec #(.DEPTH(REC_DEPTH), .AW(REC_AW)) rec (
        .clk(clk), .rst_n(rst_n_eff), .ena(ena),
        .step(ena_eff), .ev(core_rec_ev), .kind(core_rec_kind), .payload(core_rec_payload),
        .stop(all_stop), .stop_payload({pc, all_fault}),
        .rd_addr(rec_raddr[REC_AW-1:0]), .rd_data(rec_rd),
        .count(rec_count), .full(rec_full), .stopped(rec_stopped)
    );

    ws_host host (
        .clk(clk), .rst_n(rst_n), .ena(ena),
        .sclk(host_sclk), .cs_n(host_cs_n), .mosi(host_mosi),
        .miso(uo_out[0]),
        .imem_we(imem_we), .imem_addr(imem_addr), .imem_wdata(imem_wdata),
        .imem_raddr(imem_raddr), .imem_rdata(imem_rdata),
        .rule_we(rule_we), .rule_idx(rule_idx), .rule_wsel(rule_wsel),
        .rule_data(rule_data), .rule_raddr(rule_raddr), .rule_rdata(rule_rdata),
        .run(run), .host_rst(host_rst), .mon_clr(host_mon_clr),
        .trace_clear(trace_clear), .trace_pop(trace_pop),
        .force_pins(force_pins), .force_en(force_en), .host_data(host_data),
        .mon_lock(mon_lock),
        .rec_raddr(rec_raddr), .rec_rd_data(rec_rd),
        .rec_stat({rec_stopped, rec_full, 11'b0, {(11-REC_AW-1){1'b0}}, rec_count}),
        .status_in({all_fault, core_halted, run, mon_en_eff, trace_overflow,
                    trace_count, 5'b0, mon_lock}),
        .trace_rd_data(trace_rd), .cycle_in(cycle_lo), .pc_in(pc)
    );

    reg heartbeat;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) heartbeat <= 0;
        else if (ena) heartbeat <= heartbeat ^ 1'b1;
    end

    assign uo_out[1] = run;
    assign uo_out[2] = heartbeat;
    assign uo_out[3] = (all_fault != 0);
    assign uo_out[7:4] = all_fault[3:0];

endmodule

`default_nettype wire


