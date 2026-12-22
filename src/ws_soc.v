`include "ws_pkg.vh"

// Core + Temporal Contract Monitor.  (Host, trace and pin pads are added by
// the Tiny Tapeout top level.)
module ws_soc (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        ena,
    input  wire [7:0]  pins_wire,
    input  wire [15:0] host_data,
    output wire [7:0]  out_shadow,
    output wire [7:0]  oe,
    output wire [7:0]  od,
    output wire        halted,
    output wire [7:0]  fault,
    output wire [15:0] cycle_lo,
    output wire [7:0]  pc,
    output wire        emit_we,
    output wire [7:0]  emit_val,
    output wire        fail_valid,
    output wire [2:0]  fail_rule,
    output wire [2:0]  fail_kind,
    output wire [15:0] fail_cycle,
    output wire [15:0] fail_trig_cycle,
    output wire [7:0]  fail_pins
);

    wire mon_en, mon_clr;
    wire mon_halt;
    wire [7:0] mon_fault;
    wire core_halted;

    // Once either side halts (program HALT or a monitor failure), both the
    // core and the monitor stop, matching the reference model's semantics.
    wire all_stop = core_halted | mon_halt;

    // Same input synchroniser as the Tiny Tapeout top (see tt_um_wirespec.v).
    reg  [7:0] ext_s1, ext_s2;
    always @(posedge clk) begin
        if (~rst_n | (ena & ~all_stop)) begin
            ext_s1 <= pins_wire;
            ext_s2 <= ext_s1;
        end
    end
    wire [7:0] pin_in = (oe & ~od & out_shadow)
                      | (oe &  od & out_shadow & ext_s2)
                      | (~oe & ext_s2);

    // Simulation-only memory with the same timing as the SRAM in the top level.
    reg  [23:0] imem [0:511];
    reg  [23:0] mem_rdata;
    wire [8:0]  mem_addr;
    wire        mem_we;
    wire [23:0] mem_wdata;
    always @(posedge clk)
        if (mem_we) imem[mem_addr] <= mem_wdata;
        else mem_rdata <= imem[mem_addr];

    ws_core core (
        .clk(clk), .rst_n(rst_n), .ena(ena & ~all_stop),
        .pins_sync(pin_in), .pins_wire(pin_in),
        .out_shadow(out_shadow), .oe(oe), .od(od),
        .halted(core_halted), .fault(fault), .cycle_lo(cycle_lo), .pc(pc),
        .mem_addr(mem_addr), .mem_we(mem_we), .mem_wdata(mem_wdata), .mem_rdata(mem_rdata),
        .host_data(host_data),
        .mon_en(mon_en), .mon_clr(mon_clr),
        .emit_we(emit_we), .emit_val(emit_val)
    );

    ws_monitor monitor (
        .clk(clk), .rst_n(rst_n), .ena(ena & ~all_stop),
        .pins(pin_in), .cycle(cycle_lo), .pc(pc),
        .mon_en(mon_en), .mon_clr(mon_clr),
        .rule_we(1'b0), .rule_idx(3'd0), .rule_wsel(2'd0), .rule_data(24'h0),
        .fault(mon_fault), .halt_req(mon_halt),
        .fail_valid(fail_valid), .fail_rule(fail_rule), .fail_kind(fail_kind),
        .fail_cycle(fail_cycle), .fail_trig_cycle(fail_trig_cycle), .fail_pins(fail_pins)
    );

    assign halted = core_halted | mon_halt;

endmodule
