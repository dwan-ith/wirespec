`timescale 1ns/1ns
`include "ws_pkg.vh"

// Core + monitor co-simulation testbench.
module tb_soc;
    reg clk = 0;
    reg rst_n = 0;
    reg ena = 1;
    reg  [7:0] external = 8'h00;
    wire [7:0] pins_wire;

    wire [7:0]  out_shadow, oe, od, fault;
    wire        halted;
    wire [15:0] cycle_lo;
    wire [7:0]  pc;
    wire        emit_we;
    wire [7:0]  emit_val;
    wire        fail_valid;
    wire [2:0]  fail_rule, fail_kind;
    wire [15:0] fail_cycle, fail_trig_cycle;
    wire [7:0]  fail_pins;

    integer max_cycles = 20000;
    integer c;

    ws_soc #(.IMEM_WORDS(128)) dut (
        .clk(clk), .rst_n(rst_n), .ena(ena),
        .pins_wire(pins_wire), .host_data(16'h0000),
        .imem_we(1'b0), .imem_addr(8'h00), .imem_wdata(24'h0),
        .out_shadow(out_shadow), .oe(oe), .od(od),
        .halted(halted), .fault(fault), .cycle_lo(cycle_lo), .pc(pc),
        .emit_we(emit_we), .emit_val(emit_val),
        .fail_valid(fail_valid), .fail_rule(fail_rule), .fail_kind(fail_kind),
        .fail_cycle(fail_cycle), .fail_trig_cycle(fail_trig_cycle), .fail_pins(fail_pins)
    );

    genvar i;
    generate
        for (i = 0; i < 8; i = i + 1) begin : pad
            wire sh = out_shadow[i];
            wire o  = oe[i];
            wire d  = od[i];
            wire e  = external[i];
            assign pins_wire[i] = o ? (d ? (sh ? e : 1'b0) : sh) : e;
        end
    endgenerate

    always #5 clk = ~clk;

    initial begin
        if (!$value$plusargs("max=%d", max_cycles)) max_cycles = 20000;
        if (!$value$plusargs("ext=%h", external)) external = 8'h00;
        $readmemh("program.hex", dut.core.imem);
        $readmemh("rules.hex", dut.monitor.rule_mem);
        @(negedge clk); rst_n = 1;
        for (c = 1; c <= max_cycles; c = c + 1) begin
            @(posedge clk);
            #1;
            if ($test$plusargs("debug"))
                $display("DBG %0d en=%b r0=%h armed=%b prev=%02x pins=%02x",
                         cycle_lo, dut.core.mon_en, dut.monitor.rule_mem[0][95],
                         dut.monitor.armed[0], dut.monitor.prev, pins_wire);
            if (fail_valid)
                $display("FAIL %0d %0d %0d %0d %0d %02x",
                         cycle_lo, fail_rule, fail_kind, fail_trig_cycle, fail_cycle, fail_pins);
            if (halted) begin
                $display("HALT %0d", cycle_lo);
                $finish;
            end
        end
        $display("HALT %0d", cycle_lo);
        $finish;
    end
endmodule
