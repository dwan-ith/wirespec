`timescale 1ns/1ns
`include "ws_pkg.vh"

// Core-only co-simulation testbench.  It loads a WS-24 program from
// program.hex, runs it, and prints one trace line per cycle so the Python
// model can be diffed against it.
module tb_core;
    reg clk = 0;
    reg rst_n = 0;
    reg ena = 1;

    reg  [7:0] external = 8'h00;   // driven pad value of input pins
    wire [7:0] pins_wire;
    wire [7:0] pins_sync = pins_wire;

    wire [7:0] out_shadow, oe, od;
    wire halted;
    wire [7:0] fault;
    wire [15:0] cycle_lo;
    wire [7:0] pc;
    wire mon_en, mon_clr, emit_we;
    wire [7:0] emit_val;

    integer max_cycles = 20000;
    integer c;

    reg  [23:0] imem [0:511];
    reg  [23:0] mem_rdata;
    wire [8:0]  mem_addr;
    wire        mem_we;
    wire [23:0] mem_wdata;
    always @(posedge clk)
        if (mem_we) imem[mem_addr] <= mem_wdata;
        else mem_rdata <= imem[mem_addr];

    ws_core dut (
        .clk(clk), .rst_n(rst_n), .ena(ena),
        .pins_sync(pins_sync), .pins_wire(pins_wire),
        .out_shadow(out_shadow), .oe(oe), .od(od),
        .halted(halted), .fault(fault), .cycle_lo(cycle_lo), .pc(pc),
        .mem_addr(mem_addr), .mem_we(mem_we), .mem_wdata(mem_wdata), .mem_rdata(mem_rdata),
        .host_data(16'h0000),
        .mon_en(mon_en), .mon_clr(mon_clr),
        .emit_we(emit_we), .emit_val(emit_val)
    );

    // Pad value: mirrored from wirespec/model.py _compute_wire.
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
        $readmemh("program.hex", imem);
        repeat (2) @(negedge clk);   // the memory needs a clock to fetch word 0
        rst_n = 1;
        $display("CYC pc os oe od wire halt fault");
        for (c = 1; c <= max_cycles; c = c + 1) begin
            @(posedge clk);
            #1;
            $display("%0d %02x %02x %02x %02x %02x %0d %02x",
                     c, pc, out_shadow, oe, od, pins_wire, halted, fault);
            if (halted) begin
                @(posedge clk); #1;
                $display("%0d %02x %02x %02x %02x %02x %0d %02x",
                         c + 1, pc, out_shadow, oe, od, pins_wire, halted, fault);
                $finish;
            end
        end
        $finish;
    end
endmodule
