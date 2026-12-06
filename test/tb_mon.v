`timescale 1ns/1ns
module tb_mon;
    reg clk = 0;
    reg rst_n = 0;
    reg ena = 1;
    reg [7:0] pins = 8'h00;
    reg [15:0] cyc = 0;

    wire [7:0]  fault;
    wire        halt_req, fail_valid;
    wire [2:0]  fail_rule, fail_kind;
    wire [15:0] fail_cycle, fail_trig_cycle;
    wire [7:0]  fail_pins;
    integer n;

    ws_monitor dut (
        .clk(clk), .rst_n(rst_n), .ena(ena), .pins(pins), .cycle(cyc), .pc(8'h0),
        .mon_en(1'b1), .mon_clr(1'b0),
        .rule_we(1'b0), .rule_idx(3'd0), .rule_wsel(2'd0), .rule_data(24'h0),
        .fault(fault), .halt_req(halt_req), .fail_valid(fail_valid),
        .fail_rule(fail_rule), .fail_kind(fail_kind),
        .fail_cycle(fail_cycle), .fail_trig_cycle(fail_trig_cycle),
        .fail_pins(fail_pins)
    );

    always #5 clk = ~clk;

    task step_pins;
        input [7:0] v;
        begin
            @(negedge clk); pins = v; cyc = cyc + 1;
            @(posedge clk); #1;
            $display("cyc=%0d prev=%02x pins=%02x armed=%b failv=%b kind=%0d rm0=%h",
                     cyc, dut.prev, dut.pins, dut.armed[0], fail_valid, fail_kind,
                     dut.rule_mem[0]);
        end
    endtask

    initial begin
        $readmemh("rules.hex", dut.rule_mem);
        @(negedge clk); rst_n = 1;
        step_pins(8'h00);
        step_pins(8'h00);
        step_pins(8'h00);
        step_pins(8'h00);
        step_pins(8'h02);
        step_pins(8'h02);
        step_pins(8'h02);
        step_pins(8'h03);
        step_pins(8'h03);
        step_pins(8'h03);
        $finish;
    end
endmodule
