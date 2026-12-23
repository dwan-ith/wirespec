// Two copies of the core with the same program and the same steps, but each
// with its own pins and its own host mailbox.  `same_record` says that both
// report the same event to the replay recorder this cycle.  See prove.py.
module two_cores (
    input wire        clk, rst_n, ena,
    input wire [23:0] mem_rdata,            // one memory: its port is proved equal
    input wire [7:0]  a_pins, b_pins,
    input wire [15:0] a_host, b_host,
    output wire       same_record, same_outputs
);
    wire        a_ev, b_ev, a_we, b_we;
    wire [2:0]  a_kind, b_kind;
    wire [15:0] a_pay, b_pay;
    wire [8:0]  a_addr, b_addr;
    wire [23:0] a_wd, b_wd;

    // every other output of the core: {out_shadow, oe, od, halted, fault,
    // cycle_lo, pc, mon_en, mon_clr, emit_we, emit_val, cycle_full}
    wire [99:0] a_out, b_out;

    ws_core a (.clk(clk), .rst_n(rst_n), .ena(ena), .pins_sync(a_pins), .pins_wire(a_pins),
               .host_data(a_host), .mem_rdata(mem_rdata), .mem_addr(a_addr), .mem_we(a_we),
               .mem_wdata(a_wd), .rec_ev(a_ev), .rec_kind(a_kind), .rec_payload(a_pay),
               .out_shadow(a_out[99:92]), .oe(a_out[91:84]), .od(a_out[83:76]), .halted(a_out[75]),
               .fault(a_out[74:67]), .cycle_lo(a_out[66:51]), .pc(a_out[50:43]), .mon_en(a_out[42]),
               .mon_clr(a_out[41]), .emit_we(a_out[40]), .emit_val(a_out[39:32]), .cycle_full(a_out[31:0]));
    ws_core b (.clk(clk), .rst_n(rst_n), .ena(ena), .pins_sync(b_pins), .pins_wire(b_pins),
               .host_data(b_host), .mem_rdata(mem_rdata), .mem_addr(b_addr), .mem_we(b_we),
               .mem_wdata(b_wd), .rec_ev(b_ev), .rec_kind(b_kind), .rec_payload(b_pay),
               .out_shadow(b_out[99:92]), .oe(b_out[91:84]), .od(b_out[83:76]), .halted(b_out[75]),
               .fault(b_out[74:67]), .cycle_lo(b_out[66:51]), .pc(b_out[50:43]), .mon_en(b_out[42]),
               .mon_clr(b_out[41]), .emit_we(b_out[40]), .emit_val(b_out[39:32]), .cycle_full(b_out[31:0]));

    // The recorder looks only when the core steps.
    assign same_record = !ena || (a_ev == b_ev && (!a_ev || (a_kind == b_kind && a_pay == b_pay)));
    assign same_outputs = a_out == b_out && a_addr == b_addr && a_we == b_we && (!a_we || a_wd == b_wd);
endmodule
