`timescale 1ns/1ns

// Tiny Tapeout top-level co-simulation.  A command list is read from
// host_cmds.hex (one 24-bit command per line); each 48-bit SPI transaction is
// executed and its 24-bit response printed as "RESP <index> <hex>".
module tb_top;
    reg clk = 0;
    reg rst_n = 0;
    reg ena = 1;

    reg  [7:0] external = 8'h00;     // idle levels of input/open pins
    wire [7:0] ui_in;
    wire [7:0] uo_out;
    wire [7:0] uio_in;
    wire [7:0] uio_out, uio_oe;

    genvar gi;
    generate
        for (gi = 0; gi < 8; gi = gi + 1) begin : padgen
            assign uio_in[gi] = uio_oe[gi] ? uio_out[gi] : external[gi];
        end
    endgenerate

    reg host_sclk = 0, host_mosi = 0, host_cs_n = 1;
    wire host_miso = uo_out[0];
    assign ui_in = {5'b00000, host_cs_n, host_mosi, host_sclk};

    reg [23:0] cmds [0:4095];
    integer n_cmds = 0;
    integer i, b, c;
    reg [23:0] rsp;

    tt_um_wirespec #(.IMEM_WORDS(128)) dut (
        .ui_in(ui_in), .uo_out(uo_out),
        .uio_in(uio_in), .uio_out(uio_out), .uio_oe(uio_oe),
        .ena(ena), .clk(clk), .rst_n(rst_n)
    );

    always #5 clk = ~clk;

`ifdef WS_SIM
    // Replay check: one "ST" line per executed core cycle with the full
    // architectural state, so wirespec/replay.py can be compared against it.
    reg dump_state = 0;
    reg step_next = 0;
    always @(negedge clk) step_next <= dut.ena_eff;
    always @(posedge clk) begin
        if (dump_state && step_next) begin
            #1;
            $display("ST %0d %02x %04x %04x %04x %04x %04x %04x %04x %04x %0d %0d %02x %02x %02x %02x %0d %03x %0d",
                dut.core.cycle, dut.pc,
                dut.core.regs[0], dut.core.regs[1], dut.core.regs[2], dut.core.regs[3],
                dut.core.regs[4], dut.core.regs[5], dut.core.regs[6], dut.core.regs[7],
                dut.core.z, dut.core.c, dut.out_shadow, dut.oe, dut.od, dut.fault,
                dut.core_halted, dut.core.delay_left, dut.core.waiting);
        end
    end

    // Black-box input stimulus: a seeded random pattern on the pins in
    // +smask, changed every +speriod clocks on the falling edge.  The replay
    // never sees this; it only sees what the chip recorded.
    integer stim_seed = 0;
    integer stim_period = 0;
    reg [7:0] stim_mask = 8'h00;
    integer stim_t = 0;
    always @(negedge clk) begin
        if (stim_period > 0) begin
            stim_t = stim_t + 1;
            if (stim_t >= stim_period) begin
                stim_t = 0;
                external = (external & ~stim_mask) | ($random(stim_seed) & stim_mask);
                if ($random(stim_seed) % 3 == 0) stim_t = stim_period / 2;
            end
        end
    end

    // Waveform stimulus (+stim): stim.hex holds 32-bit events {delay[31:8],
    // value[7:0]}; after the core first runs, wait `delay` clocks, then put
    // `value` on the pins in +smask.  Used for protocol demos (a UART sender).
    reg  [31:0] stim_ev [0:2047];
    integer     stim_n = 0, stim_i = 0, stim_wait = -1;
    reg         stim_file = 0, stim_go = 0;
    always @(negedge clk) begin
        if (stim_file) begin
            if (!stim_go && dut.ena_eff) begin
                stim_go = 1;
                if (stim_n > 0) stim_wait = stim_ev[0][31:8];
            end
            if (stim_go && stim_i < stim_n) begin
                if (stim_wait <= 0) begin
                    external = (external & ~stim_mask) | (stim_ev[stim_i][7:0] & stim_mask);
                    stim_i = stim_i + 1;
                    if (stim_i < stim_n) stim_wait = stim_ev[stim_i][31:8];
                end
                stim_wait = stim_wait - 1;
            end
        end
    end

    // Pin-trace stream for the independent decoders: every pad change while
    // the core is running, tagged with the core cycle.
    reg [7:0] trace_prev = 8'h00;
    always @(posedge clk) begin
        if (dut.ena && dut.run && dut.pin_wire != trace_prev)
            $display("EDGE %0d %02x", dut.cycle_lo, dut.pin_wire);
        trace_prev <= dut.pin_wire;
    end
`endif

    // SPI mode 0: MSB first, command then response, four clk per half period so
    // the clk-domain synchroniser sees a clean edge.
    task spi_xfer;
        input  [23:0] cmd;
        output [23:0] get;
        integer k;
        begin
            host_cs_n = 0;
            repeat (4) @(posedge clk);
            for (k = 23; k >= 0; k = k - 1) begin
                host_mosi = cmd[k];
                host_sclk = 1;
                repeat (4) @(posedge clk);
                host_sclk = 0;
                repeat (4) @(posedge clk);
            end
            for (k = 23; k >= 0; k = k - 1) begin
                host_sclk = 1;
                get[k] = host_miso;
                repeat (4) @(posedge clk);
                host_sclk = 0;
                repeat (4) @(posedge clk);
            end
            host_cs_n = 1;
            repeat (6) @(posedge clk);
        end
    endtask

    initial begin
        if (!$value$plusargs("ext=%h", external)) external = 8'h00;
`ifdef WS_SIM
        if ($test$plusargs("state")) dump_state = 1;
        if (!$value$plusargs("seed=%d", stim_seed)) stim_seed = 1;
        if (!$value$plusargs("speriod=%d", stim_period)) stim_period = 0;
        if (!$value$plusargs("smask=%h", stim_mask)) stim_mask = 8'h00;
        if ($test$plusargs("stim")) begin
            stim_file = 1;
            $readmemh("stim.hex", stim_ev);
            for (c = 0; c < 2048; c = c + 1) if (stim_ev[c] !== 32'hxxxxxxxx) stim_n = c + 1;
        end
`endif
        $readmemh("host_cmds.hex", cmds);
        for (c = 0; c < 4096; c = c + 1) if (cmds[c] !== 24'hxxxxxx) n_cmds = c + 1;

        repeat (4) @(posedge clk);
        rst_n = 1;
        repeat (4) @(posedge clk);

        for (i = 0; i < n_cmds; i = i + 1) begin
            spi_xfer(cmds[i], rsp);
            $display("RESP %0d %06x", i, rsp);
        end
        $display("DONE");
`ifdef WS_SIM
        if ($test$plusargs("mdbg")) begin
            $display("MDBG rule0lo=%06x monen=%b corefault=%02x monfault=%02x halt=%b pc=%02x cyc=%0d",
                     dut.monitor.rule_mem[0][23:0], dut.core.mon_en, dut.fault, dut.mon_fault,
                     dut.core_halted, dut.pc, dut.cycle_lo);
            $display("MDBG fail valid=%b rule=%0d kind=%0d pins=%02x",
                     dut.fail_valid, dut.fail_rule, dut.fail_kind, dut.fail_pins);
        end
`endif
        $finish;
    end
endmodule
