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

    tt_um_wirespec dut (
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
            $display("ST %0d %02x %04x %04x %04x %04x %04x %04x %04x %04x %0d %0d %02x %02x %02x %02x %0d %04x %0d %b %b %b %0d %0d %0d %0d",
                dut.core.cycle, dut.pc,
                dut.core.regs[0], dut.core.regs[1], dut.core.regs[2], dut.core.regs[3],
                dut.core.regs[4], dut.core.regs[5], dut.core.regs[6], dut.core.regs[7],
                dut.core.z, dut.core.c, dut.out_shadow, dut.oe, dut.od, dut.fault,
                dut.core_halted, dut.core.delay_left, dut.core.waiting,
                dut.core.tx_full, dut.core.rx_on, dut.core.rx_full, dut.core.tx_left, dut.core.rx_left,
                dut.core.tx_cnt, dut.core.rx_cnt);
        end
    end

    // Receiver for the live record stream, sampling as a host would: a nibble
    // at each rising edge of the strobe, eight to a packet.
    reg        str_prev = 0;
    reg [31:0] str_sh = 0;
    integer    str_n = 0;
    always @(posedge clk) begin
        if (dut.rec_stream) begin
            if (uo_out[2] && !str_prev) begin
                str_sh = {str_sh[27:0], uo_out[7:4]};
                str_n = str_n + 1;
                if (str_n == 8) begin
                    $display("PKT %08x", str_sh);
                    str_n = 0;
                end
            end
            str_prev = uo_out[2];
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
    reg  [31:0] stim_ev [0:16383];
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

    // 1-Wire device (+ow) on pin 0, standard speed at 50 cycles/us.  It
    // reacts to the master: a low of >= 400 us is a bus reset, answered with a
    // presence pulse 30 us after release for 120 us; write slots are sampled
    // 30 us after the master's falling edge; after Read ROM (0x33) each
    // master falling edge starts a read slot, and a 0 bit is held low for
    // +ow_hold cycles from that edge (the spec allows 15-60 us).  Prints
    // "OWM <t>" at each master falling edge and "OWD <t> <level>" when the
    // device pulls or releases, with t counted in core steps.
    reg         ow_en = 0, ow_go = 0, ow_low = 0, ow_mprev = 0, ow_armed = 0;
    integer     ow_t = 0, ow_hold = 900, ow_state = 0, ow_fall = 0, ow_rel = 0;
    integer     ow_pres = 0, ow_cnt = 0, ow_idx = 0;
    reg  [7:0]  ow_cmd = 0;
    reg  [63:0] ow_rom = 64'h7800000be1534a28;   // family 0x28, CRC8 valid
    wire        ow_mlow = uio_oe[0] & ~uio_out[0];
    always @(negedge clk) if (ow_en) begin
        if (!ow_go && dut.ena_eff) ow_go = 1;
        if (ow_go) begin
            if (ow_mlow && !ow_mprev) begin
                ow_fall = ow_t;
                $display("OWM %0d", ow_t);
                if (ow_state == 2) ow_armed = 1;
                if (ow_state == 3 && ow_idx < 64) begin
                    if (!ow_rom[ow_idx]) begin
                        ow_low = 1; ow_rel = ow_t + ow_hold;
                        $display("OWD %0d 0", ow_t);
                    end
                    ow_idx = ow_idx + 1;
                end
            end
            if (!ow_mlow && ow_mprev && ow_t - ow_fall >= 20000) begin
                ow_state = 1; ow_pres = ow_t + 1500;
            end
            if (ow_state == 1 && ow_t == ow_pres) begin
                ow_low = 1; ow_rel = ow_t + 6000; ow_state = 2; ow_cnt = 0; ow_armed = 0;
                $display("OWD %0d 0", ow_t);
            end
            if (ow_state == 2 && ow_armed && ow_t == ow_fall + 1500) begin
                ow_cmd = {~ow_mlow, ow_cmd[7:1]};
                ow_cnt = ow_cnt + 1; ow_armed = 0;
                if (ow_cnt == 8) begin
                    ow_state = (ow_cmd == 8'h33) ? 3 : 0; ow_idx = 0;
                    $display("OWC %02x", ow_cmd);
                end
            end
            if (ow_low && ow_t == ow_rel) begin
                ow_low = 0;
                $display("OWD %0d 1", ow_t);
            end
            external = (external & 8'hFE) | {7'b0, ~ow_low};
            ow_mprev = ow_mlow;
            ow_t = ow_t + 1;
        end
    end

    // I2C controller (+i2c) on pin 0 (SCL) and pin 1 (SDA), both open-drain,
    // 100 kHz at 50 cycles/us.  One single-byte read from address byte
    // +i2c_addr (default A1): START, address, ACK bit, 8 data bits, NACK,
    // STOP.  It honours clock stretching (after releasing SCL it waits for
    // the wire to go high).  During the byte phases it checks that SDA never
    // changes while SCL is high, as a controller with bus-error detection
    // does.  Prints "I2CE t" on such an error, "I2CN t" if the address is not
    // acknowledged, "I2CR t byte" after the read, "I2CS t scl sda" when the
    // chip's drive changes.  tools/demo_i2c.py has a Python twin.
    reg        i2c_en = 0, i2c_mon = 0, i2c_err = 0, m_scl_low = 0, m_sda_low = 0;
    reg        i2c_scl_p = 1, i2c_sda_p = 1, i2c_cs_p = 0, i2c_cd_p = 0, i2c_bit;
    reg  [7:0] i2c_addr = 8'hA1, i2c_byte = 0;
    integer    i2c_t = 0, i2c_h = 250, i2c_k;
    wire       i2c_cscl = uio_oe[0] & ~uio_out[0];
    wire       i2c_csda = uio_oe[1] & ~uio_out[1];
    wire       i2c_scl = ~(i2c_cscl | m_scl_low);
    wire       i2c_sda = ~(i2c_csda | m_sda_low);
    task i2c_tick; begin
        @(negedge clk);
        if (i2c_mon && i2c_scl && i2c_scl_p && i2c_sda != i2c_sda_p && !i2c_err) begin
            i2c_err = 1;
            $display("I2CE %0d", i2c_t);
        end
        if (i2c_cscl != i2c_cs_p || i2c_csda != i2c_cd_p)
            $display("I2CS %0d %0d %0d", i2c_t, ~i2c_cscl, ~i2c_csda);
        i2c_scl_p = i2c_scl; i2c_sda_p = i2c_sda; i2c_cs_p = i2c_cscl; i2c_cd_p = i2c_csda;
        external = (external & 8'hFC) | {6'b0, ~m_sda_low, ~m_scl_low};
        i2c_t = i2c_t + 1;
    end endtask
    task i2c_wait(input integer n); integer w; begin
        for (w = 0; w < n; w = w + 1) i2c_tick;
    end endtask
    task i2c_high; begin             // release SCL, wait out any stretching
        m_scl_low = 0;
        i2c_tick;
        while (!i2c_scl) i2c_tick;
    end endtask
    task i2c_wbit(input bv); begin
        m_sda_low = ~bv; i2c_wait(i2c_h);
        i2c_high; i2c_wait(i2c_h);
        m_scl_low = 1;
    end endtask
    task i2c_rbit(output bv); begin
        m_sda_low = 0; i2c_wait(i2c_h);
        i2c_high; i2c_wait(i2c_h / 2);
        bv = i2c_sda; i2c_wait(i2c_h - i2c_h / 2);
        m_scl_low = 1;
    end endtask
    initial begin : i2c_controller
        #1;
        if (i2c_en) begin
            wait (dut.ena_eff === 1'b1);
            i2c_wait(1000);
            m_sda_low = 1; i2c_wait(i2c_h);          // START
            m_scl_low = 1; i2c_mon = 1;
            for (i2c_k = 7; i2c_k >= 0; i2c_k = i2c_k - 1) i2c_wbit(i2c_addr[i2c_k]);
            i2c_rbit(i2c_bit);
            if (i2c_bit) $display("I2CN %0d", i2c_t);
            else begin
                for (i2c_k = 7; i2c_k >= 0; i2c_k = i2c_k - 1) begin
                    i2c_rbit(i2c_bit); i2c_byte[i2c_k] = i2c_bit;
                end
                i2c_wbit(1);                          // NACK: last byte
                $display("I2CR %0d %02x", i2c_t, i2c_byte);
            end
            i2c_mon = 0;                              // STOP
            m_sda_low = 1; i2c_wait(i2c_h);
            i2c_high; i2c_wait(i2c_h);
            m_sda_low = 0;
            forever i2c_tick;
        end
    end

    // SPI controller (+spi), mode 0, on pins 0 SCLK, 1 MOSI, 2 CS_N (chip
    // inputs) and 3 MISO (chip output).  Half period +spi_half cycles
    // (default 25: 1 MHz).  CS falls, then 16 clocks: command byte +spi_cmd
    // (default 9F) out on MOSI, then a response byte in on MISO, sampled
    // on each rising edge.  Prints "SPIR t byte" and "SPIO t level" when the
    // chip's MISO changes.  tools/demo_spi.py has a Python twin.
    reg        spi_en = 0, s_sclk = 0, s_mosi = 0, s_cs_n = 1, spi_mp = 1, spi_bit;
    reg  [7:0] spi_cmd = 8'h9F, spi_rx = 0;
    integer    spi_t = 0, spi_h = 25, spi_k;
    task spi_tick; begin
        @(negedge clk);
        if (uio_out[3] != spi_mp) $display("SPIO %0d %0d", spi_t, uio_out[3]);
        spi_mp = uio_out[3];
        external = (external & 8'hF8) | {5'b0, s_cs_n, s_mosi, s_sclk};
        spi_t = spi_t + 1;
    end endtask
    task spi_wait(input integer n); integer w; begin
        for (w = 0; w < n; w = w + 1) spi_tick;
    end endtask
    initial begin : spi_controller
        #1;
        if (spi_en) begin
            wait (dut.ena_eff === 1'b1);
            spi_wait(500);
            s_cs_n = 0; spi_wait(spi_h);
            for (spi_k = 15; spi_k >= 0; spi_k = spi_k - 1) begin
                s_mosi = (spi_k >= 8) ? spi_cmd[spi_k - 8] : 1'b0;
                spi_wait(spi_h);
                s_sclk = 1; spi_tick;
                spi_bit = uio_out[3];
                if (spi_k < 8) spi_rx[spi_k] = spi_bit;
                spi_wait(spi_h - 1);
                s_sclk = 0;
            end
            spi_wait(spi_h);
            s_cs_n = 1;
            $display("SPIR %0d %02x", spi_t, spi_rx);
            forever spi_tick;
        end
    end

    // Pin-trace stream for the independent decoders: every pad change while
    // the core is running, tagged with the core cycle.
    reg [7:0] trace_prev = 8'h00;
    always @(posedge clk) begin
        if (dut.ena && dut.run && dut.pin_wire != trace_prev)
            $display("EDGE %0d %02x", dut.core.cycle - 1, dut.pin_wire);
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
        if ($test$plusargs("ow")) begin
            ow_en = 1;
            if (!$value$plusargs("ow_hold=%d", ow_hold)) ow_hold = 900;
        end
        if ($test$plusargs("i2c")) begin
            i2c_en = 1;
            if (!$value$plusargs("i2c_addr=%h", i2c_addr)) i2c_addr = 8'hA1;
        end
        if ($test$plusargs("spi")) begin
            spi_en = 1;
            if (!$value$plusargs("spi_half=%d", spi_h)) spi_h = 25;
            if (!$value$plusargs("spi_cmd=%h", spi_cmd)) spi_cmd = 8'h9F;
        end
        if ($test$plusargs("stim")) begin
            stim_file = 1;
            $readmemh("stim.hex", stim_ev);
            for (c = 0; c < 16384; c = c + 1) if (stim_ev[c] !== 32'hxxxxxxxx) stim_n = c + 1;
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
