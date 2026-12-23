// ws_rec with a model of its SRAM that keeps one word, at an address `a` the
// solver picks: reads of any other address return anything.  What is proved for
// `a` therefore holds for every address.  See prove_recorder.py.
module recorder (
    input wire        clk, rst_n,
    input wire        stream, step, ev, stop,
    input wire [2:0]  kind,
    input wire [15:0] payload, stop_payload,
    input wire [7:0]  rd_addr, a,
    input wire [31:0] junk,
    output wire       constant, inv, ok
);
    wire        men, wen, ren, rd_valid, full, stopped, so_strobe;
    wire [7:0]  addr;
    wire [31:0] din, rd_data;
    wire [8:0]  count;
    wire [3:0]  so_data;
    reg  [31:0] dout, mem_a;
    // from inside ws_rec: a port prove_recorder.py adds to its copy
    wire        do_write, so_take, dout_ok, w_pend, wr;
    wire [7:0]  wptr, sptr, dout_addr;
    wire [31:0] wdata;
    wire [4:0]  so_left;
    wire [31:0] so_sh;
    ws_rec #(.DEPTH(256), .AW(8)) r (
        .clk(clk), .rst_n(rst_n), .ena(1'b1), .step(step), .ev(ev), .kind(kind), .payload(payload),
        .stop(stop), .stop_payload(stop_payload), .rd_addr(rd_addr), .rd_data(rd_data), .rd_valid(rd_valid),
        .sram_men(men), .sram_wen(wen), .sram_ren(ren), .sram_addr(addr), .sram_din(din), .sram_dout(dout),
        .count(count), .full(full), .stopped(stopped), .stream(stream), .so_data(so_data), .so_strobe(so_strobe),
        .probe({do_write, so_take, dout_ok, w_pend, wr, wptr, sptr, dout_addr, wdata, so_left, so_sh}));

    always @(posedge clk) begin
        if (men && wen && addr == a) mem_a <= din;
        if (men && ren) dout <= addr == a ? mem_a : junk;
    end

    // The specification: what was last written to `a`, and how much is unsent.
    reg        g_valid, dropped;
    reg [31:0] g;
    reg [8:0]  unsent;
    // A receiver as the host would build it: a nibble at each rising strobe.
    reg        strobe_q, stream_q, up;
    reg [3:0]  data_q;
    reg [7:0]  a_q;
    reg [31:0] got, sent;
    reg [4:0]  age;                       // clocks since a packet was taken, up to 31
    wire       rise = so_strobe && !strobe_q;
    always @(posedge clk) begin
        a_q <= a; stream_q <= stream; up <= 1; strobe_q <= so_strobe; data_q <= so_data;
        if (!rst_n) begin
            g_valid <= 0; g <= 0; unsent <= 0; got <= 0; sent <= 0; age <= 31; dropped <= 0;
        end else begin
            if (do_write && wptr == a) begin g_valid <= 1; g <= wdata; end
            if (wr && !do_write) dropped <= 1;
            unsent <= unsent + do_write - so_take;
            if (rise) got <= {got[27:0], so_data};
            if (so_take) begin sent <= dout; age <= 0; end
            else if (age != 31) age <= age + 1;
        end
    end
    // What is taken for granted: the first clock (`up` is 0) is in reset, and the
    // host picks the mode in reset and keeps it.  And `a` is one address.
    assign constant = up ? a == a_q && (!rst_n || stream == stream_q) : !rst_n;

    // Where the sender is, `age` clocks into a packet.
    wire [4:0]  prev     = age - 5'd1;
    wire [31:0] to_send  = sent << {age[4:1], 2'b00};
    wire [31:0] on_pins  = sent >> (6'd28 - {prev[3:1], 2'b00});
    wire [31:0] received = sent >> (6'd32 - {prev[4:1], 2'b00});
    wire [31:0] seen     = ~(32'hFFFFFFFF << {prev[4:1], 2'b00});
    wire        sending  = age <= 17
              ? so_strobe == (age >= 2 && !age[0]) && strobe_q == (age >= 3 && age[0])
                && so_sh == to_send && (age == 0 || (got & seen) == received)
                && (age == 0 || age == 17 || so_data == on_pins[3:0])
                && (age < 2 || age == 17 || age[0] || data_q == so_data)
              : !so_strobe && !strobe_q;

    wire [7:0] offset   = a - sptr;
    wire       waiting  = {1'b0, offset} < count;            // `a` holds an unsent packet
    wire       inflight = men && wen && addr == a;           // ... still on its way in
    assign inv = !up || !rst_n || (count == unsent && count <= 256 && count[7:0] == wptr - sptr
              && w_pend == wen && !(wen && ren) && men == (wen || ren)
              && (!waiting || (g_valid && (inflight ? din == g : mem_a == g)))
              && (!(dout_ok && dout_addr == a) || dout == mem_a)
              && sending && so_left == (age <= 17 ? 5'd17 - age : 5'd0)
              && (stream_q || (sptr == 0 && age == 31)) && full == dropped);
    assign ok = !up || !rst_n || (!(so_take && (count == 0 || (sptr == a && dout != g)))    // sends what was written, once
             && !(do_write && unsent == 256) && !(do_write && dropped)    // no overwriting, no gaps
             && !(rd_valid && rd_addr == a && waiting && !inflight && rd_data != g)
             && !(age == 17 && got != sent)                               // the nibbles make the word
             && !(rise && so_data != data_q));                            // and are there a clock early
endmodule
