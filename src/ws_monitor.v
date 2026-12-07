// Temporal Contract Monitor (TCM).  Eight independent rules, each 96 bits,
// stored four 24-bit words per rule.  Bit layout is shared with
// wirespec/monitor.py.  The reference semantics live in wirespec/model.py
// _monitor_step.
//
// Each rule is evaluated by its own ws_mon_rule instance.  The parent only
// stores the rule words, the pin history, the chain stage and the registered
// failure record.  This keeps every sequential block small so that synthesis
// and ABC stay tractable.
module ws_monitor (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        ena,
    input  wire [7:0]  pins,        // pins_wire
    input  wire [15:0] cycle,
    input  wire [7:0]  pc,
    input  wire        mon_en,
    input  wire        mon_clr,
    input  wire        rule_we,
    input  wire [2:0]  rule_idx,
    input  wire [1:0]  rule_wsel,
    input  wire [23:0] rule_data,
    input  wire [4:0]  rule_raddr,
    output wire [23:0] rule_rdata,
    output reg  [7:0]  fault,
    output reg         halt_req,
    output reg         fail_valid,
    output reg  [2:0]  fail_rule,
    output reg  [2:0]  fail_kind,
    output reg  [15:0] fail_cycle,
    output reg  [15:0] fail_trig_cycle,
    output reg  [7:0]  fail_pins
);

    localparam RULE_COUNT = 6;
    localparam HIST = 4;              // pre_delay 0..3

    reg [95:0] rule_mem [0:RULE_COUNT-1];
    reg [7:0]  prev;
    reg [7:0]  hist [0:HIST-1];
    reg [3:0]  chain_stage;

    wire        armed [0:RULE_COUNT-1];
    wire [15:0] trig_cyc [0:RULE_COUNT-1];
    wire [7:0]  trig_pins [0:RULE_COUNT-1];
    wire [15:0] hcycle [0:RULE_COUNT-1];
    wire        rule_pass [0:RULE_COUNT-1];
    wire        rule_fail [0:RULE_COUNT-1];
    wire [2:0]  rule_kind [0:RULE_COUNT-1];

    assign rule_rdata = (rule_raddr[4:2] < RULE_COUNT)
                      ? rule_mem[rule_raddr[4:2]][rule_raddr[1:0]*24 +: 24] : 24'h0;

    // ---------------------------------------------------------- chain length
    reg [3:0] chainlen;
    integer k;
    always @* begin
        chainlen = 4'd0;
        for (k = 0; k < RULE_COUNT; k = k + 1) begin
            if (rule_mem[k][75] &&
                ({1'b0, rule_mem[k][74:72]} + 4'd1) > chainlen)
                chainlen = {1'b0, rule_mem[k][74:72]} + 4'd1;
        end
    end

    // ------------------------------------------------------- history packing
    wire [8*HIST-1:0] hist_packed;
    assign hist_packed = {hist[3], hist[2], hist[1], hist[0]};

    // ------------------------------------------------------------ rule units
    genvar gi;
    generate
        for (gi = 0; gi < RULE_COUNT; gi = gi + 1) begin : R
            wire handoff_in;
            if (gi == 0) begin : first
                assign handoff_in = 1'b0;
            end else begin : later
                assign handoff_in = rule_pass[gi-1] && rule_mem[gi-1][76];
            end
            wire hit_unused;

            ws_mon_rule u (
                .clk(clk), .rst_n(rst_n), .ena(ena),
                .mon_en(mon_en), .mon_clr(mon_clr),
                .pins(pins), .prev(prev), .cycle(cycle),
                .rule(rule_mem[gi]),
                .chain_stage(chain_stage), .chainlen(chainlen),
                .hist_packed(hist_packed), .handoff_in(handoff_in),
                .armed(armed[gi]), .trig_cyc(trig_cyc[gi]),
                .trig_pins(trig_pins[gi]), .hcycle(hcycle[gi]),
                .hit(hit_unused),
                .pass(rule_pass[gi]), .fail(rule_fail[gi]),
                .fail_kind(rule_kind[gi])
            );
        end
    endgenerate

    // ---------------------------------------------------- chain stage update
    // Walk rules in index order so that a later pass/fail wins, matching the
    // sequential rule loop in the reference model.
    reg [3:0] next_chain;
    integer ck;
    always @* begin
        next_chain = chain_stage;
        for (ck = 0; ck < RULE_COUNT; ck = ck + 1) begin
            if (rule_fail[ck] && rule_mem[ck][75])
                next_chain = 4'd0;
            if (rule_pass[ck] && rule_mem[ck][75])
                next_chain = ({1'b0, rule_mem[ck][74:72]} + 4'd1 >= chainlen)
                             ? 4'd0
                             : {1'b0, rule_mem[ck][74:72]} + 4'd1;
        end
    end

    // ---------------------------------------------------- failure priority
    // The model's rule loop lets the highest-index failing rule win.
    reg        sel_any;
    reg [2:0]  sel_rule;
    reg [2:0]  sel_kind;
    reg [15:0] sel_trig;
    integer fi;
    always @* begin
        sel_any  = 1'b0;
        sel_rule = 3'd0;
        sel_kind = 3'd0;
        sel_trig = 16'd0;
        for (fi = 0; fi < RULE_COUNT; fi = fi + 1) begin
            if (rule_fail[fi]) begin
                sel_any  = 1'b1;
                sel_rule = fi[2:0];
                sel_kind = rule_kind[fi];
                sel_trig = trig_cyc[fi];
            end
        end
    end

    integer hk;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prev <= 8'h00;
            for (hk = 0; hk < HIST; hk = hk + 1) hist[hk] <= 8'h00;
            chain_stage <= 4'd0;
            fault <= 8'h00; halt_req <= 1'b0; fail_valid <= 1'b0;
            fail_rule <= 3'd0; fail_kind <= 3'd0; fail_cycle <= 16'd0;
            fail_trig_cycle <= 16'd0; fail_pins <= 8'd0;
        end else if (ena) begin
            fail_valid <= 1'b0;
            if (rule_we && rule_idx < RULE_COUNT)
                rule_mem[rule_idx][rule_wsel*24 +: 24] <= rule_data;
            if (mon_clr)
                fault <= 8'h00;

            if (sel_any) begin
                fault[2] <= 1'b1;
                fail_valid <= 1'b1;
                fail_rule <= sel_rule;
                fail_kind <= sel_kind;
                fail_cycle <= cycle;
                fail_trig_cycle <= sel_trig;
                fail_pins <= pins;
                if (rule_mem[sel_rule][82:81] == 2'd1)
                    halt_req <= 1'b1;
`ifdef WS_SIM
                if ($test$plusargs("mdbg"))
                    $display("FAILDBG i=%0d kind=%0d cyc=%0d trigcyc=%0d pins=%02x mode=%0d",
                             sel_rule, sel_kind, cycle, sel_trig, pins,
                             rule_mem[sel_rule][94:93]);
`endif
            end

            chain_stage <= next_chain;
            prev <= pins;
            for (hk = 0; hk < HIST-1; hk = hk + 1) hist[hk] <= hist[hk + 1];
            hist[HIST-1] <= pins;
        end
    end

endmodule
