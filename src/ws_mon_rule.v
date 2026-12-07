// One Temporal Contract Monitor rule.
//
// Splitting the eight rules into separate instances keeps each sequential
// always-block small, which avoids the synthesis blow-up caused by a single
// 8x-unrolled priority network.  Semantics match wirespec/model.py
// _monitor_step and the original monolithic implementation.
module ws_mon_rule (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        ena,
    input  wire        mon_en,
    input  wire        mon_clr,
    input  wire [7:0]  pins,
    input  wire [7:0]  prev,
    input  wire [15:0] cycle,
    input  wire [95:0] rule,
    input  wire [3:0]  chain_stage,
    input  wire [3:0]  chainlen,
    input  wire [31:0] hist_packed,    // hist[3] newest, hist[0] oldest
    input  wire        handoff_in,
    // state (exposed for debug and for the fail-priority encoder)
    output reg         armed,
    output reg  [15:0] trig_cyc,
    output reg  [7:0]  trig_pins,
    output reg  [15:0] hcycle,
    // combinational results
    output wire        hit,
    output wire        pass,
    output wire        fail,
    output wire [2:0]  fail_kind
);

    wire        en           = rule[95];
    wire [1:0]  mode         = rule[94:93];
    wire [1:0]  trig_edge    = rule[92:91];
    wire [7:0]  trig_mask    = rule[90:83];
    wire [1:0]  action       = rule[82:81];
    wire [3:0]  pre_delay    = rule[80:77];
    wire        chain_next   = rule[76];
    wire        stage_valid  = rule[75];
    wire [2:0]  rule_stage   = rule[74:72];
    wire [2:0]  exp_pol      = rule[71:69];
    wire [7:0]  exp_mask     = rule[68:61];
    wire        qual_en      = rule[60];
    wire [7:0]  qual_mask    = rule[58:51];
    wire [7:0]  qual_val     = rule[47:40];
    wire [7:0]  pre_mask     = rule[39:32];
    wire [7:0]  pre_val      = rule[31:24];
    wire [11:0] win_min      = rule[23:12];
    wire [11:0] win_max      = rule[11:0];

    wire        handoff_only = stage_valid && (rule_stage != 3'd0);
    wire        gated        = en &&
                               !(stage_valid && (chain_stage != {1'b0, rule_stage}));
    wire        same_cycle   = armed && (hcycle == cycle);
    wire        evaluate     = ena && mon_en && !mon_clr &&
                               gated && !handoff_in && !same_cycle;

    // ---- trigger
    wire [7:0]  tchg = (prev ^ pins) & trig_mask;
    wire        trig_hit = (trig_edge == 2'd0) ? (tchg != 0) :
                           (trig_edge == 2'd1) ? ((pins & tchg) != 0) :
                                                 ((prev & tchg) != 0);
    wire        trig_accept = evaluate && trig_hit && !handoff_only;

    // ---- qualifier / pre-delay history
    // pre_delay is 0..3 (the field is 4 bits; the top bits must be zero).
    wire [7:0]  pre_old = hist_packed[(2'd3 - pre_delay[1:0]) * 8 +: 8];
    wire        qual_bad = qual_en &&
                           ((pins & qual_mask) != (qual_val & qual_mask));
    wire        pre_bad  = (pre_mask != 0) &&
                           ((pre_old & pre_mask) != (pre_val & pre_mask));
    wire        set_armed = trig_accept && !qual_bad && !pre_bad;

    // ---- expectation logic (from a previous trigger)
    wire [15:0] delta = cycle - trig_cyc;
    wire [7:0]  ed_chg = (prev ^ pins) & exp_mask;
    wire        exp_edge = (ed_chg != 0) &&
                           ((exp_pol == 3'd4) ||
                            (exp_pol == 3'd2 && (pins & ed_chg) != 0) ||
                            (exp_pol == 3'd3 && (prev & ed_chg) != 0));
    wire        lvl_ok = (exp_pol == 3'd0 && (pins & exp_mask) == 0) ||
                         (exp_pol == 3'd1 && (pins & exp_mask) == exp_mask);
    wire        in_win = (delta >= {4'b0, win_min}) &&
                         (delta <= {4'b0, win_max});

    wire trig_branch = trig_accept;
    wire exp_valid   = evaluate && !trig_branch && armed;

    // edge mode
    wire edge_pass    = (mode == 2'd0) && exp_edge && in_win;
    wire edge_early   = (mode == 2'd0) && exp_edge && !in_win;
    wire edge_timeout = (mode == 2'd0) && !exp_edge && (delta > {4'b0, win_max});

    // hold mode: stable, then level
    wire stable_changed = (mode == 2'd1) && (exp_pol == 3'd5) &&
                          ((pins & exp_mask) != (trig_pins & exp_mask));
    wire stable_pass    = (mode == 2'd1) && (exp_pol == 3'd5) &&
                          !stable_changed && (delta >= {4'b0, win_max});
    wire level_fail     = (mode == 2'd1) && (exp_pol != 3'd5) &&
                          in_win && !lvl_ok;
    wire hold_pass      = (mode == 2'd1) && (exp_pol != 3'd5) &&
                          !level_fail && (delta >= {4'b0, win_max});

    // end mode (pass disarms without chain semantics)
    wire end_fail = (mode == 2'd2) && (delta >= {4'b0, win_max}) && !lvl_ok;
    wire end_pass = (mode == 2'd2) && (delta >= {4'b0, win_max}) && lvl_ok;

    wire exp_fail = edge_early || edge_timeout || stable_changed ||
                    level_fail || end_fail;

    assign hit       = trig_hit && !handoff_only;
    assign pass      = exp_valid && !exp_fail &&
                       (edge_pass || stable_pass || hold_pass);
    assign fail      = trig_branch ? (qual_bad || pre_bad) :
                       (exp_valid && exp_fail);
    assign fail_kind = (trig_branch && qual_bad) ? 3'd4 :
                       (trig_branch && pre_bad)  ? 3'd5 :
                       edge_early ? 3'd0 :
                       edge_timeout ? 3'd1 :
                       level_fail ? 3'd2 :
                       end_fail ? 3'd3 : 3'd6;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            armed     <= 1'b0;
            trig_cyc  <= 16'h0000;
            trig_pins <= 8'h00;
            hcycle    <= 16'hFFFF;
        end else if (ena) begin
            if (mon_clr) begin
                armed  <= 1'b0;
                hcycle <= 16'hFFFF;
            end else if (handoff_in) begin
                armed    <= 1'b1;
                trig_cyc <= cycle;
                hcycle   <= cycle;
            end else if (evaluate) begin
                if (set_armed) begin
                    armed     <= 1'b1;
                    trig_cyc  <= cycle;
                    trig_pins <= pins;
                    hcycle    <= 16'hFFFF;
                end else if (armed && (pass || (exp_valid && exp_fail) || end_pass)) begin
                    armed  <= 1'b0;
                    hcycle <= 16'hFFFF;
                end
            end
        end
    end

    // keep synthesis from warning about unused decoded fields
    wire _unused = &{1'b0, action, chain_next, 1'b0};

endmodule
