`include "ws_pkg.vh"

// WS-24 core: a deterministic single-issue machine.  Every instruction retires
// in one cycle except LDW/STW (2 cycles), DLYI/DLYR (n cycles), WAITP (until
// match or timeout) and HALT.  The model in wirespec/model.py is the oracle.
//
// Instruction memory is a synchronous single-port RAM outside the core (SRAM
// macros in the top level).  Each cycle the core presents the address of the
// next instruction, and mem_rdata holds the current one.  LDW and STW use the
// port for data in their first cycle and fetch in their second.  The PC is 8
// bits, so code lives in words 0..255; data can be anywhere in the 512.
//
// Two shifters move bits while the program does something else.  TX puts the
// bits of a word on a pin (and optionally the inverse on its neighbour) at a
// fixed number of cycles each; RX samples a pin at a fixed rate and collects
// the samples into words.  They know nothing about protocols.  Each has one
// word of buffering, so words can follow each other without a gap, and the TX
// and RX instructions repeat until the buffer is ready.  Both run on core
// steps, so they are as deterministic as the instructions.
module ws_core (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        ena,
    input  wire [7:0]  pins_sync,   // registered pad value read by IN/WAITP
    input  wire [7:0]  pins_wire,   // actual pad value (for trace only)
    output reg  [7:0]  out_shadow,
    output reg  [7:0]  oe,
    output reg  [7:0]  od,
    output reg         halted,
    output reg  [7:0]  fault,
    output reg  [15:0] cycle_lo,
    output reg  [7:0]  pc,
    // memory port: address and write data for the next clock edge; read data
    // is what that edge fetched.  The top level drops ena while the host has
    // the port, and for the cycle after.
    output reg  [8:0]  mem_addr,
    output reg         mem_we,
    output wire [23:0] mem_wdata,
    input  wire [23:0] mem_rdata,
    // host mailbox
    input  wire [15:0] host_data,
    // monitor control
    output reg         mon_en,
    output reg         mon_clr,
    // trace pulse for EMIT
    output reg         emit_we,
    output reg  [7:0]  emit_val,
    // replay-record event for this cycle (valid when the core steps)
    output reg         rec_ev,
    output reg  [2:0]  rec_kind,
    output reg  [15:0] rec_payload,
    output wire [31:0] cycle_full
);

    reg [15:0] regs [0:7];
    reg        z, c;
    reg [31:0] cycle;
    reg [15:0] delay_left;     // 16 bits: DLYR takes a full register
    reg        waiting;
    reg [7:0]  wait_mask, wait_value;
    reg [11:0] wait_timeout, wait_count;
    reg [7:0]  stack [0:7];
    reg [3:0]  sp;             // number of entries, 0..8
    reg        ld_busy;        // second cycle of LDW/STW
    reg        ld_we;          // ... LDW: write ld_rd
    reg [2:0]  ld_rd;
    reg [8:0]  ld_addr;

    reg [15:0] tx_per, tx_cnt, tx_sh, tx_hold;   // period - 1, countdown, bits
    reg [2:0]  tx_pin;
    reg        tx_diff, tx_msb, tx_full;
    reg [4:0]  tx_left, tx_n, tx_hold_n;
    reg [15:0] rx_per, rx_cnt, rx_sh, rx_hold;
    reg [2:0]  rx_pin;
    reg        rx_msb, rx_on, rx_full;
    reg [3:0]  rx_left, rx_n;                    // bits - 1

    integer i;

    // ---- TX: at the end of a bit, the next one, from the word being sent or
    // the first of the word waiting.
    wire        tx_tick  = tx_cnt == 0;
    wire        tx_more  = tx_left != 0;
    wire        tx_next  = tx_tick && !tx_more && tx_full;
    wire        tx_drive = tx_tick && (tx_more || tx_full);
    wire [15:0] tx_w     = tx_more ? tx_sh : tx_hold;
    wire [4:0]  tx_wn    = tx_more ? tx_n : tx_hold_n;
    wire [4:0]  tx_wl    = tx_more ? tx_left : tx_hold_n;
    wire [4:0]  tx_up    = tx_wn - tx_wl;
    wire [4:0]  tx_down  = tx_wl - 5'd1;
    wire        tx_bit   = tx_w[tx_msb ? tx_down[3:0] : tx_up[3:0]];
    wire        tx_idle  = tx_tick && !tx_more && !tx_full;
    wire [7:0]  tx_mask  = (8'd1 << tx_pin) | (tx_diff ? 8'd1 << (tx_pin ^ 3'd1) : 8'd0);
    wire [7:0]  tx_val   = tx_bit ? 8'd1 << tx_pin : 8'd1 << (tx_pin ^ 3'd1);
    // ---- RX
    wire        rx_tick  = rx_on && rx_cnt == 0;
    wire        rx_done  = rx_tick && rx_left == 0;
    wire [3:0]  rx_idx   = rx_msb ? rx_left : rx_n - rx_left;
    reg  [15:0] rx_w;
    always @* begin
        rx_w = rx_sh;
        rx_w[rx_idx] = pins_sync[rx_pin];
    end

    wire [23:0] word = mem_rdata;
    wire [5:0]  op   = word[23:18];
    wire [2:0]  rd   = word[17:15];
    wire [2:0]  rs   = word[14:12];
    wire [11:0] imm  = word[11:0];
    wire [14:0] imm15 = word[14:0];
    wire [15:0] a = regs[rd];
    wire [15:0] b = regs[rs];
    wire signed [11:0] simm = imm;
    wire [15:0] add_result, addi_result, sub_result;
    wire        add_carry, addi_carry, sub_borrow;
    assign {add_carry, add_result}   = {1'b0, a} + {1'b0, b};
    assign {addi_carry, addi_result} = {1'b0, a} + {1'b0, {4{simm[11]}}, simm};
    assign {sub_borrow, sub_result}  = {1'b0, a} - {1'b0, b};
    wire [8:0]  data_addr = b[8:0] + imm[8:0];
    // 16 bits before the zero test: compared in place, the shift would be
    // widened and bits shifted out would still count.
    wire [15:0] shl_result = a << imm[3:0];
    wire [15:0] andi_result = a & {4'b0, imm};
    wire [15:0] ori_result = a | {4'b0, imm};

    assign cycle_full = cycle;

    // ---- replay record.  Every value the core takes from outside the chip
    // (IN, HOST, and the outcome of WAITP) is reported here on the cycle it
    // is consumed.  Everything else the core does is a pure function of the
    // program and these values, so the host can rebuild every cycle.
    //   kind 1 IN    payload {pc, value}
    //   kind 2 HOST  payload data
    //   kind 3 WAIT  payload {pc, 7'b0, matched}
    //   kind 4 RX    payload the word
    wire wait_match_now = (pins_sync & wait_mask) == (wait_value & wait_mask);
    wire wait_timeout_now = (wait_timeout != 0) && (wait_count + 12'd1 >= wait_timeout);
    always @* begin
        rec_ev = 1'b0; rec_kind = 3'd0; rec_payload = 16'h0000;
        if (!halted && delay_left == 0 && !ld_busy) begin
            if (waiting) begin
                if (wait_match_now) begin
                    rec_ev = 1'b1; rec_kind = 3'd3; rec_payload = {pc, 8'h01};
                end else if (wait_timeout_now) begin
                    rec_ev = 1'b1; rec_kind = 3'd3; rec_payload = {pc, 8'h00};
                end
            end else begin
                case (op)
                    `OP_IN:   begin rec_ev = 1'b1; rec_kind = 3'd1; rec_payload = {pc, pins_sync}; end
                    `OP_HOST: begin rec_ev = 1'b1; rec_kind = 3'd2; rec_payload = host_data; end
                    `OP_RX:   if (rx_full) begin rec_ev = 1'b1; rec_kind = 3'd4; rec_payload = rx_hold; end
                    `OP_WAITP: if ((pins_sync & a[7:0]) == (b[7:0] & a[7:0])) begin
                        rec_ev = 1'b1; rec_kind = 3'd3; rec_payload = {pc, 8'h01};
                    end
                    default: ;
                endcase
            end
        end
    end

    wire [7:0] next_pc_default = pc + 8'd1;
    wire [3:0] sp_dec = sp - 4'd1;
    wire       idle_exec = !halted && !ld_busy && delay_left == 0 && !waiting;
    wire       pin_match = (pins_sync & a[7:0]) == (b[7:0] & a[7:0]);

    // ---- next PC, combinational: it is the fetch address.
    reg [7:0] pc_d;
    always @* begin
        pc_d = pc;
        if (!rst_n) pc_d = 8'd0;
        else if (ena && !halted && !ld_busy && delay_left == 0) begin
            if (waiting) begin
                if (wait_match_now || wait_timeout_now) pc_d = next_pc_default;
            end else begin
                pc_d = next_pc_default;
                case (op)
                    `OP_JMP:   pc_d = imm[7:0];
                    `OP_JZ:    if (z)  pc_d = imm[7:0];
                    `OP_JNZ:   if (!z) pc_d = imm[7:0];
                    `OP_JC:    if (c)  pc_d = imm[7:0];
                    `OP_CALL:  pc_d = (sp == 4'd8) ? pc : imm[7:0];
                    `OP_RET:   pc_d = (sp == 4'd0) ? pc : stack[sp_dec[2:0]];
                    `OP_WAITP: if (!pin_match) pc_d = pc;
                    `OP_TX:    if (imm[4:0] == 0 ? !tx_idle : tx_full) pc_d = pc;
                    `OP_RX:    if (!rx_full) pc_d = pc;
                    default:   if (op > `OP_LAST) pc_d = pc;
                endcase
            end
        end
    end

    // ---- memory port.  A stalled LDW repeats its read, so its data is there
    // when the core steps again.
    assign mem_wdata = {8'h00, a};
    always @* begin
        mem_we = 1'b0;
        mem_addr = {1'b0, pc_d};
        if (rst_n) begin
            if (ena && idle_exec && (op == `OP_LDW || op == `OP_STW)) begin
                mem_addr = data_addr;
                mem_we = (op == `OP_STW);
            end else if (!ena && ld_busy) mem_addr = ld_addr;
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            pc <= 0; cycle <= 0; delay_left <= 0; waiting <= 0;
            z <= 0; c <= 0; halted <= 0; fault <= 0; sp <= 0;
            ld_busy <= 0; ld_we <= 0; ld_rd <= 0; ld_addr <= 0;
            out_shadow <= 0; oe <= 0; od <= 0;
            mon_en <= 0; mon_clr <= 0; emit_we <= 0; emit_val <= 0;
            cycle_lo <= 0;
            // All of it, though nothing reads the stack or the wait registers before
            // writing them: a run then starts from one state (formal/prove.py).
            for (i = 0; i < 8; i = i + 1) begin regs[i] <= 0; stack[i] <= 0; end
            wait_mask <= 0; wait_value <= 0; wait_timeout <= 0; wait_count <= 0;
            tx_per <= 0; tx_cnt <= 0; tx_sh <= 0; tx_hold <= 0; tx_pin <= 0;
            tx_diff <= 0; tx_msb <= 0; tx_full <= 0;
            tx_left <= 0; tx_n <= 0; tx_hold_n <= 0;
            rx_per <= 0; rx_cnt <= 0; rx_sh <= 0; rx_hold <= 0; rx_pin <= 0;
            rx_msb <= 0; rx_on <= 0; rx_full <= 0; rx_left <= 0; rx_n <= 0;
        end else if (ena) begin
            emit_we <= 0;
            mon_clr <= 0;
            cycle <= cycle + 1;
            cycle_lo <= cycle[15:0];
            pc <= pc_d;

            if (!halted) begin
                if (!tx_tick) tx_cnt <= tx_cnt - 16'd1;
                else if (tx_drive) begin
                    tx_cnt <= tx_per;
                    tx_left <= tx_wl - 5'd1;
                    if (tx_next) begin
                        tx_sh <= tx_hold; tx_n <= tx_hold_n; tx_full <= 0;
                    end
                end
                if (rx_tick) begin
                    rx_cnt <= rx_per;
                    if (rx_done) begin
                        rx_hold <= rx_w; rx_full <= 1;
                        rx_sh <= 0; rx_left <= rx_n;
                        if (rx_full && !(idle_exec && op == `OP_RX)) fault[4] <= 1;
                    end else begin
                        rx_sh <= rx_w; rx_left <= rx_left - 4'd1;
                    end
                end else if (rx_on) rx_cnt <= rx_cnt - 16'd1;

                if (ld_busy) begin
                    ld_busy <= 0;
                    if (ld_we) regs[ld_rd] <= mem_rdata[15:0];
                end else if (delay_left != 0) begin
                    delay_left <= delay_left - 1;
                end else if (waiting) begin
                    wait_count <= wait_count + 1;
                    if (wait_match_now) waiting <= 0;
                    else if (wait_timeout_now) begin
                        waiting <= 0;
                        fault[0] <= 1;
                    end
                end else begin
                    case (op)
                        `OP_NOP, `OP_JMP, `OP_JZ, `OP_JNZ, `OP_JC: ;
                        `OP_LI:    regs[rd] <= {1'b0, imm15};
                        `OP_MOV:   regs[rd] <= b;
                        `OP_ADD: begin regs[rd] <= add_result; z <= (add_result == 0); c <= add_carry; end
                        `OP_SUB: begin regs[rd] <= sub_result; z <= (sub_result == 0); c <= sub_borrow; end
                        `OP_AND: begin regs[rd] <= a & b; z <= ((a & b) == 0); end
                        `OP_OR:  begin regs[rd] <= a | b; z <= ((a | b) == 0); end
                        `OP_XOR: begin regs[rd] <= a ^ b; z <= ((a ^ b) == 0); end
                        `OP_SHL: begin regs[rd] <= shl_result; z <= (shl_result == 0); end
                        `OP_SHR: begin regs[rd] <= a >> imm[3:0]; z <= ((a >> imm[3:0]) == 0); end
                        `OP_ADDI: begin regs[rd] <= addi_result; z <= (addi_result == 0); c <= addi_carry; end
                        `OP_ANDI: begin regs[rd] <= andi_result; z <= (andi_result == 0); end
                        `OP_ORI:  begin regs[rd] <= ori_result; z <= (ori_result == 0); end
                        `OP_CMP:  begin z <= (sub_result == 0); c <= sub_borrow; end
                        `OP_CALL: begin
                            if (sp == 4'd8) begin fault[1] <= 1; halted <= 1; end
                            else begin stack[sp[2:0]] <= next_pc_default; sp <= sp + 4'd1; end
                        end
                        `OP_RET: begin
                            if (sp == 4'd0) begin fault[1] <= 1; halted <= 1; end
                            else sp <= sp_dec;
                        end
                        `OP_SETP:  out_shadow <= imm[7:0];
                        `OP_SETM:  oe <= imm[7:0];
                        `OP_SETOD: od <= imm[7:0];
                        `OP_SET1:  out_shadow <= out_shadow | imm[7:0];
                        `OP_CLR1:  out_shadow <= out_shadow & ~imm[7:0];
                        `OP_TOG1:  out_shadow <= out_shadow ^ imm[7:0];
                        `OP_IN:    regs[rd] <= {8'b0, pins_sync};
                        `OP_DLYI:  delay_left <= (imm == 0) ? 16'd0 : {4'd0, imm - 12'd1};
                        `OP_DLYR:  delay_left <= (a == 0) ? 16'd0 : (a - 16'd1);
                        `OP_TIME:  regs[rd] <= cycle[15:0];
                        `OP_WAITP: begin
                            wait_mask <= a[7:0];
                            wait_value <= b[7:0];
                            wait_timeout <= imm;
                            wait_count <= 0;
                            if (!pin_match) waiting <= 1;   // else retire now
                        end
                        `OP_EMIT: begin emit_we <= 1; emit_val <= imm[7:0]; end
                        `OP_MON: begin
                            if (imm[0]) mon_en <= 1;
                            else mon_en <= 0;
                            if (imm[1]) mon_clr <= 1;
                        end
                        `OP_HOST: regs[rd] <= host_data;
                        `OP_GETP: regs[rd] <= out_shadow;
                        `OP_LDW, `OP_STW: begin
                            ld_busy <= 1; ld_we <= (op == `OP_LDW);
                            ld_rd <= rd; ld_addr <= data_addr;
                        end
                        `OP_TCFG: begin
                            tx_per <= a - 16'd1; tx_pin <= imm[2:0];
                            tx_diff <= imm[3]; tx_msb <= imm[4];
                        end
                        `OP_TX: if (imm[4:0] != 0 && !tx_full) begin
                            tx_hold <= a; tx_hold_n <= imm[4:0]; tx_full <= 1;
                        end
                        `OP_RCFG: begin          // restarts; rate 0 is off
                            rx_per <= a - 16'd1; rx_pin <= imm[2:0]; rx_msb <= imm[4];
                            rx_n <= imm[8:5]; rx_left <= imm[8:5];
                            rx_cnt <= 0; rx_sh <= 0; rx_full <= 0; rx_on <= (a != 0);
                        end
                        `OP_RX: begin
                            if (rx_full) begin
                                regs[rd] <= rx_hold;
                                if (!rx_done) rx_full <= 0;
                            end else if (!rx_on) begin   // would wait forever
                                fault[3] <= 1; halted <= 1;
                            end
                        end
                        `OP_HALT: begin halted <= 1; end
                        default: begin fault[3] <= 1; halted <= 1; end
                    endcase
                end
                // The shifter has the last word on its pins.
                if (tx_drive) begin
                    for (i = 0; i < 8; i = i + 1)
                        if (tx_mask[i]) out_shadow[i] <= tx_val[i];
                end
            end
        end
    end
endmodule
