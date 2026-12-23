// Host SPI slave.  48-bit transactions: 24 command bits in, then 24 response
// bits out (SPI mode 0, MSB first, active-low chip select).
//
// Command (24 bits): [23:20] opcode, [19:0] argument
//   1 SET_IMEM   addr=arg[6:0], count=arg[19:7]   stream `count` 24-bit words
//                into the instruction store (auto-increment, 512 words)
//   3 SET_RULE   ptr=arg[4:0],  count=arg[14:5]   stream `count` 24-bit words
//                into the rule store (auto-increment)
//   5 WR_DATA    arg[15:0]                        host mailbox read by HOST op
//   2 RD_REC     arg[9:0] packet index, arg[15] 0 = low 16 bits, 1 = high 16
//                (the record is SRAM: the word arrives a few clocks after the
//                command, well before the first response bit is shifted out)
//   4 RD_REC_STAT {stopped, full, 11'b0, count[10:0]}
//   6 CTRL       arg[0] run, [1] reset, [2] monitor clear,
//                [4] monitor lock (sticky until chip reset),
//                [5] stream the record on uo_out[7:4] with a strobe on [2]
//   7 FORCE      arg[7:0] pins, arg[8] enable
//   8 RD_STATUS
//   9 RD_IMEM    arg[8:0] address
//   A RD_RULE    arg[4:0] word index
//   D RD_TIME    {cycle[15:0], pc[7:0]}
module ws_host (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        ena,
    input  wire        sclk,
    input  wire        cs_n,
    input  wire        mosi,
    output wire        miso,
    output reg         imem_we,
    output reg  [8:0]  imem_addr,
    output reg  [23:0] imem_wdata,
    output reg         imem_rd,       // read imem_raddr at the next edge
    output reg  [8:0]  imem_raddr,
    input  wire [23:0] imem_rdata,
    output reg         rule_we,
    output reg  [2:0]  rule_idx,
    output reg  [1:0]  rule_wsel,
    output reg  [23:0] rule_data,
    output wire [4:0]  rule_raddr,
    input  wire [23:0] rule_rdata,
    output reg         run,
    output reg         host_rst,
    output reg         mon_clr,
    output reg  [7:0]  force_pins,
    output reg         force_en,
    output reg  [15:0] host_data,
    output reg         mon_lock,
    output reg         rec_stream,
    output wire [9:0]  rec_raddr,
    input  wire [31:0] rec_rd_data,
    input  wire        rec_rd_valid,
    input  wire [23:0] rec_stat,
    input  wire [23:0] status_in,
    input  wire [15:0] cycle_in,
    input  wire [7:0]  pc_in
);

    // The host's clock is not ours: two flops each before anything uses them.
    reg sclk_m, sclk_s1, sclk_s2, cs_m, cs_s1, mosi_m, mosi_s1;
    reg [23:0] shreg;
    reg [23:0] resp;
    reg [5:0]  bitcnt;
    reg [8:0]  imem_cur;
    reg        imem_rd_q;
    reg [4:0]  rule_ptr;
    reg [13:0] remaining;
    reg [1:0]  mode;                 // 0 command, 1 imem stream, 2 rule stream

    wire [23:0] cmd_in = {shreg[22:0], mosi_s1};
    wire [3:0]  op  = cmd_in[23:20];
    wire [19:0] arg = cmd_in[19:0];
    wire sclk_rise = sclk_s1 & ~sclk_s2;

    assign rule_raddr = cmd_in[4:0];
    reg [9:0] rec_raddr_q;
    reg       rec_pend, rec_half;
    assign rec_raddr = rec_raddr_q;
    assign miso = (bitcnt >= 6'd24 && bitcnt < 6'd48) ? resp[6'd47 - bitcnt] : 1'b0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sclk_m <= 0; sclk_s1 <= 0; sclk_s2 <= 0; cs_m <= 1; cs_s1 <= 1;
            mosi_m <= 0; mosi_s1 <= 0;
            shreg <= 0; resp <= 0; bitcnt <= 0; imem_cur <= 0; rule_ptr <= 0;
            remaining <= 0; mode <= 0;
            rec_raddr_q <= 0; rec_pend <= 0; rec_half <= 0;
            imem_we <= 0; imem_addr <= 0; imem_wdata <= 0;
            imem_rd <= 0; imem_rd_q <= 0; imem_raddr <= 0;
            rule_we <= 0; rule_idx <= 0; rule_wsel <= 0; rule_data <= 0;
            run <= 0; host_rst <= 0; mon_clr <= 0;
            force_pins <= 0; force_en <= 0; host_data <= 0; mon_lock <= 0;
            rec_stream <= 0;
        end else if (ena) begin
            sclk_m <= sclk;  sclk_s1 <= sclk_m;  sclk_s2 <= sclk_s1;
            cs_m <= cs_n;    cs_s1 <= cs_m;
            mosi_m <= mosi;  mosi_s1 <= mosi_m;
            imem_we <= 0; rule_we <= 0; host_rst <= 0;
            imem_rd <= 0; imem_rd_q <= imem_rd;
            if (imem_rd_q) resp <= imem_rdata;

            if (rec_pend && rec_rd_valid) begin
                resp <= rec_half ? {8'h00, rec_rd_data[31:16]} : {8'h00, rec_rd_data[15:0]};
                rec_pend <= 1'b0;
            end

            if (cs_s1) begin
                bitcnt <= 0;
                shreg <= 0;
            end else if (sclk_rise) begin
                shreg <= cmd_in;
                if (bitcnt == 6'd23) begin
                    bitcnt <= 6'd24;
                    if (mode == 2'd1) begin
                        imem_we <= 1'b1;
                        imem_addr <= imem_cur;
                        imem_wdata <= cmd_in;
                        imem_cur <= imem_cur + 9'd1;
                        if (remaining <= 14'd1) mode <= 2'd0;
                        remaining <= remaining - 14'd1;
                        resp <= 24'h0;
                    end else if (mode == 2'd2) begin
                        rule_we <= 1'b1;
                        rule_idx <= rule_ptr[4:2];
                        rule_wsel <= rule_ptr[1:0];
                        rule_data <= cmd_in;
                        rule_ptr <= rule_ptr + 5'd1;
                        if (remaining <= 14'd1) mode <= 2'd0;
                        remaining <= remaining - 14'd1;
                        resp <= 24'h0;
                    end else begin
                        case (op)
                            4'h1: begin
                                imem_cur <= {2'b00, arg[6:0]};
                                remaining <= arg[19:7];
                                mode <= (arg[19:7] == 0) ? 2'd0 : 2'd1;
                            end
                            4'h3: begin
                                rule_ptr <= arg[4:0];
                                remaining <= arg[14:5];
                                mode <= (arg[14:5] == 0) ? 2'd0 : 2'd2;
                            end
                            4'h5: host_data <= arg[15:0];
                            4'h6: begin
                                run <= arg[0];
                                host_rst <= arg[1];
                                mon_clr <= arg[2];
                                rec_stream <= arg[5];
                                if (arg[4]) mon_lock <= 1'b1;
                            end
                            4'h7: begin
                                force_pins <= arg[7:0];
                                force_en <= arg[8];
                            end
                            default: ;
                        endcase
                        case (op)
                            4'h2: begin
                                resp <= 24'h0;
                                rec_raddr_q <= cmd_in[9:0];
                                rec_half <= cmd_in[15];
                                rec_pend <= 1'b1;
                            end
                            4'h4: resp <= rec_stat;
                            4'h8: resp <= status_in;
                            4'h9: begin
                                resp <= 24'h0;
                                imem_rd <= 1'b1;
                                imem_raddr <= cmd_in[8:0];
                            end
                            4'hA: resp <= rule_rdata;
                            4'hD: resp <= {cycle_in, pc_in};
                            default: resp <= 24'h0;
                        endcase
                    end
                end else begin
                    if (bitcnt >= 6'd24) rec_pend <= 1'b0;   // too late: shifting out
                    bitcnt <= bitcnt + 6'd1;
                end
            end
        end
    end
endmodule
