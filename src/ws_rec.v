// Replay recorder.
//
// Writes one 32-bit packet per nondeterministic input the core consumes, so
// the host can rebuild every cycle of execution by replaying the program
// through the reference model.  Packet format:
//
//   [31:29] kind   1 IN, 2 HOST, 3 WAIT, 6 TIME, 7 STOP
//   [28:16] dt     core steps since the previous packet (13 bits)
//   [15:0]  payload (see ws_core.v; STOP = {pc, fault})
//
// A TIME packet is written when 8191 steps pass without an event so that dt
// never overflows.  STOP is written once, when the core stops (HALT, a fault
// or a monitor halt).  Recording starts at reset, so the starting state is
// known, and stops when the buffer is full.
//
// The buffer is two IHP 256x16 SRAM macros (instantiated in the top level so
// their instance names are flat for the layout flow), driven entirely from
// flops: a packet decided in cycle N is written at the clock edge after N+1.
// The host reads through the same port, one word at a time, when no packet is
// being written; rd_valid says rd_data holds the word at rd_addr.
//
// All inputs pass through one register stage first, so the recorder runs one
// cycle behind the core.  The packet stream is unchanged (every input,
// including stop, is delayed together), but the core's decode and WAITP
// compare no longer reach the buffer's write enables in the same cycle: that
// path set the chip's critical timing.
module ws_rec #(
    parameter DEPTH = 32,
    parameter AW = 5
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        ena,
    input  wire        step,        // the core executes a cycle this clock
    input  wire        ev,
    input  wire [2:0]  kind,
    input  wire [15:0] payload,
    input  wire        stop,        // the core is stopped
    input  wire [15:0] stop_payload,
    input  wire [AW-1:0] rd_addr,
    output wire [31:0] rd_data,
    output wire        rd_valid,
    // SRAM port (both macros share the controls; lo = [15:0], hi = [31:16])
    output reg         sram_men,
    output reg         sram_wen,
    output reg         sram_ren,
    output reg  [AW-1:0] sram_addr,
    output reg  [31:0] sram_din,
    input  wire [31:0] sram_dout,
    output reg  [AW:0] count,
    output reg         full,
    output reg         stopped
);
    localparam [12:0] DT_MAX = 13'h1FFF;

    reg [12:0] dt;
    reg        stop_q;
    reg        wr;
    reg [31:0] wdata;

    // input register stage
    reg        step_p, ev_p, stop_p;
    reg [2:0]  kind_p;
    reg [15:0] payload_p, stop_payload_p;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            step_p <= 1'b0; ev_p <= 1'b0; stop_p <= 1'b0;
            kind_p <= 3'd0; payload_p <= 16'h0; stop_payload_p <= 16'h0;
        end else if (ena) begin
            step_p <= step; ev_p <= ev; stop_p <= stop;
            kind_p <= kind; payload_p <= payload; stop_payload_p <= stop_payload;
        end
    end

    // Which word sram_dout holds: the last address read, until it is rewritten.
    reg [AW-1:0] dout_addr;
    reg          dout_ok;
    assign rd_data  = sram_dout;
    assign rd_valid = dout_ok && dout_addr == rd_addr;

    always @* begin
        wr = 1'b0;
        wdata = 32'h0;
        if (step_p) begin
            if (ev_p) begin
                wr = 1'b1; wdata = {kind_p, dt, payload_p};
            end else if (dt == DT_MAX) begin
                wr = 1'b1; wdata = {3'd6, dt, 16'h0000};
            end
        end else if (stop_p && !stop_q && !stopped) begin
            wr = 1'b1; wdata = {3'd7, dt, stop_payload_p};
        end
    end

    wire do_write = wr && count < DEPTH;
    wire do_read  = !do_write && !rd_valid;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sram_men <= 1'b0; sram_wen <= 1'b0; sram_ren <= 1'b0;
            sram_addr <= {AW{1'b0}}; sram_din <= 32'h0;
            dout_addr <= {AW{1'b0}}; dout_ok <= 1'b0;
        end else if (ena) begin
            // what the SRAM does at this edge (it samples last cycle's flops)
            if (sram_men && sram_wen && sram_addr == dout_addr) dout_ok <= 1'b0;
            if (sram_men && sram_ren) begin
                dout_addr <= sram_addr; dout_ok <= 1'b1;
            end
            // what it does at the next edge
            sram_men  <= do_write | do_read;
            sram_wen  <= do_write;
            sram_ren  <= do_read;
            sram_addr <= do_write ? count[AW-1:0] : rd_addr;
            if (do_write) sram_din <= wdata;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dt <= 13'd0; stop_q <= 1'b0; count <= 0; full <= 1'b0; stopped <= 1'b0;
        end else if (ena) begin
            stop_q <= stop_p;
            if (step_p) dt <= wr ? 13'd1 : dt + 13'd1;
            if (wr && !step_p) stopped <= 1'b1;
            if (wr) begin
                if (count < DEPTH) count <= count + 1'b1;
                else full <= 1'b1;
            end
        end
    end
endmodule
