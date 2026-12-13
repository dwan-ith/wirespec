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
    output reg  [AW:0] count,
    output reg         full,
    output reg         stopped
);
    localparam [12:0] DT_MAX = 13'h1FFF;

    reg [31:0] mem [0:DEPTH-1];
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

    assign rd_data = mem[rd_addr];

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

    always @(posedge clk) begin
        if (ena && wr && count < DEPTH) mem[count[AW-1:0]] <= wdata;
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
