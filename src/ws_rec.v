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

    assign rd_data = mem[rd_addr];

    always @* begin
        wr = 1'b0;
        wdata = 32'h0;
        if (step) begin
            if (ev) begin
                wr = 1'b1; wdata = {kind, dt, payload};
            end else if (dt == DT_MAX) begin
                wr = 1'b1; wdata = {3'd6, dt, 16'h0000};
            end
        end else if (stop && !stop_q && !stopped) begin
            wr = 1'b1; wdata = {3'd7, dt, stop_payload};
        end
    end

    always @(posedge clk) begin
        if (ena && wr && count < DEPTH) mem[count[AW-1:0]] <= wdata;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dt <= 13'd0; stop_q <= 1'b0; count <= 0; full <= 1'b0; stopped <= 1'b0;
        end else if (ena) begin
            stop_q <= stop;
            if (step) dt <= wr ? 13'd1 : dt + 13'd1;
            if (wr && !step) stopped <= 1'b1;
            if (wr) begin
                if (count < DEPTH) count <= count + 1'b1;
                else full <= 1'b1;
            end
        end
    end
endmodule
