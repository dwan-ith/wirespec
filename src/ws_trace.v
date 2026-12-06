// Edge capture / trace FIFO.  32 entries of 40 bits:
//   {cycle[15:0], pins[7:0], event[7:0], pc[7:0]}
// The host reads the head (TRACE_LO / TRACE_HI) and pops it.
module ws_trace (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        ena,
    input  wire        clear,
    input  wire        push,
    input  wire [39:0] push_data,
    output wire [39:0] rd_data,
    input  wire        rd_pop,
    output reg  [5:0]  count,
    output reg         overflow
);
    reg [39:0] mem [0:31];
    reg [4:0]  wr, rd;

    assign rd_data = mem[rd];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr <= 0; rd <= 0; count <= 0; overflow <= 0;
        end else if (ena) begin
            if (clear) begin
                wr <= 0; rd <= 0; count <= 0; overflow <= 0;
            end else begin
                if (push) begin
                    mem[wr] <= push_data;
                    wr <= wr + 5'd1;
                    if (count == 6'd32) begin
                        rd <= rd + 5'd1;
                        overflow <= 1'b1;
                    end else begin
                        count <= count + 6'd1;
                    end
                end
                if (rd_pop && (count != 0)) begin
                    rd <= rd + 5'd1;
                    count <= count - 6'd1;
                end
            end
        end
    end
endmodule
