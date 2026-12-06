`default_nettype none
`timescale 1ns / 1ps

/* Tiny Tapeout CI testbench.
 *
 * Everything the test needs is reachable through the chip's ports: the host
 * SPI port loads the program and rules, and the protocol pins are on uio.  The
 * testbench itself only adds a pad loopback model and a place for the cocotb
 * test to set the external (pull-up) levels.
 *
 * No hierarchical references into the design are used, so the same file runs
 * against the RTL and against the hardened gate-level netlist.
 */
module tb ();

    initial begin
        $dumpfile("tb.fst");
        $dumpvars(0, tb);
    end

    reg        clk;
    reg        rst_n;
    reg        ena;
    reg  [7:0] ui_in;
    reg  [7:0] uio_in;
    reg  [7:0] external;
    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

    tt_um_wirespec user_project (
        .ui_in  (ui_in),
        .uo_out (uo_out),
        .uio_in (uio_in),
        .uio_out(uio_out),
        .uio_oe (uio_oe),
        .ena    (ena),
        .clk    (clk),
        .rst_n  (rst_n)
    );

    // Pad model: a driven pin loops back its output value; a released pin sees
    // the external level (pull-up for open-drain buses).
    integer i;
    always @* begin
        for (i = 0; i < 8; i = i + 1)
            uio_in[i] = uio_oe[i] ? uio_out[i] : external[i];
    end

endmodule

`default_nettype wire
