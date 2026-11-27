`default_nettype none
`timescale 1ns / 1ps

module tb ();
// Waveform generation
    initial begin
        $dumpfile("tb.fst");
        $dumpvars(0, tb);
        #1;
    end

// Control signals
    reg clk;
    reg rst_n;
    reg ena;

// Inputs
    reg [7:0] ui_in;
    reg [7:0] uio_in;

// Outputs
    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

// Power supply for gate-level simulation
    `ifdef GL_TEST
        wire VPWR = 1'b1;
        wire VGND = 1'b0;
    `endif

// User project instance
    tt_um_proyect user_project (

`ifdef GL_TEST
            .VPWR(VPWR),
            .VGND(VGND),
        `endif

.ui_in(ui_in),
        .uo_out(uo_out),
        .uio_in(uio_in),
        .uio_out(uio_out),
        .uio_oe(uio_oe),
        .ena(ena),
        .clk(clk),
        .rst_n(rst_n)
    );

endmodule
`default_nettype wire
