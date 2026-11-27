
`default_nettype none
`timescale 1ns / 1ps

module tb ();

    // Archivo para visualizar las señales
    initial begin
        $dumpfile("tb.fst");
        $dumpvars(0, tb);
        #1;
    end

    // Señales de control
    reg clk;
    reg rst_n;
    reg ena;

    // Entradas digitales
    reg [7:0] ui_in;
    reg [7:0] uio_in;

    // Salidas digitales
    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

    // Alimentación para simulación
    // a nivel de compuertas
    `ifdef GL_TEST
        wire VPWR = 1'b1;
        wire VGND = 1'b0;
    `endif

    // Instancia del módulo principal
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

