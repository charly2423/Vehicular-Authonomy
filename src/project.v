
`timescale 1ns/1ps
`default_nettype none

// ==============================================
// INTERFAZ DE TINY TAPEOUT
// ==============================================

module tt_um_proyect (
    input  wire [7:0] ui_in,
    output reg  [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire ena,
    input  wire clk,
    input  wire rst_n
);

    // Entrada original de 32 bits
    reg signed [31:0] deltaD;

    // Salidas originales del modelo
    wire signed [31:0] ffy;
    wire signed [31:0] fry;
    wire signed [31:0] vy;
    wire signed [31:0] wz;
    wire signed [31:0] alphaf;
    wire signed [31:0] alphar;

    // Pines de control
    wire [1:0] byte_sel = uio_in[1:0];
    wire [2:0] var_sel  = uio_in[4:2];
    wire escribir     = uio_in[5];
    wire ejecutar     = uio_in[6];

    // Pines bidireccionales como entradas
    assign uio_oe  = 8'b00000000;
    assign uio_out = 8'b00000000;

    // Cargar deltaD en cuatro bloques de 8 bits
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            deltaD <= 32'sd0;

        else if (ena && escribir) begin
            case (byte_sel)
                2'd0: deltaD[7:0]   <= ui_in;
                2'd1: deltaD[15:8]  <= ui_in;
                2'd2: deltaD[23:16] <= ui_in;
                2'd3: deltaD[31:24] <= ui_in;
            endcase
        end
    end

    // Seleccionar variable de salida
    reg signed [31:0] resultado;

    always @(*) begin
        case (var_sel)
            3'd0: resultado = ffy;
            3'd1: resultado = fry;
            3'd2: resultado = vy;
            3'd3: resultado = wz;
            3'd4: resultado = alphaf;
            3'd5: resultado = alphar;
            default: resultado = 32'sd0;
        endcase
    end

    // Seleccionar byte de salida
    always @(*) begin
        case (byte_sel)
            2'd0: uo_out = resultado[7:0];
            2'd1: uo_out = resultado[15:8];
            2'd2: uo_out = resultado[23:16];
            2'd3: uo_out = resultado[31:24];
            default: uo_out = 8'd0;
        endcase
    end

    // Instancia del modelo original
    proyect modelo (
        .rst(~rst_n),
        .clk(clk),
        .step(ena && ejecutar && !escribir),
        .deltaD(deltaD),
        .ffy(ffy),
        .fry(fry),
        .vy(vy),
        .wz(wz),
        .alphaf(alphaf),
        .alphar(alphar)
    );

    // Pin no utilizado
    wire _unused = &{uio_in[7], 1'b0};

endmodule


// ==============================================
// MODELO VEHICULAR ORIGINAL
// ==============================================

module proyect (
    input wire rst,
    input wire clk,
    input wire step,
    input wire signed [31:0] deltaD,

    output wire signed [31:0] ffy,
    output wire signed [31:0] fry,
    output reg signed [31:0] vy,
    output reg signed [31:0] wz,
    output wire signed [31:0] alphaf,
    output wire signed [31:0] alphar
);

    // CONSTANTES ORIGINALES
    // Representacion de punto fijo

    localparam signed [31:0] VX       = -32'sd229376;
    localparam signed [31:0] VX_POS   =  32'sd229376;
    localparam signed [31:0] MASA     =  32'sd32768000;
    localparam signed [31:0] INV_MASA =  32'sd2;
    localparam signed [31:0] INV_VX   =  32'sd293;
    localparam signed [31:0] CONT     =  32'sd3;
    localparam signed [31:0] CONT1    = -32'sd3;
    localparam signed [31:0] LF       =  32'sd10650;
    localparam signed [31:0] LR       =  32'sd12124;
    localparam signed [31:0] CF       =  32'sd88922;
    localparam signed [31:0] CR       =  32'sd103409;

    // Senales internas
    wire signed [31:0] vy_d;
    wire signed [31:0] wz_d;

    // ==========================================
    // BLOQUE 1: DINAMICA LATERAL
    // ==========================================

    wire signed [31:0] sumF = ffy + fry;

    wire signed [31:0] term1 =
        (VX * wz) >>> 13;

    wire signed [31:0] term2 =
        (sumF * INV_MASA) >>> 13;

    assign vy_d = term1 + term2;

    wire signed [31:0] term3 =
        (ffy * CONT) >>> 13;

    wire signed [31:0] term4 =
        (fry * CONT1) >>> 13;

    assign wz_d = term3 - term4;


    // Integrador equivalente a:
    // estado + derivada * 3.5
    //
    // 3.5 = 7/2
    // Redondeo al entero mas cercano.

    function signed [31:0] integrar;
        input signed [31:0] estado;
        input signed [31:0] derivada;

        reg signed [35:0] e;
        reg signed [35:0] d;
        reg signed [35:0] numerador;

        begin
            e = estado;
            d = derivada;

            numerador = (e <<< 1)
                      + (d <<< 3) - d;

            if (numerador >= 0)
                integrar =
                    (numerador + 36'sd1) >>> 1;
            else
                integrar =
                    -(((-numerador) + 36'sd1) >>> 1);
        end
    endfunction


    // Integradores discretos originales

    always @(posedge clk or posedge rst) begin
        if (rst)
            vy <= 32'sd0;
        else if (step)
            vy <= integrar(vy, vy_d);
    end

    always @(posedge clk or posedge rst) begin
        if (rst)
            wz <= 32'sd0;
        else if (step)
            wz <= integrar(wz, wz_d);
    end


    // ==========================================
    // BLOQUE 2: ANGULOS DE DERIVA
    // ==========================================

    wire signed [31:0] tmpf =
        ((LF * wz) >>> 13) + vy;

    wire signed [31:0] tmpr =
        ((LR * wz) >>> 13) - vy;

    assign alphaf =
        (deltaD <<< 13)
        - ((tmpf * INV_VX) >>> 13);

    assign alphar =
        (tmpr * INV_VX) >>> 13;


    // ==========================================
    // BLOQUE 3: FUERZAS LATERALES
    // ==========================================

    assign ffy = (CF * alphaf) >>> 13;
    assign fry = (CR * alphar) >>> 13;

    wire _unused = &{VX_POS, MASA, 1'b0};

endmodule

`default_nettype wire

