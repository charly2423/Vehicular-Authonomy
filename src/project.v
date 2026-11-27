
`timescale 1ns/1ps
`default_nettype none

module tt_um_proyect (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire ena,
    input  wire clk,
    input  wire rst_n
);

    // Steering angle input
    reg signed [31:0] deltaD;

    // Vehicle model outputs
    wire signed [31:0] ffy;
    wire signed [31:0] fry;
    wire signed [31:0] vy;
    wire signed [31:0] wz;
    wire signed [31:0] alphaf;
    wire signed [31:0] alphar;

    // Operating mode
    wire [1:0] mode = ui_in[2:1];

    // Serial output bit counter
    reg [4:0] bit_sel;

    // =========================================
    // SERIAL INPUT
    // =========================================

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            deltaD <= 32'sd0;

        else if (ena && mode == 2'b01)
            deltaD <= {deltaD[30:0], ui_in[0]};
    end

    // =========================================
    // SERIAL OUTPUT CONTROL
    // =========================================

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            bit_sel <= 5'd0;

        else if (ena) begin
            if (mode == 2'b11)
                bit_sel <= bit_sel + 5'd1;
            else
                bit_sel <= 5'd0;
        end
    end

    // Six independent serial outputs
    wire read_enable = ena && (mode == 2'b11);

    assign uo_out[0] = read_enable ? ffy[bit_sel]    : 1'b0;
    assign uo_out[1] = read_enable ? fry[bit_sel]    : 1'b0;
    assign uo_out[2] = read_enable ? vy[bit_sel]     : 1'b0;
    assign uo_out[3] = read_enable ? wz[bit_sel]     : 1'b0;
    assign uo_out[4] = read_enable ? alphaf[bit_sel] : 1'b0;
    assign uo_out[5] = read_enable ? alphar[bit_sel] : 1'b0;

    // Unused outputs
    assign uo_out[7:6] = 2'b00;

    // Bidirectional pins not used
    assign uio_out = 8'b00000000;
    assign uio_oe  = 8'b00000000;

    // =========================================
    // ORIGINAL VEHICLE MODEL INSTANCE
    // =========================================

    proyect modelo (
        .rst(~rst_n),
        .clk(clk),
        .step(ena && (mode == 2'b10)),
        .deltaD(deltaD),
        .ffy(ffy),
        .fry(fry),
        .vy(vy),
        .wz(wz),
        .alphaf(alphaf),
        .alphar(alphar)
    );

    // Unused inputs
    wire _unused = &{ui_in[7:3], uio_in, 1'b0};

endmodule


// =============================================
// ORIGINAL VEHICLE DYNAMICS MODEL
// =============================================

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

    // CONSTANTS (2^13 = 8192)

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

    // Internal signals
    wire signed [31:0] vy_d;
    wire signed [31:0] wz_d;

    // =========================================
    // BLOCK 1: LATERAL DYNAMICS
    // =========================================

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

    // =========================================
    // DISCRETE INTEGRATION
    // T_GAIN = 3.5 = 7/2
    // =========================================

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

            // Round to the nearest integer
            if (numerador >= 0)
                integrar =
                    (numerador + 36'sd1) >>> 1;
            else
                integrar =
                    -(((-numerador) + 36'sd1) >>> 1);
        end

    endfunction

    // Lateral velocity integrator
    always @(posedge clk or posedge rst) begin
        if (rst)
            vy <= 32'sd0;
        else if (step)
            vy <= integrar(vy, vy_d);
    end

    // Yaw rate integrator
    always @(posedge clk or posedge rst) begin
        if (rst)
            wz <= 32'sd0;
        else if (step)
            wz <= integrar(wz, wz_d);
    end

    // =========================================
    // BLOCK 2: SLIP ANGLES
    // =========================================

    wire signed [31:0] tmpf =
        ((LF * wz) >>> 13) + vy;

    wire signed [31:0] tmpr =
        ((LR * wz) >>> 13) - vy;

    assign alphaf =
        (deltaD <<< 13)
        - ((tmpf * INV_VX) >>> 13);

    assign alphar =
        (tmpr * INV_VX) >>> 13;

    // =========================================
    // BLOCK 3: LATERAL FORCES
    // =========================================

    assign ffy = (CF * alphaf) >>> 13;
    assign fry = (CR * alphar) >>> 13;

    // Unused constants
    wire _unused = &{VX_POS, MASA, 1'b0};

endmodule

`default_nettype wire
