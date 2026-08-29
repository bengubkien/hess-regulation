//======================================================================
//
// @file       adaptive_law.v
// @brief      Ley de adaptación de las ganancias del Super-Twisting.
//
// @author     bengubkien
// @date       2026-08-29
//
// @note       Este archivo YA NO es el que genera HDL Coder. Volver a
//             generarlo desde el modelo pisa todo lo de abajo. Ver por qué en
//             el comentario del módulo.
//
//======================================================================


//======================================================================
// @module    adaptive_law
// @brief     lambda crece fuera del tubo, decrece adentro, con piso y techo.
//
// @details
// La ley del trabajo publicado, para cada canal i:
//
//     d(lambda)/dt = omega * sign(|s| - epsilon)   si lambda >  lambda_min
//                    gamma                         si lambda <= lambda_min
//     alpha        = zeta * lambda
//
// epsilon es el "tubo detector": mientras |s| se queda adentro, la ganancia
// baja, y eso es lo que evita sobreestimarla. Afuera sube, que es lo que hace
// falta cuando la perturbación le está ganando al control.
//
// Por qué está escrito a mano y no generado
// -----------------------------------------
// El módulo que salía de HDL Coder no adaptaba nada. Dos problemas, ambos
// medidos con tb_adaptive_law antes de tocar una línea:
//
// 1. Comparaba `s` con signo contra el tubo, en vez de |s|. Con la superficie
//    lejos del deslizamiento por el lado negativo, la ganancia BAJABA en lugar
//    de subir: justo al revés. El trabajo publicado, las dos cartas de
//    Stateflow del modelo de simulación y la forma práctica de Shtessel usan
//    las tres el valor absoluto.
//
// 2. El incremento del integrador se truncaba. Con la escala que traía,
//    (omega << 15) * 2305843 >>> 60 daba 0 para el lado positivo y -1 para el
//    negativo, o sea que lambda no podía subir nunca y bajaba de a un LSB por
//    ciclo pasara lo que pasara. No era una ley adaptiva, era una pérdida
//    lenta.
//
// Escala
// ------
// Las constantes del trabajo están en las unidades del modelo, y el control
// acá trabaja con la acción normalizada del desacoplamiento: lambda_rtl =
// lambda_modelo / 2^W_SHIFT, con W_SHIFT distinto por canal (13 para el
// convertidor 1, 18 para el 2, ver decoupling.v). Por eso las ganancias se
// pasan por parámetro y no hay ningún número del trabajo escrito acá adentro.
//
// El acumulador va en En30 y no en En12 como la salida. Hace falta: el paso
// más chico de todos es gamma del convertidor 2, que en En12 vale 0.000004 de
// un LSB y se truncaría a cero igual que antes. En En30 vale 16, que se
// acumula sin perderse. La salida se recorta a En12, que es lo que pide stc.v.
//
// @port      clk        - Entrada,  1-bit, Reloj del lazo de control (250 kHz).
// @port      reset      - Entrada,  1-bit, Asíncrono, activo en alto. Deja lambda en
//                                          lambda_0. El subsistema lo usa además para
//                                          mantener la ley quieta mientras está apagada,
//                                          de modo que cada encendido arranca del mismo
//                                          punto conocido y no de donde quedó.
// @port      clk_enable - Entrada,  1-bit, Habilitación de la actualización.
// @port      s          - Entrada, 32-bit, Superficie de deslizamiento, sfix32_En20.
// @port      ce_out     - Salida ,  1-bit, Eco de clk_enable, como el resto de la cadena.
// @port      lambda     - Salida , 32-bit, Ganancia proporcional, sfix32_En12.
// @port      alpha      - Salida , 32-bit, Ganancia integral, sfix32_En12.
//======================================================================
`timescale 1ns / 1ps

module adaptive_law #(
    // Valores por omisión: convertidor 1 (supercapacitor), canal 2 del
    // trabajo, con W_SHIFT = 13. Ver la tabla de control_subsystem.v.
    parameter signed [47:0] LAMBDA_0   = 48'sd2123366400,   // 16200 / 2^13, En30
    parameter signed [47:0] LAMBDA_MIN = 48'sd849346560,    //  6480 / 2^13, En30
    parameter signed [47:0] LAMBDA_MAX = 48'sd67947724800,  // 32 * lambda_0, En30
    parameter signed [47:0] STEP_OMEGA = 48'sd52429,        // omega * Ts, En30
    parameter signed [47:0] STEP_GAMMA = 48'sd524,          // gamma * Ts, En30
    parameter signed [31:0] EPSILON    = 32'sd2621,         // 0.0025, En20
    parameter signed [31:0] ZETA       = 32'sd20            // alpha = zeta * lambda
) (
    input  wire               clk       ,
    input  wire               reset     ,
    input  wire               clk_enable,
    input  wire signed [31:0] s         ,
    output wire               ce_out    ,
    output wire signed [31:0] lambda    ,
    output wire signed [31:0] alpha
);

  //--------------------------------------------------------------------
  // Estado
  //--------------------------------------------------------------------
  reg signed [47:0] lambda_acc = LAMBDA_0;  // En30

  //--------------------------------------------------------------------
  // |s| contra el tubo
  //--------------------------------------------------------------------
  // El caso del valor más negativo se atiende aparte: negarlo desborda y
  // vuelve a dar el mismo número negativo, con lo que la superficie más lejana
  // posible se leería como si estuviera adentro del tubo. Es un valor que no
  // aparece en operación, pero es exactamente el que no conviene que rompa una
  // comparación de la que depende el sentido de la adaptación.
  wire signed [31:0] abs_s = s[31] ? ((s == 32'sh80000000) ? 32'sh7FFFFFFF : -s)
                                   : s;

  wire outside = (abs_s > EPSILON);

  //--------------------------------------------------------------------
  // Paso de la ley
  //--------------------------------------------------------------------
  // Por debajo del piso la ley deja de mirar el tubo y empuja hacia arriba con
  // gamma. Sin esa rama la ganancia podría quedarse en cero y el control se
  // apagaría solo.
  wire signed [47:0] step = (lambda_acc > LAMBDA_MIN)
                          ? (outside ? STEP_OMEGA : -STEP_OMEGA)
                          : STEP_GAMMA;

  wire signed [48:0] next = {lambda_acc[47], lambda_acc} + {step[47], step};

  //--------------------------------------------------------------------
  // Integrador con topes
  //--------------------------------------------------------------------
  // El techo no está en el trabajo. Existe porque una superficie que se queda
  // afuera del tubo — por una medición rota, por una referencia imposible —
  // hace crecer lambda sin límite, y una ganancia enorme satura el ciclo de
  // trabajo de forma permanente. Es el mismo tipo de falla que tenía el diseño
  // original con las ganancias fijas demasiado grandes.
  always @(posedge clk or posedge reset) begin
    if (reset) begin
      lambda_acc <= LAMBDA_0;
    end else if (clk_enable) begin
      if (next > {1'b0, LAMBDA_MAX})      lambda_acc <= LAMBDA_MAX;
      else if (next < 49'sd0)             lambda_acc <= 48'sd0;
      else                                lambda_acc <= next[47:0];
    end
  end

  //--------------------------------------------------------------------
  // Salidas
  //--------------------------------------------------------------------
  // De En30 a En12 son dieciocho bits menos.
  assign lambda = {{2{lambda_acc[47]}}, lambda_acc[47:18]};
  assign alpha  = lambda * ZETA;
  assign ce_out = clk_enable;

endmodule
