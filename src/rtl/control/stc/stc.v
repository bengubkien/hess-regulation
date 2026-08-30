//======================================================================
//
// @file       stc.v
// @brief      Implementación de un Controlador de Super-Twisting (STC)
//             basado en Modos Deslizantes de Segundo Orden.
//
// @author     bengubkien
// @date       2026-03-28
//
// @note       Este módulo fue generado automáticamente por HDL Coder y
//             después se le sacó la segmentación. Incluye lógica de
//             saturación interna en el integrador.
//
//             Tenía 28 ciclos de latencia, que a 250 kHz son 112 us de
//             retardo muerto dentro del lazo: la corriente del inductor se
//             mueve más de 13 A antes de que el control vea su propia acción,
//             y tb_stc_current no encontró ninguna ganancia utilizable en tres
//             órdenes de magnitud. La raíz cuadrada pasó a ser combinacional
//             (ver sqrt.v) y con eso desaparecieron las tres cadenas de 28
//             registros de 32 bits que alineaban lambda, el signo y la salida
//             del integrador con ella. Hoy la única memoria del módulo es el
//             integrador, que es la que el algoritmo pide.
//
//======================================================================

//======================================================================
// @module    stc
// @brief     Controlador Super-Twisting.
//
// @details
// El algoritmo implementado sigue la estructura:
//
//   u = -λ * |s|^0.5 * sign(s) + z
//   dz/dt = -α * sign(s)
//
// @port      clk         - Entrada, 1-bit,  Reloj del sistema.
// @port      reset       - Entrada, 1-bit,  Reset síncrono activo en alto.
// @port      clk_enable  - Entrada, 1-bit,  Habilitador de reloj.
// @port      s           - Entrada, 32-bit, Superficie de deslizamiento (sfix32_En20).
// @port      alpha       - Entrada, 32-bit, Ganancia integral (sfix32_En12).
// @port      lambda      - Entrada, 32-bit, Ganancia proporcional (sfix32_En12).
// @port      ce_out      - Salida,  1-bit,  Habilitador de salida.
// @port      u           - Salida,  21-bit, Acción de control (sfix21_En20).
//======================================================================

`timescale 1 ns / 1 ns

module stc
          (clk,
           reset,
           clk_enable,
           s,
           alpha,
           lambda,
           ce_out,
           u);


  input   clk;
  input   reset;
  input   clk_enable;
  input   signed [31:0] s;  // sfix32_En20
  input   signed [31:0] alpha;  // sfix32_En12
  input   signed [31:0] lambda;  // sfix32_En12
  output  ce_out;
  output  signed [20:0] u;  // sfix21_En20


  wire enb;
  wire signed [32:0] Abs_y;  // sfix33_En20
  wire signed [32:0] Abs_cast;  // sfix33_En20
  wire signed [31:0] Abs_out1;  // sfix32_En20
  wire signed [31:0] Sqrt_out1;  // sfix32_En20
  wire signed [63:0] Product_mul_temp;  // sfix64_En32
  wire signed [31:0] Product_out1;  // sfix32_En20
  wire signed [31:0] Sign_out1;  // int32
  wire signed [63:0] Product2_mul_temp;  // sfix64_En20
  wire signed [31:0] Product2_out1;  // sfix32_En20
  wire signed [63:0] Product1_out1;  // sfix64_En12
  wire signed [63:0] Discrete_Time_Integrator_indtc;  // sfix64
  wire signed [98:0] gain_mul_temp;  // sfix99_En61
  wire signed [97:0] gain_cast;  // sfix98_En61
  wire signed [31:0] Discrete_Time_Integrator_u_gain;  // sfix32
  wire signed [31:0] Discrete_Time_Integrator_u_dtc;  // sfix32_En20
  reg signed [31:0] Discrete_Time_Integrator_x_reg;  // sfix32_En20
  wire signed [31:0] Discrete_Time_Integrator_u_add;  // sfix32_En20
  wire signed [31:0] Discrete_Time_Integrator_u_sat;  // sfix32_En20
  wire signed [32:0] Sum_add_cast;  // sfix33_En20
  wire signed [32:0] Sum_add_cast_1;  // sfix33_En20
  wire signed [32:0] Sum_add_temp;  // sfix33_En20
  wire signed [20:0] Sum_out1;  // sfix21_En20


  assign enb = clk_enable;

  //--------------------------------------------------------------------
  // 1. Cálculo del término proporcional no-lineal: -λ * |s|^0.5 * sign(s)
  //--------------------------------------------------------------------

  assign Abs_cast = {s[31], s};
  assign Abs_y = (s < 32'sb00000000000000000000000000000000 ?  - (Abs_cast) :
              {s[31], s});
  assign Abs_out1 = Abs_y[31:0];

  Sqrt u_Sqrt (.din(Abs_out1),   // sfix32_En20
               .dout(Sqrt_out1)  // sfix32_En20
               );

  assign Product_mul_temp = lambda * Sqrt_out1;
  assign Product_out1 = Product_mul_temp[43:12];

  assign Sign_out1 = (s > 32'sb00000000000000000000000000000000 ? 32'sb00000000000000000000000000000001 :
              (s < 32'sb00000000000000000000000000000000 ? 32'sb11111111111111111111111111111111 :
              32'sb00000000000000000000000000000000));

  assign Product2_mul_temp = Product_out1 * Sign_out1;
  assign Product2_out1 = Product2_mul_temp[31:0];

  //--------------------------------------------------------------------
  // 2. Cálculo del término integral: z = integral(-α * sign(s))
  //--------------------------------------------------------------------

  assign Product1_out1 = Sign_out1 * alpha;

  assign Discrete_Time_Integrator_indtc = Product1_out1;

  assign gain_mul_temp = 35'sh2BF2BA06F * Discrete_Time_Integrator_indtc;
  assign gain_cast = gain_mul_temp[97:0];
  assign Discrete_Time_Integrator_u_gain = gain_cast[92:61];

  assign Discrete_Time_Integrator_u_dtc = Discrete_Time_Integrator_u_gain;

  assign Discrete_Time_Integrator_u_add = Discrete_Time_Integrator_x_reg + Discrete_Time_Integrator_u_dtc;

  // Integrador con saturación (anti-windup parcial)
  assign Discrete_Time_Integrator_u_sat = (Discrete_Time_Integrator_u_add > 32'sb01111111111111111101011100001010 ? 32'sb01111111111111111101011100001010 :
              Discrete_Time_Integrator_u_add);

  always @(posedge clk or posedge reset)
    begin : Discrete_Time_Integrator_reg_process
      if (reset == 1'b1) begin
        Discrete_Time_Integrator_x_reg <= 32'sb00000000000000000000000000000000;
      end
      else begin
        if (enb) begin
          Discrete_Time_Integrator_x_reg <= Discrete_Time_Integrator_u_sat;
        end
      end
    end

  //--------------------------------------------------------------------
  // 3. Suma final y saturación de salida
  //--------------------------------------------------------------------

  assign Sum_add_cast = {Product2_out1[31], Product2_out1};
  assign Sum_add_cast_1 = {Discrete_Time_Integrator_x_reg[31], Discrete_Time_Integrator_x_reg};
  assign Sum_add_temp = - ($signed(Sum_add_cast) + $signed(Sum_add_cast_1));
  
  // Saturación a +/- 1.0 (sfix21_En20)
  assign Sum_out1 = ((Sum_add_temp[32] == 1'b0) && (Sum_add_temp[31:20] != 12'b000000000000) ? 21'sb011111111111111111111 :
              ((Sum_add_temp[32] == 1'b1) && (Sum_add_temp[31:20] != 12'b111111111111) ? 21'sb100000000000000000000 :
              $signed(Sum_add_temp[20:0])));

  assign u = Sum_out1;

  assign ce_out = clk_enable;

endmodule
