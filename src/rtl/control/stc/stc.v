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
//             después se le sacaron la segmentación y el integrador. Los dos
//             arreglos están comentados donde viven; el del integrador es el
//             que decide si esto es un Super-Twisting o una ley proporcional.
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
  wire signed [63:0] Discrete_Time_Integrator_step_mul;  // sfix64_En40
  wire signed [47:0] Discrete_Time_Integrator_step;  // sfix48_En32
  reg signed [47:0] Discrete_Time_Integrator_x_reg = 48'sd0;  // sfix48_En32
  wire signed [48:0] Discrete_Time_Integrator_u_add;  // sfix49_En32
  wire signed [47:0] Discrete_Time_Integrator_u_sat;  // sfix48_En32
  wire signed [31:0] Discrete_Time_Integrator_z;  // sfix32_En20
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

  // El paso del integrador es alpha * Ts, escrito a mano.
  //
  // Lo que había acá era la constante que dejó HDL Coder, 35'sh2BF2BA06F con
  // la rebanada [92:61]. Esa cuenta multiplica los bits de alpha por 5.12e-9
  // cuando un paso en En20 pide Ts * 2^8 = 1.024e-3: unas 200.000 veces menos.
  // El incremento truncaba a cero para todo alpha por debajo de 47.719 — el
  // registro 0x21 admite hasta 9.999 desde la interfaz — y del integrador no
  // quedaba más que un trinquete de un LSB por ciclo con s < 0, que es el
  // redondeo hacia abajo de un producto negativo y no una integración.
  //
  // O sea que lo que corría no era un Super-Twisting sino la ley proporcional
  // u = -lambda*|s|^0.5*sign(s), que no puede sostener el ciclo de trabajo de
  // equilibrio sin un error permanente de (d_eq/lambda)^2 — un ampere con
  // lambda = 0.5 en el punto de 24 V a 48 V. Alpha no hacía nada, en ningún
  // valor, y por eso el barrido de tb_stc_current tuvo que darle la
  // prealimentación de 2048 para medir algo.
  //
  // El acumulador pasa de En20 a En32, en 48 bits. En En20 el paso de un alpha
  // chico se perdía igual en el redondeo: alpha = 1 da 4,19 LSB por ciclo y
  // alpha = 0,2 menos de uno, con lo que la ganancia efectiva no sería la
  // escrita. Doce bits más de resolución los guardan y la salida sale por una
  // rebanada.
  localparam signed [34:0] TS_STEP = 35'sd1125899907;  // Ts * 2^20, en En28

  assign Product1_out1 = Sign_out1 * alpha;

  assign Discrete_Time_Integrator_step_mul = Product1_out1 * TS_STEP;
  assign Discrete_Time_Integrator_step = Discrete_Time_Integrator_step_mul >>> 28;

  assign Discrete_Time_Integrator_u_add = Discrete_Time_Integrator_x_reg
                                        + Discrete_Time_Integrator_step;

  // Integrador con topes, simétricos y en unidades del ciclo de trabajo.
  //
  // El tope que había miraba un solo lado y estaba puesto en el máximo del
  // sfix32, o sea 2048 en unidades de una salida que satura en +/-1.0: no
  // acotaba nada. Con el integrador andando eso importa. La acción de control
  // satura en +/-1.0 y ahí el lazo queda abierto; sin tope, z sigue creciendo
  // todo lo que dure la saturación y después hay que descargarlo antes de que
  // el control vuelva a responder, que es el arrastre clásico del integrador.
  //
  // Dos veces el rango de la salida deja margen para que z sostenga el punto
  // de operación y algo de corrección encima, y acota el descargue a algo del
  // orden de 1/(alpha*Ts) ciclos.
  localparam signed [47:0] Z_MAX =  48'sd8589934592;  // +2.0 en En32
  localparam signed [47:0] Z_MIN = -48'sd8589934592;  // -2.0 en En32

  assign Discrete_Time_Integrator_u_sat =
      (Discrete_Time_Integrator_u_add > Z_MAX) ? Z_MAX :
      (Discrete_Time_Integrator_u_add < Z_MIN) ? Z_MIN :
      Discrete_Time_Integrator_u_add[47:0];

  always @(posedge clk or posedge reset)
    begin : Discrete_Time_Integrator_reg_process
      if (reset == 1'b1) begin
        Discrete_Time_Integrator_x_reg <= 48'sd0;
      end
      else begin
        if (enb) begin
          Discrete_Time_Integrator_x_reg <= Discrete_Time_Integrator_u_sat;
        end
      end
    end

  // De En32 a En20 son doce bits menos. Con los topes de arriba el valor entra
  // de sobra en los treinta y dos, así que la rebanada no puede recortar.
  assign Discrete_Time_Integrator_z = Discrete_Time_Integrator_x_reg[43:12];

  //--------------------------------------------------------------------
  // 3. Suma final y saturación de salida
  //--------------------------------------------------------------------

  assign Sum_add_cast = {Product2_out1[31], Product2_out1};
  assign Sum_add_cast_1 = {Discrete_Time_Integrator_z[31], Discrete_Time_Integrator_z};
  assign Sum_add_temp = - ($signed(Sum_add_cast) + $signed(Sum_add_cast_1));
  
  // Saturación a +/- 1.0 (sfix21_En20)
  assign Sum_out1 = ((Sum_add_temp[32] == 1'b0) && (Sum_add_temp[31:20] != 12'b000000000000) ? 21'sb011111111111111111111 :
              ((Sum_add_temp[32] == 1'b1) && (Sum_add_temp[31:20] != 12'b111111111111) ? 21'sb100000000000000000000 :
              $signed(Sum_add_temp[20:0])));

  assign u = Sum_out1;

  assign ce_out = clk_enable;

endmodule
