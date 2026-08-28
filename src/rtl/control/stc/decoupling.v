//======================================================================
//
// @file       decoupling.v
// @brief      Desacoplamiento difeomórfico: convierte la acción del
//             Super-Twisting en ciclos de trabajo.
//
// @author     bengubkien
// @date       2026-08-27
//
//======================================================================

//======================================================================
// @module    decoupling
// @brief     Invierte la matriz de ganancia de entrada de la planta.
//
// @details
// La salida del Super-Twisting no es un ciclo de trabajo. Es la w del modelo
// de Simulink (la nu del trabajo publicado), una acción que vive en el espacio
// de la derivada de la superficie. Para llevarla a ciclo de trabajo hay que
// dividirla por la ganancia de entrada de la planta, y esa ganancia depende de
// v_bus y de las corrientes, así que no se puede plegar en una constante.
//
// Este bloque faltaba en el RTL. El modelo de generación de HDL (STC.slx) sólo
// contiene s_1, s_2, stc y adaptive_law; el desacoplamiento vive en el modelo
// de simulación (Control.slx, subsistema "Desacoplamiento") y nunca se
// tradujo. Esa ausencia es la que obligaba a usar lambda del orden de la
// unidad en vez de las 1.7e5 del trabajo: lambda estaba absorbiendo el 1/b.
//
// Las ecuaciones, tomadas del subsistema de Simulink:
//
//     u_1 = -L_BL * w_1 / v_bus
//
//     u_2 = ( w_2 - u_1 * i_bat / C_bus )
//           / ( i_sc / C_bus - k_2 * v_bus / L_SC )
//
// Es triangular: se resuelve el canal 1 y su resultado entra en el canal 2.
// Ese término u_1 * i_bat / C_bus es el acoplamiento cruzado que el trabajo
// señala, el que hace que la acción del convertidor de la batería aparezca en
// la dinámica de la superficie del bus.
//
// --- Sobre la escala de w ---------------------------------------------
//
// stc.v entrega su acción saturada en +/-1.0 (sfix21_En20), y en el espacio de
// la derivada de la superficie hacen falta valores del orden de 2.4e5. En vez
// de reformatear el camino de datos entero del STC -- cuya aritmética interna
// se satura en +/-2048 mucho antes que su salida, así que no alcanzaría con
// ensanchar el puerto -- se toma esa salida como un w normalizado y se lo
// escala acá por una constante:
//
//     w_i = w_gorro_i * 2^W_SHIFT_i
//
// La escala es una constante y no reintroduce dependencia del punto de
// operación: lo que varía (v_bus, i_sc, i_bat) se sigue dividiendo de verdad,
// que es de lo que se trata el desacoplamiento. Lo único que cambia es que las
// ganancias del RTL son las del trabajo divididas por 2^W_SHIFT:
//
//     lambda_rtl = lambda_publicado / 2^W_SHIFT
//
// y esa división se aplica igual a lambda_0, lambda_min y omega de la ley
// adaptiva, mientras que zeta (la relación alpha/lambda) y mu (el tubo, que se
// compara contra |s| y no contra la ganancia) quedan intactos. O sea que la
// dinámica de adaptación se conserva exactamente.
//
// Los valores por omisión ponen la saturación de w_gorro cerca del ciclo de
// trabajo unitario: con w_gorro = 1 sale u = 1.09 en el canal 1 y 0.84 en el
// canal 2, con los parámetros nominales de la planta.
//
// --- Sobre los topes de los denominadores -----------------------------
//
// Los dos denominadores pueden pasar por cero, y no sólo en el arranque:
//
//   - v_bus arranca en cero antes de precargar el bus.
//   - El denominador del canal 2 se anula cuando i_sc = k_2*v_bus*C_bus/L_SC,
//     que con los valores de esta planta son 13.2 A a 24 V y 26.4 A a 48 V.
//     Esas son corrientes de supercapacitor perfectamente normales: el SC está
//     justamente para absorber transitorios de esa magnitud.
//
// O sea que la singularidad está adentro de la zona de operación, no en un
// borde raro. Es una propiedad del desacoplamiento publicado, no de esta
// implementación: el trabajo supone la matriz de entrada invertible sobre la
// región de operación y esto dice dónde deja de serlo.
//
// La respuesta acá es acotar cada denominador lejos de cero, conservando su
// signo. El cociente que sale cerca de la singularidad no es el correcto, pero
// es un número acotado, y duty_cycle_calculator lo satura después entre 0 y
// 90 %: no puede pedirle a la etapa de potencia nada que no aguante. La
// alternativa era marcar el dato como inválido y congelar el ciclo de trabajo,
// que es más correcto y bastante más cableado; si el tope resulta molesto en
// la mesa, ese es el camino.
//
// @param     V_BUS_MIN  - Tope inferior de |v_bus|, en En20.
// @param     DEN2_MIN   - Tope inferior de |denominador 2|, en En8.
// @param     W1_SHIFT   - Escala del canal 1: w_1 = w_gorro_1 * 2^W1_SHIFT.
// @param     W2_SHIFT   - Escala del canal 2.
//
// @port      w_1     - Entrada, 21-bit (sfix21_En20), Acción del STC canal 1,
//                                       normalizada en +/-1.0.
// @port      w_2     - Entrada, 21-bit (sfix21_En20), Ídem canal 2.
// @port      i_bat   - Entrada, 32-bit (sfix32_En20), Corriente de batería.
// @port      i_sc    - Entrada, 32-bit (sfix32_En20), Corriente de SC.
// @port      v_bus   - Entrada, 32-bit (sfix32_En20), Tensión del bus.
// @port      u_1     - Salida , 21-bit (sfix21_En20), Ciclo de trabajo 1.
// @port      u_2     - Salida , 21-bit (sfix21_En20), Ciclo de trabajo 2.
// @port      clamped - Salida ,  2-bit, Bit por canal: el tope está actuando.
//                                       Sólo para diagnóstico y telemetría.
//======================================================================

`timescale 1ns / 1ps

module decoupling #(
    // 5 V. Por debajo de eso el bus no está en condiciones de que se lo
    // controle, así que el valor del cociente da igual mientras sea acotado.
    parameter signed [31:0] V_BUS_MIN = 32'sd5242880,   // 5.0 en En20
    // 1000 V/s en En8. El denominador típico ronda los 9700, así que el tope
    // sólo actúa en la vecindad de la singularidad.
    parameter signed [31:0] DEN2_MIN  = 32'sd256000,    // 1000.0 en En8
    // 2^18 = 262144, del orden de b_1 = v_bus/L_BL = 2.4e5.
    parameter integer       W1_SHIFT  = 18,
    // 2^13 = 8192, del orden de b_2 en el punto de operación (~9.7e3).
    parameter integer       W2_SHIFT  = 13
) (
    input  wire signed [20:0] w_1    ,
    input  wire signed [20:0] w_2    ,
    input  wire signed [31:0] i_bat  ,
    input  wire signed [31:0] i_sc   ,
    input  wire signed [31:0] v_bus  ,
    output wire signed [20:0] u_1    ,
    output wire signed [20:0] u_2    ,
    output wire        [ 1:0] clamped
);

  //------------------------------------------------------------------
  // Constantes de la planta
  //------------------------------------------------------------------
  // L_BL = L_SC = 200e-6 H, C_bus = 2200e-6 F, k_2 = 0.05.
  //
  // Cada una se guarda con los bits fraccionarios que hacen falta para no
  // perder precisión en su producto, no con un formato común.
  localparam signed [63:0] L_EN32      = 64'sd858993;    // 200e-6 en En32
  localparam signed [63:0] INV_C_EN12  = 64'sd1861818;   // 1/2200e-6 en En12
  localparam signed [63:0] K2_OVER_L   = 64'sd250;       // k_2/L_SC = 250, entero

  //------------------------------------------------------------------
  // Canal 1:  u_1 = -L_BL * w_1 / v_bus
  //------------------------------------------------------------------
  // w_gorro_1 llega en En20; se lo escala a w_1 corriéndolo W1_SHIFT lugares,
  // se lo multiplica por L en En32 y se vuelve a En20.
  wire signed [63:0] w1_ext    = {{43{w_1[20]}}, w_1};
  wire signed [63:0] w1_scaled = w1_ext <<< W1_SHIFT;
  wire signed [63:0] num1_full = (w1_scaled * L_EN32) >>> 32;
  wire signed [31:0] num1      = num1_full[31:0];

  // Tope de v_bus conservando el signo. El bus es positivo en operación; el
  // caso negativo se cubre igual por si la medición cruza cero con ruido.
  wire               vb_neg   = v_bus[31];
  wire signed [31:0] vb_mag   = vb_neg ? -v_bus : v_bus;
  wire               vb_small = (vb_mag < V_BUS_MIN);
  wire signed [31:0] vb_c     = vb_small ? (vb_neg ? -V_BUS_MIN : V_BUS_MIN)
                                         : v_bus;

  wire signed [31:0] q1;
  divider #(.WIDTH(32), .FRAC(20)) DIV_U1 (
      .num (num1),
      .den (vb_c),
      .quot(q1  )
  );

  wire signed [31:0] u1_full = -q1;

  //------------------------------------------------------------------
  // Canal 2
  //------------------------------------------------------------------
  // Numerador y denominador se llevan los dos a En8. El divisor entrega el
  // cociente en En20 mientras sus dos entradas compartan formato, así que el
  // formato intermedio sólo tiene que ser lo bastante ancho para los valores,
  // no para el resultado.

  // i / C_bus, en En8: En20 * En12 = En32, se baja 24.
  wire signed [63:0] isc_ext   = {{32{i_sc[31]}},  i_sc};
  wire signed [63:0] ibat_ext  = {{32{i_bat[31]}}, i_bat};
  wire signed [63:0] isc_ovC   = (isc_ext  * INV_C_EN12) >>> 24;
  wire signed [63:0] ibat_ovC  = (ibat_ext * INV_C_EN12) >>> 24;

  // k_2 * v_bus / L_SC = 250 * v_bus, en En8: En20 * En0 = En20, se baja 12.
  wire signed [63:0] vb_ext    = {{32{v_bus[31]}}, v_bus};
  wire signed [63:0] k2vb_ovL  = (vb_ext * K2_OVER_L) >>> 12;

  wire signed [63:0] den2_full = isc_ovC - k2vb_ovL;
  wire signed [31:0] den2      = den2_full[31:0];

  wire               d2_neg   = den2[31];
  wire signed [31:0] d2_mag   = d2_neg ? -den2 : den2;
  wire               d2_small = (d2_mag < DEN2_MIN);
  wire signed [31:0] den2_c   = d2_small ? (d2_neg ? -DEN2_MIN : DEN2_MIN)
                                         : den2;

  // u_1 * i_bat / C_bus, en En8: En20 * En8 = En28, se baja 20.
  wire signed [63:0] u1_ext    = {{32{u1_full[31]}}, u1_full};
  wire signed [63:0] cross     = (u1_ext * ibat_ovC) >>> 20;

  // w_gorro_2 en En20, escalado por 2^W2_SHIFT y llevado a En8: el
  // corrimiento neto es W2_SHIFT - 12.
  wire signed [63:0] w2_ext    = {{43{w_2[20]}}, w_2};
  wire signed [63:0] w2_en8    = (W2_SHIFT >= 12) ? (w2_ext <<< (W2_SHIFT - 12))
                                                  : (w2_ext >>> (12 - W2_SHIFT));
  wire signed [63:0] num2_full = w2_en8 - cross;
  wire signed [31:0] num2      = num2_full[31:0];

  wire signed [31:0] u2_full;
  divider #(.WIDTH(32), .FRAC(20)) DIV_U2 (
      .num (num2  ),
      .den (den2_c),
      .quot(u2_full)
  );

  //------------------------------------------------------------------
  // Saturación a +/- 1.0 (sfix21_En20)
  //------------------------------------------------------------------
  // duty_cycle_calculator vuelve a saturar después, pero acortar acá evita
  // que un cociente enorme se envuelva al recortarlo a 21 bits.
  localparam signed [31:0] SAT_POS = 32'sd1048575;   //  0.999999
  localparam signed [31:0] SAT_NEG = -32'sd1048576;  // -1.0

  function signed [20:0] saturate;
    input signed [31:0] x;
    begin
      // Los topes se recortan de las constantes de 32 bits en vez de
      // escribirse otra vez en 21: 21'sh100000 es el valor correcto, pero es
      // un literal de 24 bits truncado a 21 y el compilador avisa. Sobre una
      // constante de saturación, un aviso de "no entra" es justo el que hace
      // dudar de si el tope está bien.
      if (x > SAT_POS)      saturate = SAT_POS[20:0];
      else if (x < SAT_NEG) saturate = SAT_NEG[20:0];
      else                  saturate = x[20:0];
    end
  endfunction

  // Los dos ciclos de trabajo salen negados respecto de lo que calcula
  // Simulink, porque las dos plantas no llaman "u" a lo mismo.
  //
  // En el modelo, u es el complemento del ciclo de trabajo; acá d es el ciclo
  // de la llave inferior, que es lo que consume pwm_generator. O sea
  // d = 1 - u_simulink, y por lo tanto B_nuestra = -B_simulink:
  //
  //     d = B_nuestra^-1 * w = -B_simulink^-1 * w = -u_simulink
  //
  // Se niega sólo la salida. El u_1 que entra en el término cruzado queda en
  // la convención de Simulink, porque ese término es interior a la inversa de
  // la matriz y no una acción sobre la planta.
  //
  // Sin esta negación el lazo realimenta en positivo: con las ganancias del
  // trabajo, tb_control_subsystem diverge hasta +/-600 V de bus.
  assign u_1 = saturate(-u1_full);
  assign u_2 = saturate(-u2_full);

  assign clamped = {d2_small, vb_small};

endmodule
