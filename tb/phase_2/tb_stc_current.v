//======================================================================
//
// @file       tb_stc_current.v
// @brief      Experimento del paso 1: un convertidor solo, con superficie de
//             corriente pura, barriendo la ganancia del Super-Twisting.
//
// @author     bengubkien
// @date       2026-08-27
//
//======================================================================

//======================================================================
// @module    tb_stc_current
// @brief     Mide si la corriente sigue a su referencia y con cuánto ruido.
//
// @details
// Este banco NO es el del sistema completo. Modela un solo convertidor contra
// un bus rígido, que es la situación de puesta en marcha: el convertidor de la
// batería alimentando una fuente de 48 V que no se mueve. El banco del
// subsistema no sirve para esto, porque ahí el bus lo sostienen los propios
// convertidores y con superficies de corriente pura nadie lo regula: se
// dispara y lo que se mide es eso y no el seguimiento de corriente.
//
// Planta, la misma que usa tb_control_subsystem para la rama de la batería:
//
//     di/dt = (v_bat - (1 - d) * v_bus) / L
//
// con v_bat = 24 V, v_bus = 48 V fijo y L = 200 uH. El equilibrio queda en
// d = 0.5, cómodamente lejos de los dos extremos del PWM, así que si el ciclo
// de trabajo termina pegado a un extremo es el control y no el punto de
// operación.
//
// Qué se barre y por qué: una grilla de lambda contra alpha, las dos por
// separado. Antes alpha iba atada a 20*lambda, que es la relación
// alpha = 2*epsilon*lambda del trabajo publicado con epsilon = 10, y con una
// sola variable no hay forma de distinguir qué hace cada una.
//
// Atarlas tenía sentido mientras el integrador de stc.v no integraba: alpha no
// hacía nada en ningún valor, así que el barrido medía lambda sola y la
// prealimentación puesta a mano sostenía el punto de operación (ver FF_DUTY).
// Arreglado el integrador, con FF_DUTY en 0 y la grilla separada, cada ganancia
// se ve por lo que hace:
//
//   lambda decide el error de régimen, que es lo que este banco mide. Sube
//          rápido con ella: 0.05 da 1.7 mA y 0.5 da 183 mA.
//   alpha  decide cuánto tarda z en llegar al ciclo de trabajo de equilibrio,
//          0.5/(alpha*Ts) ciclos, y casi no toca el error de régimen. Por eso
//          las columnas de la grilla salen casi iguales entre sí: es el
//          resultado esperado, no un barrido que no está midiendo nada.
//
// El par que trae el RTL por defecto, lambda = 0.1 con alpha = 100, está en la
// grilla a propósito: es el punto que hay que poder mirar sin recompilar.
//
// La cuenta que anticipa el resultado, y que conviene tener a mano antes de
// culpar a la sintonía:
//
//   El STC arrastra 28 ciclos de retardo por la raíz cuadrada segmentada, que
//   a 250 kHz son 112 us. Con el ciclo de trabajo en cero el inductor ve
//   v_bat - v_bus = -24 V, o sea di/dt = -24 V / 200 uH = -0.48 A por ciclo.
//   En los 28 ciclos que el control tarda en ver su propia acción, la
//   corriente ya se movió 28 * 0.48 = 13.4 A.
//
//   La referencia de este ensayo es 2 A. Ninguna ganancia arregla eso: el
//   control no puede regular 2 A si su propia acción mueve la corriente 13 A
//   antes de que él la observe. Bajar la ganancia no achica esa excursión,
//   sólo deja de corregir.
//
// Por eso el criterio de abajo mira las dos cosas. Un punto sin extremos pero
// con error enorme no es un control suave, es un control que no controla.
//
// Qué se informa por cada punto:
//   - error medio de corriente en régimen, en amperes;
//   - porcentaje de muestras con el ciclo de trabajo pegado a un extremo;
//   - saltos de extremo a extremo entre muestras consecutivas, que es la
//     medida directa del castañeo.
//
//======================================================================
`timescale 1ns / 1ps

module tb_stc_current;

  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  localparam CLK_PERIOD = 4000;  // 4 us, el período del lazo

  localparam signed [63:0] ONE_Q20     = 64'sd1048576;
  localparam signed [63:0] TS_OVER_L   = 64'sd20972;   // (4us / 200uH) << 20
  localparam signed [63:0] V_BAT_Q20   = 24 * ONE_Q20;
  localparam signed [63:0] V_BUS_Q20   = 48 * ONE_Q20;

  // El integrador tiene que rampar solo hasta d = 0.5, y eso son
  // 0.5/(alpha*Ts) ciclos: 2500 con alpha = 50, 1250 con 100, 625 con 200.
  // 7500 (30 ms) deja factor tres sobre el punto más lento de la grilla. Los
  // 2500 que había alcanzaban justo para alpha = 50 y para nada por debajo,
  // que es de dónde salían los errores enormes de los puntos de alpha chico.
  localparam integer SETTLE_TICKS  = 7500;  // 30 ms para llegar al régimen
  localparam integer MEASURE_TICKS = 1250;  // 5 ms de medición

  // Límite de corriente del ensayo. Un convertidor real tiene protección y un
  // inductor que satura; sin un tope acá la corriente rampa sin fin cuando el
  // control se queda pegado a un extremo, desborda los 32 bits de la medición
  // y vuelve envuelta con el signo cambiado, que es un artificio del banco y
  // no algo que pase en la mesa.
  localparam signed [63:0] I_LIMIT_Q20 = 20 * ONE_Q20;  // +/- 20 A

  // Error medio por encima del cual el punto no cuenta como control, aunque
  // el ciclo de trabajo nunca toque un extremo.
  localparam real ERR_LIMIT_A = 0.25;

  localparam [11:0] D_RAIL_HI = 12'd3686;   // el límite del 90 % del PWM
  localparam [11:0] D_RAIL_LO = 12'd0;

  //--------------------------------------------------------------------
  // Señales
  //--------------------------------------------------------------------
  reg                clk;
  reg                stc_reset;      // activo en alto, como lo quiere stc.v
  reg  signed [31:0] i_ref;
  reg  signed [31:0] lambda;
  reg  signed [31:0] alpha;

  wire signed [31:0] s;
  wire signed [20:0] u;
  wire        [11:0] d;

  reg  signed [63:0] i_q20;
  reg  signed [31:0] i_meas;

  //--------------------------------------------------------------------
  // DUT: superficie, controlador y armado del ciclo de trabajo
  //--------------------------------------------------------------------
  s_current SURFACE_INST (
      .i    (i_meas),
      .i_ref(i_ref),
      .s    (s)
  );

  stc STC_INST (
      .clk       (clk),
      .reset     (stc_reset),
      .clk_enable(1'b1),
      .s         (s),
      .alpha     (alpha),
      .lambda    (lambda),
      .ce_out    (),
      .u         (u)
  );

  // Prealimentación del ensayo. El valor es el mismo que entregaría
  // feedforward_voltage en este punto de operación: d = 1 - v_bat/v_bus =
  // 1 - 24/48 = 0.5, o sea 2048 en ufix12_En12.
  //
  // Estaba fija en 2048 y era una muleta que ocultaba el estado real del
  // controlador: hasta el arreglo del integrador de stc.v el término integral
  // no integraba, así que el ciclo de trabajo de equilibrio lo ponía esta
  // constante y no el control. El barrido informaba errores chicos con un
  // Super-Twisting que era en realidad la ley proporcional sola, y alpha, que
  // recorría 20*lambda, no cambiaba nada.
  //
  // Con FF_DUTY en 0 el control tiene que llegar solo al ciclo de trabajo de
  // operación, que es el ensayo honesto del algoritmo: ahí alpha fija el
  // tiempo de rampa, 0.5/(alpha*Ts), y SETTLE_TICKS tiene que darle margen
  // para ese número. Por eso la grilla no baja de alpha = 50.
  localparam [11:0] FF_DUTY = 12'd0;

  duty_cycle_calculator DUTY_INST (
      .duty_cycle_ff   (FF_DUTY),
      .duty_cycle_fb   (u),
      .duty_cycle_final(d)
  );

  //--------------------------------------------------------------------
  // Planta: un inductor contra un bus rígido
  //--------------------------------------------------------------------
  reg signed [63:0] d_q20, om_d_q20, temp;

  always @(posedge clk) begin
    if (stc_reset) begin
      i_q20  <= 64'sd0;
      i_meas <= 32'sd0;
    end else begin
      d_q20    = (!(^d === 1'bx)) ? ({52'd0, d} << 8) : 64'sd524288;
      om_d_q20 = ONE_Q20 - d_q20;

      temp = (om_d_q20 * V_BUS_Q20) >>> 20;
      temp = ((V_BAT_Q20 - temp) * TS_OVER_L) >>> 20;

      if (i_q20 + temp > I_LIMIT_Q20)       i_q20 <= I_LIMIT_Q20;
      else if (i_q20 + temp < -I_LIMIT_Q20) i_q20 <= -I_LIMIT_Q20;
      else                                  i_q20 <= i_q20 + temp;

      i_meas <= i_q20[31:0];
    end
  end

  //--------------------------------------------------------------------
  // Reloj
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_PERIOD / 2) clk = ~clk;

  //--------------------------------------------------------------------
  // Medición
  //--------------------------------------------------------------------
  integer      k;
  integer      rail_count;
  integer      flip_count;
  real         err_sum;
  real         err_mean;
  real         rail_pct;
  real         flip_pct;
  reg  [11:0]  d_prev;
  integer      diff;

  integer      fail_count = 0;

  task run_point;
    input signed [31:0] lambda_in;
    input signed [31:0] alpha_in;
    input real          lambda_real;
    begin
      // Arranque en frío para cada punto: el integrador del STC guarda el
      // punto de operación, así que dejarlo cargado del punto anterior
      // mezclaría las dos sintonías.
      stc_reset = 1'b1;
      lambda    = lambda_in;
      alpha     = alpha_in;
      i_ref     = 2 * $signed(ONE_Q20[31:0]);   // 2 A
      repeat (100) @(posedge clk);
      stc_reset = 1'b0;

      repeat (SETTLE_TICKS) @(posedge clk);

      rail_count = 0;
      flip_count = 0;
      err_sum    = 0.0;
      d_prev     = d;

      for (k = 0; k < MEASURE_TICKS; k = k + 1) begin
        @(posedge clk);
        err_sum = err_sum + (($itor(i_meas) - $itor(i_ref)) / 1048576.0 >= 0.0
                             ? ($itor(i_meas) - $itor(i_ref)) / 1048576.0
                             : ($itor(i_ref) - $itor(i_meas)) / 1048576.0);
        if (d == D_RAIL_HI || d == D_RAIL_LO) rail_count = rail_count + 1;
        diff = $signed({1'b0, d}) - $signed({1'b0, d_prev});
        if (diff < 0) diff = -diff;
        if (diff > 1800) flip_count = flip_count + 1;
        d_prev = d;
      end

      err_mean = err_sum / MEASURE_TICKS;
      rail_pct = (100.0 * rail_count) / MEASURE_TICKS;
      flip_pct = (100.0 * flip_count) / MEASURE_TICKS;

      $display("  lambda=%8.3f  alpha=%9.3f | error medio %7.4f A | extremo %6.2f %% | saltos %6.2f %%",
               lambda_real, $itor(alpha) / 4096.0, err_mean, rail_pct, flip_pct);

      // Un punto cuenta como control si el ciclo de trabajo pasa la mayor
      // parte del tiempo fuera de los extremos Y además la corriente se
      // parece a su referencia. Con una sola de las dos condiciones se cuela
      // el caso de ganancia tan baja que el control no corrige nada: nunca
      // toca un extremo, y la corriente se va al límite del ensayo.
      if (rail_pct < 50.0 && err_mean < ERR_LIMIT_A) begin
        $display("             ^ utilizable: sigue la referencia sin pegarse a los extremos");
      end else begin
        fail_count = fail_count + 1;
        if (rail_pct >= 50.0)
          $display("             ^ descartado: el ciclo de trabajo vive en los extremos");
        else
          $display("             ^ descartado: no se pega a los extremos pero tampoco sigue la referencia");
      end
    end
  endtask

  //--------------------------------------------------------------------
  // Secuencia
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Paso 1: STC con superficie de corriente");
    $display(" Un convertidor, bus rigido, referencia 2 A");
    $display("========================================");

    // La grilla: cuatro lambdas por tres alphas. lambda barre el rango donde
    // la cuenta dice que está el punto útil -- el término proporcional es
    // lambda*|s|^0.5 y la salida satura en +/-1.0, así que con errores de
    // corriente del orden de 0.5 A hace falta lambda por debajo de la unidad;
    // los 50 que traía el diseño dan 35 y saturan antes de empezar. alpha
    // barre un factor cuatro para que se vea que mueve el transitorio y no el
    // error de régimen.
    //
    // OJO: esta grilla ya no contiene el par de encendido del RTL. Desde el
    // barrido del 2026-09-15 ese par es lambda = 0.01, alpha = 2, y los dos
    // caen por debajo de lo que se barre acá. No es una omisión que haya que
    // tapar extendiendo la grilla: este banco corre contra la rama de la
    // batería a 24 V / 48 V con 200 uH y referencia de 2 A, y las ganancias
    // nuevas se midieron en la rama del supercapacitor a 12.19 / 18.28 V con
    // referencia de 0.5 A. Son puntos de operación distintos y un barrido no
    // dice nada del otro. Lo que haría falta es un segundo punto de operación
    // en este banco; ver docs/stc-gain-sweep-2026-09-15.md.

    run_point(32'sh000000CD, 32'sh00032000,   0.050);
    run_point(32'sh000000CD, 32'sh00064000,   0.050);
    run_point(32'sh000000CD, 32'sh000C8000,   0.050);

    run_point(32'sh0000019A, 32'sh00032000,   0.100);
    run_point(32'sh0000019A, 32'sh00064000,   0.100);  // el par de encendido hasta 2026-09-15
    run_point(32'sh0000019A, 32'sh000C8000,   0.100);

    run_point(32'sh00000333, 32'sh00032000,   0.200);
    run_point(32'sh00000333, 32'sh00064000,   0.200);
    run_point(32'sh00000333, 32'sh000C8000,   0.200);

    run_point(32'sh00000800, 32'sh00032000,   0.500);
    run_point(32'sh00000800, 32'sh00064000,   0.500);
    run_point(32'sh00000800, 32'sh000C8000,   0.500);

    $display("========================================");
    $display(" %0d de 12 combinaciones controlan la corriente", 12 - fail_count);
    // La misma línea de veredicto que el resto de la suite, para que un
    // script pueda decir si el banco pasó sin entender qué mide.
    if (fail_count == 0) $display(" TODOS LOS TESTS APROBADOS");
    else                 $display(" *** %0d FALLIDOS ***", fail_count);
    $display("========================================");
    $stop;
  end

endmodule
