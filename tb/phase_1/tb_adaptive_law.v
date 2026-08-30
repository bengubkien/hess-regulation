//======================================================================
//
// @file       tb_adaptive_law.v
// @brief      Testbench de la ley adaptiva de ganancias.
//
// @author     bengubkien
// @date       2026-08-29
//
//======================================================================

//======================================================================
// @module    tb_adaptive_law
// @brief     Comprueba el sentido de la adaptación, los topes y la escala.
//
// @details
// El banco existe por tres fallas concretas del módulo que generaba HDL
// Coder, y cada una tiene su prueba acá para que no vuelvan:
//
// 1. Comparaba `s` con signo contra el tubo en vez de |s|, así que con la
//    superficie lejos por el lado negativo la ganancia bajaba en vez de subir.
//    Lo prueba "por el lado negativo tambien sube", que es la razón de que
//    todas las pruebas se corran con s positivo y con s negativo.
//
// 2. El incremento del integrador se truncaba a cero, así que lambda no podía
//    crecer nunca. Lo prueba "la ganancia se mueve", que compara contra el
//    valor de arranque y no contra cero.
//
// 3. Las constantes venían en las unidades del modelo, que son 2^W_SHIFT veces
//    más grandes que las que necesita el control. Se comprueba instanciando
//    los dos canales con sus parámetros reales y verificando que lambda_0
//    coincide con la ganancia fija que ya usa control_subsystem: 8100 para el
//    convertidor 1 y 2656 para el 2, en En12. Si alguien reescala mal un
//    canal, esa igualdad se rompe.
//
// Los dos convertidores se prueban en paralelo, con la misma superficie, para
// que una diferencia entre ellos sea de los parámetros y no del estímulo.
//
//======================================================================
`timescale 1ns / 1ps

module tb_adaptive_law;

  localparam CLK_PERIOD = 4000;  // 4 us, el ciclo del lazo

  localparam real Q20 = 1048576.0;
  localparam real Q12 = 4096.0;

  //--------------------------------------------------------------------
  // Constantes de los dos canales
  //--------------------------------------------------------------------
  // Salen del modelo de simulación (chart_45 y chart_37) divididas por el
  // 2^W_SHIFT del canal, y multiplicadas por Ts para el paso del integrador.
  // Convertidor 1 = supercapacitor = canal 2 del trabajo, W_SHIFT = 13.
  // Convertidor 2 = batería        = canal 1 del trabajo, W_SHIFT = 18.
  localparam signed [47:0] SC_L0   = 48'sd2123366400;
  localparam signed [47:0] SC_LMIN = 48'sd849346560 ;
  localparam signed [47:0] SC_LMAX = 48'sd67947724800;
  localparam signed [47:0] SC_WSTP = 48'sd52429     ;
  localparam signed [47:0] SC_GSTP = 48'sd524       ;
  localparam signed [31:0] SC_EPS  = 32'sd2621      ;  // 0.0025
  localparam signed [31:0] SC_ZETA = 32'sd20        ;

  localparam signed [47:0] BT_L0   = 48'sd696320000 ;
  localparam signed [47:0] BT_LMIN = 48'sd69632000  ;
  localparam signed [47:0] BT_LMAX = 48'sd22282240000;
  localparam signed [47:0] BT_WSTP = 48'sd49152     ;
  localparam signed [47:0] BT_GSTP = 48'sd16        ;
  localparam signed [31:0] BT_EPS  = 32'sd104858    ;  // 0.1
  localparam signed [31:0] BT_ZETA = 32'sd10        ;

  // Las ganancias fijas que ya usa control_subsystem en modo desacoplado.
  // lambda_0 de cada canal tiene que dar exactamente esto.
  localparam signed [31:0] SC_FIXED = 32'sd8100;  // 0x1FA4
  localparam signed [31:0] BT_FIXED = 32'sd2656;  // 0x0A60

  reg                clk        = 1'b0;
  reg                reset      = 1'b1;
  reg                clk_enable = 1'b1;
  reg  signed [31:0] s          = 32'sd0;

  wire signed [31:0] lam_sc, alp_sc, lam_bt, alp_bt;
  wire               ce_sc, ce_bt;

  adaptive_law #(
      .LAMBDA_0(SC_L0), .LAMBDA_MIN(SC_LMIN), .LAMBDA_MAX(SC_LMAX),
      .STEP_OMEGA(SC_WSTP), .STEP_GAMMA(SC_GSTP),
      .EPSILON(SC_EPS), .ZETA(SC_ZETA)
  ) DUT_SC (
      .clk(clk), .reset(reset), .clk_enable(clk_enable), .s(s),
      .ce_out(ce_sc), .lambda(lam_sc), .alpha(alp_sc)
  );

  adaptive_law #(
      .LAMBDA_0(BT_L0), .LAMBDA_MIN(BT_LMIN), .LAMBDA_MAX(BT_LMAX),
      .STEP_OMEGA(BT_WSTP), .STEP_GAMMA(BT_GSTP),
      .EPSILON(BT_EPS), .ZETA(BT_ZETA)
  ) DUT_BT (
      .clk(clk), .reset(reset), .clk_enable(clk_enable), .s(s),
      .ce_out(ce_bt), .lambda(lam_bt), .alpha(alp_bt)
  );

  always #(CLK_PERIOD / 2) clk = ~clk;

  integer pass_count  = 0;
  integer fail_count  = 0;
  integer total_tests = 0;

  task check;
    input [511:0] name;
    input         condition;
    begin
      total_tests = total_tests + 1;
      if (condition) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s", name);
      end
    end
  endtask

  function signed [31:0] to_en20; input real x; begin to_en20 = $rtoi(x * Q20); end endfunction

  // Mantiene s durante n ciclos y guarda cuánto se movió cada lambda.
  integer sc_before, sc_after, bt_before, bt_after;
  task hold;
    input real    value;
    input integer n;
    input [511:0] label;
    begin
      s = to_en20(value);
      @(negedge clk);
      sc_before = lam_sc; bt_before = lam_bt;
      repeat (n) @(negedge clk);
      sc_after = lam_sc; bt_after = lam_bt;
      $display("    %0s (s = %0.4f): conv1 %0d -> %0d (%+0d)   conv2 %0d -> %0d (%+0d)",
               label, value, sc_before, sc_after, sc_after - sc_before,
               bt_before, bt_after, bt_after - bt_before);
    end
  endtask

  initial begin
    $display("========================================");
    $display(" Ley adaptiva de ganancias");
    $display("========================================");

    //------------------------------------------------------------------
    // 1. Arranque, y la escala
    //------------------------------------------------------------------
    // Se mira todavía en reset, antes de que la ley dé su primer paso.
    reset = 1'b1;
    repeat (2) @(negedge clk);

    $display("    en reset: conv1 lambda = %0d, conv2 lambda = %0d", lam_sc, lam_bt);
    check("conv 1 arranca en la ganancia fija del modo desacoplado",
          lam_sc == SC_FIXED);
    check("conv 2 arranca en la ganancia fija del modo desacoplado",
          lam_bt == BT_FIXED);
    check("conv 1: alpha es zeta por lambda", alp_sc == SC_ZETA * lam_sc);
    check("conv 2: alpha es zeta por lambda", alp_bt == BT_ZETA * lam_bt);

    reset = 1'b0;

    //------------------------------------------------------------------
    // 2. Fuera del tubo la ganancia sube, y se mueve de verdad
    //------------------------------------------------------------------
    hold(1.0, 200, "fuera del tubo, positivo");
    check("conv 1: la ganancia se mueve", sc_after != sc_before);
    check("conv 2: la ganancia se mueve", bt_after != bt_before);
    check("conv 1: fuera del tubo sube", sc_after > sc_before);
    check("conv 2: fuera del tubo sube", bt_after > bt_before);

    //------------------------------------------------------------------
    // 3. Adentro del tubo baja
    //------------------------------------------------------------------
    hold(0.0, 200, "adentro del tubo    ");
    check("conv 1: dentro del tubo baja", sc_after < sc_before);
    check("conv 2: dentro del tubo baja", bt_after < bt_before);

    //------------------------------------------------------------------
    // 4. Simetría: la prueba que motivó todo
    //------------------------------------------------------------------
    // s = -1 está tan lejos del deslizamiento como s = +1. Comparando con
    // signo en vez de |s|, este caso bajaba la ganancia.
    hold(-1.0, 200, "fuera del tubo, NEGATIVO");
    check("conv 1: por el lado negativo tambien sube", sc_after > sc_before);
    check("conv 2: por el lado negativo tambien sube", bt_after > bt_before);

    //------------------------------------------------------------------
    // 5. El tubo está donde dice estar
    //------------------------------------------------------------------
    // Los dos canales tienen tubos muy distintos: 0.0025 y 0.1. Con s = 0.01
    // el convertidor 1 está afuera y el 2 adentro, así que sus ganancias
    // tienen que moverse en sentidos opuestos. Es lo que distingue que cada
    // canal use su propio epsilon de que los dos usen el mismo.
    hold(0.01, 200, "entre los dos tubos ");
    check("conv 1 (tubo 0.0025) ve 0.01 como afuera y sube", sc_after > sc_before);
    check("conv 2 (tubo 0.1) ve 0.01 como adentro y baja",   bt_after < bt_before);

    //------------------------------------------------------------------
    // 6. Piso
    //------------------------------------------------------------------
    // Por debajo del piso la ley empuja hacia arriba con gamma, así que la
    // ganancia no puede irse a cero y apagar el control sola.
    $display("    (dejando caer las ganancias hasta el piso)");
    s = to_en20(0.0);
    repeat (400000) @(negedge clk);
    $display("    tras la caida: conv1 = %0d (piso %0d), conv2 = %0d (piso %0d)",
             lam_sc, SC_LMIN >>> 18, lam_bt, BT_LMIN >>> 18);
    // Se tolera un LSB por debajo, y no es una concesion: la ley del trabajo
    // entra en la rama de gamma cuando lambda <= lambda_min, o sea que para
    // activarla lambda tiene que bajar del piso. El paso con el que lo cruza
    // vale 0.2 de un LSB de la salida en En30, pero el truncado al pasar a
    // En12 lo muestra como un LSB entero. Son 0.0002 sobre un piso de 0.79.
    // Exigir igualdad exacta seria exigir que la ley no pueda entrar en la
    // rama que la sostiene.
    check("conv 1 no cae mas de un LSB por debajo del piso",
          lam_sc >= (SC_LMIN >>> 18) - 1);
    check("conv 2 no cae mas de un LSB por debajo del piso",
          lam_bt >= (BT_LMIN >>> 18) - 1);
    check("y se queda ahi, no sigue cayendo",
          lam_sc <= (SC_LMIN >>> 18) + 1 && lam_bt <= (BT_LMIN >>> 18) + 1);

    //------------------------------------------------------------------
    // 7. Techo
    //------------------------------------------------------------------
    // No está en el trabajo. Existe porque una superficie que se queda afuera
    // del tubo — una medición rota, una referencia imposible — haría crecer
    // lambda sin límite, y una ganancia enorme satura el ciclo de trabajo de
    // forma permanente.
    $display("    (empujando las ganancias contra el techo)");
    s = to_en20(1.0);
    repeat (2000000) @(negedge clk);
    $display("    tras la subida: conv1 = %0d (techo %0d), conv2 = %0d (techo %0d)",
             lam_sc, SC_LMAX >>> 18, lam_bt, BT_LMAX >>> 18);
    check("conv 1 no pasa del techo", lam_sc <= (SC_LMAX >>> 18));
    check("conv 2 no pasa del techo", lam_bt <= (BT_LMAX >>> 18));
    check("conv 1 llego efectivamente al techo", lam_sc == (SC_LMAX >>> 18));
    check("alpha sigue a lambda en el techo", alp_sc == SC_ZETA * lam_sc);

    //------------------------------------------------------------------
    // 8. El reset devuelve la ley a su punto de partida
    //------------------------------------------------------------------
    // El subsistema mantiene la ley en reset mientras está apagada, de modo
    // que encenderla siempre arranca de lambda_0 y no de donde haya quedado la
    // vez anterior.
    reset = 1'b1;
    @(negedge clk);
    check("el reset devuelve conv 1 a lambda_0", lam_sc == SC_FIXED);
    check("el reset devuelve conv 2 a lambda_0", lam_bt == BT_FIXED);

    //------------------------------------------------------------------
    $display("========================================");
    $display(" LEY ADAPTIVA: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0) $display(" *** %0d FALLIDOS ***", fail_count);
    else $display(" TODOS LOS TESTS APROBADOS");
    $display("========================================");
    $finish;
  end

endmodule
