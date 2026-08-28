//======================================================================
//
// @file       tb_decoupling.v
// @brief      Testbench del desacoplamiento difeomórfico.
//
// @author     bengubkien
// @date       2026-08-27
//
//======================================================================

//======================================================================
// @module    tb_decoupling
// @brief     Verifica las dos ecuaciones, el acoplamiento cruzado y los topes.
//
// @details
// Los valores esperados se calculan acá con reales, a partir de las mismas
// ecuaciones del subsistema de Simulink, y se comparan contra el resultado en
// punto fijo con una tolerancia. La tolerancia existe porque el DUT trabaja en
// En8 y En20 con truncamiento; no es para tapar errores, y está puesta un par
// de órdenes de magnitud por debajo de las diferencias que importarían.
//
// Lo que se comprueba:
// 1. El canal 1 en el punto de operación, donde el resultado se puede
//    escribir a mano: u_1 = -L*w_1/v_bus.
// 2. Que el signo de w se propague a u.
// 3. El canal 2 con w_1 = 0, o sea sin acoplamiento cruzado.
// 4. El canal 2 con w_1 distinto de cero, que es lo que ejercita el término
//    cruzado. Sin él, este caso y el anterior darían lo mismo.
// 5. Los dos topes: v_bus por debajo del mínimo y el denominador del canal 2
//    en la vecindad de su singularidad (i_sc = 26.4 A a 48 V).
//
//======================================================================
`timescale 1ns / 1ps

module tb_decoupling;

  localparam real L_BL  = 200e-6;
  localparam real L_SC  = 200e-6;
  localparam real C_BUS = 2200e-6;
  localparam real K_2   = 0.05;

  localparam real Q20 = 1048576.0;
  localparam real Q12 = 4096.0;
  localparam real Q8  = 256.0;

  // Deben coincidir con los parametros del DUT.
  localparam real W1 = 262144.0;   // 2^18
  localparam real W2 = 8192.0;     // 2^13

  reg  signed [20:0] w_1, w_2;
  reg  signed [31:0] i_bat, i_sc, v_bus;
  wire signed [20:0] u_1, u_2;
  wire        [ 1:0] clamped;

  decoupling DUT (
      .w_1    (w_1    ),
      .w_2    (w_2    ),
      .i_bat  (i_bat  ),
      .i_sc   (i_sc   ),
      .v_bus  (v_bus  ),
      .u_1    (u_1    ),
      .u_2    (u_2    ),
      .clamped(clamped)
  );

  integer pass_count  = 0;
  integer fail_count  = 0;
  integer total_tests = 0;

  task check_real;
    input [511:0] name;
    input real    got;
    input real    want;
    input real    tol;
    real diff;
    begin
      total_tests = total_tests + 1;
      diff = got - want;
      if (diff < 0.0) diff = -diff;
      if (diff <= tol) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s  (%.6f)", name, got);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s  obtenido %.6f, esperado %.6f", name, got, want);
      end
    end
  endtask

  task check_bit;
    input [511:0] name;
    input         got;
    input         want;
    begin
      total_tests = total_tests + 1;
      if (got === want) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s  obtenido %b, esperado %b", name, got, want);
      end
    end
  endtask

  // Conversion de los reales del banco a los formatos del DUT.
  function signed [31:0] to_en20; input real x; begin to_en20 = $rtoi(x * Q20); end endfunction
  // w se pasa en unidades fisicas y el banco lo normaliza, igual que hace el
  // control: w_gorro = w / 2^W_SHIFT, saturado en +/-1.
  function signed [20:0] to_what;
    input real w; input real scale;
    real n;
    begin
      n = w / scale;
      if (n >  0.9999990) n =  0.9999990;
      if (n < -1.0)       n = -1.0;
      to_what = $rtoi(n * Q20);
    end
  endfunction

  real ru1, ru2, exp1, exp2, den2, cross;
  real fw1, fw2, fib, fis, fvb;

  // Aplica las ecuaciones de Simulink con los topes del DUT.
  task expect_for;
    input real vw1; input real vw2;
    input real vib; input real vis; input real vvb;
    real vb_c, d2_c;
    begin
      // El banco replica la saturacion de w_gorro, porque el DUT no puede ver
      // un w mayor que 2^W_SHIFT.
      if (vw1 >  W1) vw1 =  W1;
      if (vw1 < -W1) vw1 = -W1;
      if (vw2 >  W2) vw2 =  W2;
      if (vw2 < -W2) vw2 = -W2;

      vb_c = vvb;
      if (vb_c < 5.0 && vb_c > -5.0) vb_c = (vvb < 0.0) ? -5.0 : 5.0;
      exp1 = -L_BL * vw1 / vb_c;

      den2 = vis / C_BUS - K_2 * vvb / L_SC;
      d2_c = den2;
      if (d2_c < 1000.0 && d2_c > -1000.0) d2_c = (den2 < 0.0) ? -1000.0 : 1000.0;

      cross = exp1 * vib / C_BUS;
      exp2  = (vw2 - cross) / d2_c;

      // El DUT niega las dos salidas: nuestro d es el complemento del u de
      // Simulink. El termino cruzado de arriba usa exp1 sin negar, que es lo
      // que hace el DUT.
      exp1 = -exp1;
      exp2 = -exp2;

      if (exp1 >  1.0) exp1 =  1.0;
      if (exp1 < -1.0) exp1 = -1.0;
      if (exp2 >  1.0) exp2 =  1.0;
      if (exp2 < -1.0) exp2 = -1.0;
    end
  endtask

  task apply;
    input real vw1; input real vw2;
    input real vib; input real vis; input real vvb;
    begin
      fw1 = vw1; fw2 = vw2; fib = vib; fis = vis; fvb = vvb;
      w_1 = to_what(vw1, W1); w_2 = to_what(vw2, W2);
      i_bat = to_en20(vib); i_sc = to_en20(vis); v_bus = to_en20(vvb);
      #1;
      ru1 = $itor($signed(u_1)) / Q20;
      ru2 = $itor($signed(u_2)) / Q20;
      expect_for(vw1, vw2, vib, vis, vvb);
    end
  endtask

  initial begin
    $display("========================================");
    $display(" Desacoplamiento difeomorfico");
    $display("========================================");

    // 1. Canal 1 en el punto de operacion.
    //    -200e-6 * 240000 / 48 = -1.0  -> satura justo en el limite
    apply(240000.0, 0.0, 0.0, 0.0, 48.0);
    check_real("canal 1: -L*w_1/v_bus en el punto de operacion", ru1, exp1, 0.002);

    //    La mitad de w_1 da la mitad del ciclo de trabajo.
    apply(120000.0, 0.0, 0.0, 0.0, 48.0);
    check_real("canal 1: la mitad de w_1 da la mitad de u_1", ru1, exp1, 0.002);

    // 2. Signo.
    apply(-120000.0, 0.0, 0.0, 0.0, 48.0);
    check_real("canal 1: w_1 negativo da u_1 positivo", ru1, exp1, 0.002);

    // 3. Canal 2 sin acoplamiento cruzado (w_1 = 0, asi u_1 = 0).
    apply(0.0, -5000.0, 3.0, 5.0, 48.0);
    check_real("canal 2 sin cruce", ru2, exp2, 0.002);
    check_bit("y sin topes actuando", |clamped, 1'b0);

    // 4. Con w_1 distinto de cero: aparece el termino cruzado.
    //    Se comprueba ademas que el resultado difiera del caso 3, porque si el
    //    termino cruzado no estuviera cableado los dos darian lo mismo.
    apply(120000.0, -5000.0, 3.0, 5.0, 48.0);
    check_real("canal 2 con el termino cruzado", ru2, exp2, 0.002);
    if (cross < 0.0) cross = -cross;
    check_bit("el termino cruzado no es despreciable", (cross > 100.0), 1'b1);

    // 5. Topes.
    apply(120000.0, -5000.0, 3.0, 5.0, 1.0);   // bus casi descargado
    check_bit("v_bus por debajo del minimo activa su tope", clamped[0], 1'b1);
    check_real("y el canal 1 sigue acotado", ru1, exp1, 0.002);

    //    Singularidad del canal 2: i_sc = k_2*v_bus*C_bus/L_SC = 26.4 A a 48 V.
    apply(0.0, -5000.0, 3.0, 26.4, 48.0);
    check_bit("el denominador del canal 2 activa su tope cerca de la singularidad",
              clamped[1], 1'b1);
    check_real("y el canal 2 sigue acotado", ru2, exp2, 0.002);

    //    Y lejos de ella no actua.
    apply(0.0, -5000.0, 3.0, 5.0, 48.0);
    check_bit("lejos de la singularidad el tope no actua", clamped[1], 1'b0);

    //------------------------------------------------------------------
    $display("========================================");
    $display(" decoupling: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count == 0) $display(" TODOS LOS TESTS APROBADOS");
    else                 $display(" %0d TESTS FALLIDOS", fail_count);
    $display("========================================");
    $stop;
  end

endmodule
