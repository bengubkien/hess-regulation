//======================================================================
//
// @file       tb_divider.v
// @brief      Testbench del divisor en punto fijo.
//
// @author     bengubkien
// @date       2026-08-27
//
//======================================================================

//======================================================================
// @module    tb_divider
// @brief     Verifica cociente, signo, redondeo hacia cero y saturación.
//
// @details
// Casos dirigidos primero (los que tienen una respuesta que se puede escribir
// a mano) y después un barrido aleatorio contra el resultado calculado con
// enteros de 64 bits del propio banco. El barrido es el que encuentra los
// errores de un bit en los extremos del rango, que los casos dirigidos no
// tocan.
//
// La división trunca hacia cero, que es lo que hace el algoritmo con
// restauración sobre magnitudes: se divide en valor absoluto y se le pone el
// signo al final.
//
//======================================================================
`timescale 1ns / 1ps

module tb_divider;

  localparam integer WIDTH = 32;
  localparam integer FRAC  = 20;
  localparam signed [63:0] ONE = 64'sd1048576;  // 1.0 en En20

  reg  signed [WIDTH-1:0] num;
  reg  signed [WIDTH-1:0] den;
  wire signed [WIDTH-1:0] quot;

  divider #(.WIDTH(WIDTH), .FRAC(FRAC)) DUT (
      .num (num ),
      .den (den ),
      .quot(quot)
  );

  integer pass_count  = 0;
  integer fail_count  = 0;
  integer total_tests = 0;

  task check;
    input [511:0]           name;
    input signed [WIDTH-1:0] got;
    input signed [63:0]      want;
    begin
      total_tests = total_tests + 1;
      if ($signed(got) === want[WIDTH-1:0]) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s  (obtenido %0d, esperado %0d)", name, got, want);
      end
    end
  endtask

  // Cociente de referencia: truncado hacia cero, igual que el DUT.
  function signed [63:0] expected;
    input signed [63:0] n;
    input signed [63:0] d;
    reg signed [63:0] nm, dm, q;
    reg               neg;
    begin
      if (d == 64'sd0) begin
        expected = 64'sd0;  // no se usa: el banco no prueba den = 0
      end else begin
        neg = (n < 0) ^ (d < 0);
        nm  = (n < 0) ? -n : n;
        dm  = (d < 0) ? -d : d;
        q   = (nm <<< FRAC) / dm;
        if (q > 64'sd2147483647) q = 64'sd2147483647;  // saturacion
        expected = neg ? -q : q;
      end
    end
  endfunction

  integer k;
  reg signed [63:0] n64, d64, exp64;

  initial begin
    $display("========================================");
    $display(" Divisor en punto fijo");
    $display("========================================");

    // --- Casos dirigidos -------------------------------------------
    num = 4 * ONE;  den = 2 * ONE;  #1;
    check("4 / 2 = 2", quot, 2 * ONE);

    num = 1 * ONE;  den = 4 * ONE;  #1;
    check("1 / 4 = 0.25", quot, ONE / 4);

    num = -(6 * ONE); den = 3 * ONE; #1;
    check("-6 / 3 = -2", quot, -(2 * ONE));

    num = 6 * ONE;  den = -(3 * ONE); #1;
    check("6 / -3 = -2", quot, -(2 * ONE));

    num = -(6 * ONE); den = -(3 * ONE); #1;
    check("-6 / -3 = 2 (los dos signos se cancelan)", quot, 2 * ONE);

    num = 0;  den = 5 * ONE;  #1;
    check("0 / 5 = 0", quot, 64'sd0);

    // El caso del desacoplamiento: L*w/v_bus con numeros reales.
    // 200e-6 * 240000 = 48.0 ; 48 / 48 = 1.0
    num = 48 * ONE; den = 48 * ONE; #1;
    check("48 / 48 = 1 (el punto de operacion del canal 1)", quot, ONE);

    // --- Saturación -------------------------------------------------
    // Denominador chiquito: el cociente no entra en 32 bits y satura.
    num = 1000 * ONE; den = 1; #1;
    check("un denominador diminuto satura en vez de envolver",
          quot, 64'sd2147483647);

    num = -(1000 * ONE); den = 1; #1;
    check("y satura con el signo correcto", quot, -64'sd2147483647);

    // --- Barrido aleatorio ------------------------------------------
    for (k = 0; k < 3000; k = k + 1) begin
      n64 = $signed({$random} % 32'sd200000000) - 64'sd100000000;
      d64 = $signed({$random} % 32'sd20000000)  - 64'sd10000000;
      if (d64 == 0) d64 = 64'sd1048576;   // el banco no prueba den = 0
      num = n64[WIDTH-1:0];
      den = d64[WIDTH-1:0];
      #1;
      // Verilog-2005 no deja seleccionar bits del resultado de una funcion,
      // asi que el valor esperado pasa por una variable.
      exp64 = expected($signed(num), $signed(den));
      total_tests = total_tests + 1;
      if ($signed(quot) === exp64[WIDTH-1:0]) begin
        pass_count = pass_count + 1;
      end else begin
        fail_count = fail_count + 1;
        if (fail_count < 10)
          $display("[FAIL] barrido k=%0d: %0d / %0d = %0d, esperado %0d",
                   k, num, den, quot, exp64);
      end
    end
    $display("[INFO] barrido aleatorio de 3000 casos terminado");

    //------------------------------------------------------------------
    $display("========================================");
    $display(" divider: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count == 0) $display(" TODOS LOS TESTS APROBADOS");
    else                 $display(" %0d TESTS FALLIDOS", fail_count);
    $display("========================================");
    $stop;
  end

endmodule
