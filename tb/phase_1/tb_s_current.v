//======================================================================
//
// @file       tb_s_current.v
// @brief      Testbench para la superficie de corriente pura.
//
// @author     bengubkien
// @date       2026-08-27
//
//======================================================================

//======================================================================
// @module    tb_s_current
// @brief     Verifica el cálculo de s = i - i_ref.
//
// @details
// Comprueba el signo, la escala y la saturación:
// 1. Error nulo.
// 2. Errores positivos y negativos de magnitud conocida.
// 3. Referencia negativa, que es el caso de la batería cargándose.
// 4. Saturación en ambos extremos, que es lo único que el módulo hace
//    además de restar y lo único que puede salir mal en silencio.
//
//======================================================================
`timescale 1ns / 1ps

module tb_s_current;

  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  localparam signed [31:0] Q20     = 32'sd1048576;
  localparam signed [31:0] SAT_POS = 32'sh7FFFFFFF;
  localparam signed [31:0] SAT_NEG = 32'sh80000000;

  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg  signed [31:0] i;
  reg  signed [31:0] i_ref;
  wire signed [31:0] s;

  //--------------------------------------------------------------------
  // Infraestructura de pruebas
  //--------------------------------------------------------------------
  integer pass_count  = 0;
  integer fail_count  = 0;
  integer total_tests = 0;

  task check;
    input [511:0]      name;
    input signed [31:0] got;
    input signed [31:0] want;
    begin
      total_tests = total_tests + 1;
      if (got === want) begin
        pass_count = pass_count + 1;
        $display("[PASS] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FAIL] %0s  (obtenido %0d, esperado %0d)", name, got, want);
      end
    end
  endtask

  //--------------------------------------------------------------------
  // DUT
  //--------------------------------------------------------------------
  s_current DUT (
      .i    (i),
      .i_ref(i_ref),
      .s    (s)
  );

  //--------------------------------------------------------------------
  // Secuencia de prueba
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Superficie de corriente pura");
    $display("========================================");

    // 1. Error nulo.
    i = 2 * Q20; i_ref = 2 * Q20; #1;
    check("sin error la superficie es cero", s, 32'sd0);

    // 2. Errores de magnitud conocida, en los dos sentidos.
    i = 3 * Q20; i_ref = 1 * Q20; #1;
    check("corriente por encima de la referencia da s positivo", s, 2 * Q20);

    i = 1 * Q20; i_ref = 3 * Q20; #1;
    check("corriente por debajo de la referencia da s negativo", s, -2 * Q20);

    // Medio ampere, para confirmar la escala fraccionaria y no sólo el signo.
    i = Q20 + (Q20 >>> 1); i_ref = Q20; #1;
    check("medio ampere de error se escala en En20", s, Q20 >>> 1);

    // 3. Referencia negativa: la batería cargándose.
    i = -(2 * Q20); i_ref = -(3 * Q20); #1;
    check("con referencia negativa la resta sigue siendo la diferencia",
          s, Q20);

    // 4. Saturación. Una diferencia de dos números de 32 bits no entra en 32
    //    bits: sin saturar, el desborde le cambiaría el signo a la superficie
    //    justo cuando el error es más grande, y el control empujaría al revés.
    i = SAT_POS; i_ref = SAT_NEG; #1;
    check("el desborde positivo satura en vez de envolver", s, SAT_POS);

    i = SAT_NEG; i_ref = SAT_POS; #1;
    check("el desborde negativo satura en vez de envolver", s, SAT_NEG);

    // Y un caso justo por debajo del límite, para que la saturación no se
    // coma valores que sí entran.
    i = SAT_POS; i_ref = 32'sd0; #1;
    check("un valor que entra no se satura", s, SAT_POS);

    //------------------------------------------------------------------
    // Resumen
    //------------------------------------------------------------------
    $display("========================================");
    $display(" s_current: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count == 0) $display(" TODOS LOS TESTS APROBADOS");
    else                 $display(" %0d TESTS FALLIDOS", fail_count);
    $display("========================================");
    $stop;
  end

endmodule
