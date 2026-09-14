//======================================================================
//
// @file       tb_reset_controller.v
// @brief      Testbench del reset de encendido y manual.
//
// @author     bengubkien
// @date       2026-09-14
//
//======================================================================

//======================================================================
// @module    tb_reset_controller
// @brief     Verifica que el reset dure lo suficiente para el dominio lento.
//
// @details
// Este modulo no tenia banco, y lo que le pasaba es exactamente lo que un
// banco habria visto en un minuto: ponia `reset_n` en bajo un solo ciclo de
// 50 MHz, 20 ns, contra un dominio de control de 250 kHz cuyo periodo es 4 us.
// El reset sincrono de ese dominio no se ejecutaba nunca, las ganancias del
// Super-Twisting se quedaban en cero y el convertidor no arrancaba hasta que
// alguien escribia una ganancia por UART.
//
// Por eso la comprobacion central de aca no es "el reset baja" sino "un reloj
// de 250 kHz lo muestrea muchas veces": se modela ese reloj y se cuentan sus
// flancos con el reset puesto.
//
// Dos instancias. La rapida lleva HOLD_BITS chico y es donde se comprueba el
// comportamiento, porque cada reset del valor real cuesta 1,31 ms de
// simulacion. La real lleva el valor que va a la placa y sirve para una sola
// cosa: contar cuantos flancos del lazo lo ven.
//
// El pulsador se mueve en los flancos de BAJADA. Moverlo en el de subida,
// que es el que muestrea el DUT, es una condicion de carrera entre el proceso
// del banco y el `always` del modulo, y el orden entre los dos no esta
// definido -- el mismo error que tenian tb_uart_transceiver y
// tb_uart_rx_framing.
//======================================================================
`timescale 1ns / 1ps

module tb_reset_controller ();

  localparam CLK_PERIOD  = 20;      // 50 MHz
  localparam LOOP_PERIOD = 4000;    // 250 kHz, el dominio del lazo

  localparam integer FAST_BITS = 8;              // 256 ciclos, 5,12 us
  localparam integer REAL_BITS = 16;             // lo que va a la placa

  reg  clk = 1'b0;
  reg  key_fast = 1'b1;             // KEY[1] en reposo: sin apretar
  reg  key_real = 1'b1;

  wire pll_fast, rst_n_fast;
  wire pll_real, rst_n_real;

  integer pass = 0, fail = 0;

  task check;
    input [1023:0] name;
    input         cond;
    begin
      if (cond) begin pass = pass + 1; $display("[APROBADO] %0s", name); end
      else      begin fail = fail + 1; $display("[FALLIDO]  %0s", name); end
    end
  endtask

  reset_controller #(.HOLD_BITS(FAST_BITS)) DUT_FAST (
      .clk(clk), .manual_reset(key_fast),
      .pll_reset(pll_fast), .reset_n(rst_n_fast)
  );

  reset_controller #(.HOLD_BITS(REAL_BITS)) DUT_REAL (
      .clk(clk), .manual_reset(key_real),
      .pll_reset(pll_real), .reset_n(rst_n_real)
  );

  always #(CLK_PERIOD / 2) clk = ~clk;

  // El dominio del lazo, para contar cuantas veces ve el reset de la instancia
  // real. Desfasado medio periodo para no coincidir con el flanco de 50 MHz.
  reg loop_clk = 1'b0;
  initial #(LOOP_PERIOD / 2) forever #(LOOP_PERIOD / 2) loop_clk = ~loop_clk;

  integer loop_edges = 0;
  always @(posedge loop_clk) if (!rst_n_real) loop_edges = loop_edges + 1;

  time t_pll, t_sys;

  initial begin
    $timeformat(-9, 0, " ns", 10);   // %0t en nanosegundos, no en ps
    $display("========================================");
    $display(" Fase 1.9: Reset de encendido");
    $display("========================================");

    //----------------------------------------------------------------
    // Al configurarse la FPGA, sin que nadie toque nada.
    //----------------------------------------------------------------
    #1;
    check("al arrancar, el sistema esta en reset", rst_n_fast === 1'b0);
    check("al arrancar, el PLL esta en reset", pll_fast === 1'b1);

    //----------------------------------------------------------------
    // El PLL se suelta primero, y por mucho.
    //----------------------------------------------------------------
    @(negedge pll_fast);
    t_pll = $time;
    check("el PLL se suelta enseguida, para poder enganchar",
          t_pll < 32 * CLK_PERIOD);
    check("y el sistema sigue en reset cuando eso pasa", rst_n_fast === 1'b0);

    @(posedge rst_n_fast);
    t_sys = $time;
    $display("  HOLD_BITS=%0d: PLL suelto a %0t, sistema a %0t",
             FAST_BITS, t_pll, t_sys);
    check("el sistema sale de reset mucho despues que el PLL",
          t_sys > t_pll * 8);
    check("y dura los 2**HOLD_BITS ciclos que dice el parametro",
          (t_sys > ((1 << FAST_BITS) - 1) * CLK_PERIOD) &&
          (t_sys <= (1 << FAST_BITS) * CLK_PERIOD));

    //----------------------------------------------------------------
    // El contador satura: el reset no vuelve solo.
    //----------------------------------------------------------------
    #((1 << FAST_BITS) * CLK_PERIOD * 3);
    check("el contador satura: el reset no se repite solo",
          rst_n_fast === 1'b1);

    //----------------------------------------------------------------
    // El pulsador. Se mueve en el flanco de bajada, no en el de subida.
    //----------------------------------------------------------------
    @(negedge clk);
    key_fast = 1'b0;                 // KEY[1] es activo en bajo: apretar
    @(posedge clk);                  // el DUT lo ve aca
    #1;
    check("apretar KEY[1] vuelve a poner el sistema en reset",
          rst_n_fast === 1'b0);
    check("y tambien reinicia al PLL", pll_fast === 1'b1);

    @(negedge clk);
    key_fast = 1'b1;                 // soltar no debe acortar nada
    @(posedge rst_n_fast);
    check("un reset manual dura lo mismo que el de encendido",
          ($time - t_sys) > (1 << FAST_BITS) * CLK_PERIOD);

    //----------------------------------------------------------------
    // Y lo que todo esto existe para comprobar, en la instancia real.
    //----------------------------------------------------------------
    @(posedge rst_n_real);
    $display("  HOLD_BITS=%0d: el dominio de 250 kHz vio el reset en %0d flancos",
             REAL_BITS, loop_edges);
    check("el dominio lento muestrea el reset cientos de veces",
          loop_edges > 100);

    $display("========================================");
    $display(" Reset de encendido: %0d/%0d APROBADOS", pass, pass + fail);
    if (fail == 0) $display(" TODOS LOS TESTS APROBADOS");
    else           $display(" *** %0d FALLIDOS ***", fail);
    $display("========================================");
    $stop;
  end

endmodule
