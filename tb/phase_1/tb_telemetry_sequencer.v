//======================================================================
//
// @file       tb_telemetry_sequencer.v
// @brief      Banco de pruebas del secuenciador de telemetría.
//
//======================================================================
//
// Lo que se comprueba, en orden de importancia:
//
//   1. **La fila es una foto.** Se arranca una fila, se cambian las trece
//      entradas mientras todavía está saliendo, y se verifica que los paquetes
//      que faltan siguen llevando los valores viejos. Es la propiedad que hace
//      que una fila del CSV sea un instante del convertidor y no una mezcla de
//      instantes separados por medio milisegundo.
//
//   2. **El período lo fija la placa.** La distancia entre dos filas es
//      exactamente el divisor que publica el plan, medida en ciclos del lazo.
//      Es lo que le permite al anfitrión reconstruir t[n] = n*Ts sin ningún
//      sello de tiempo en el cable.
//
//   3. **Las claves ordenan la fila.** Los paquetes salen con las claves 0,
//      1, 2 y 3 en orden, con el largo que dice el plan y con las palabras
//      en el orden canónico.
//
//   4. **Las filas perdidas se cuentan.** Si el transmisor se atrasa, la fila
//      nueva se descarta y el contador sube. Sin ese contador, una fila
//      perdida correría el eje temporal en silencio.
//
//======================================================================

`timescale 1ns / 1ps

module tb_telemetry_sequencer;

  // Reloj del lazo: 250 kHz.
  parameter CLK_PERIOD = 4000;

  localparam integer SIG_S_1   =  0;
  localparam integer SIG_S_2   =  1;
  localparam integer SIG_I_SC  =  2;
  localparam integer SIG_A_1   =  3;
  localparam integer SIG_L_1   =  4;
  localparam integer SIG_I_BAT =  5;
  localparam integer SIG_A_2   =  6;
  localparam integer SIG_L_2   =  7;
  localparam integer SIG_V_BUS =  8;
  localparam integer SIG_V_SC  =  9;
  localparam integer SIG_V_BAT = 10;
  localparam integer SIG_D_1   = 11;
  localparam integer SIG_D_2   = 12;

  reg         clk;
  reg         reset_n;
  reg         enable;
  reg  [12:0] sel;
  reg         take;

  reg signed [31:0] s_1, s_2, alpha_1, lambda_1, alpha_2, lambda_2;
  reg        [15:0] i_sc, i_bat, v_bus, v_sc, v_bat, d_1, d_2;

  wire [95:0] chunk_packet;
  wire [ 7:0] chunk_len;
  wire        chunk_valid;
  wire [ 7:0] div;
  wire [15:0] drops;

  telemetry_sequencer DUT (
      .clk         (clk         ),
      .reset_n     (reset_n     ),
      .enable      (enable      ),
      .sel         (sel         ),
      .take        (take        ),
      .s_1         (s_1         ),
      .s_2         (s_2         ),
      .i_sc        (i_sc        ),
      .alpha_1     (alpha_1     ),
      .lambda_1    (lambda_1    ),
      .i_bat       (i_bat       ),
      .alpha_2     (alpha_2     ),
      .lambda_2    (lambda_2    ),
      .v_bus       (v_bus       ),
      .v_sc        (v_sc        ),
      .v_bat       (v_bat       ),
      .d_1         (d_1         ),
      .d_2         (d_2         ),
      .chunk_packet(chunk_packet),
      .chunk_len   (chunk_len   ),
      .chunk_valid (chunk_valid ),
      .div         (div         ),
      .drops       (drops       )
  );

  initial clk = 1'b0;
  always #(CLK_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Infraestructura
  //--------------------------------------------------------------------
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
        $display("[APROBADO] %0s", name);
      end else begin
        fail_count = fail_count + 1;
        $display("[FALLIDO] %0s", name);
      end
    end
  endtask

  // Lo último que ofreció el secuenciador, capturado antes de acusarlo.
  reg [95:0] got_packet;
  reg [ 7:0] got_len;

  integer t_first, t_second, cycles;
  integer guard;

  // Todo el banco mira y maneja las señales en el flanco de bajada, lejos del
  // de subida que usa el DUT. Sobre el flanco activo, leer `chunk_packet` da
  // el valor de antes de la carga de `row_q` y soltar `take` ahí lo puede
  // hacer ver dos veces: el mismo pulso avanzaría dos paquetes.
  task wait_chunk;
    begin
      guard = 0;
      while (!chunk_valid && guard < 2000) begin
        @(negedge clk);
        guard = guard + 1;
      end
    end
  endtask

  // Espera a que haya un paquete, lo copia y lo acusa con un pulso de un
  // ciclo, que es lo que hace el empaquetador real.
  task grab_chunk;
    begin
      wait_chunk();
      got_packet = chunk_packet;
      got_len    = chunk_len;
      take = 1'b1;
      @(posedge clk);   // el DUT muestrea el acuse exactamente acá
      @(negedge clk);
      take = 1'b0;
    end
  endtask

  // Los valores "viejos": los que tiene que llevar la foto.
  task load_old_values;
    begin
      s_1      = 32'h11111111;
      s_2      = 32'h22222222;
      i_sc     = 16'h0AAA;
      alpha_1  = 32'h33333333;
      lambda_1 = 32'h44444444;
      i_bat    = 16'h0BBB;
      alpha_2  = 32'h55555555;
      lambda_2 = 32'h66666666;
      v_bus    = 16'h0CCC;
      v_sc     = 16'h0DDD;
      v_bat    = 16'h0EEE;
      d_1      = 16'h0123;
      d_2      = 16'h0456;
    end
  endtask

  // Todo distinto, para que cualquier fuga de un valor nuevo a la fila vieja
  // se vea.
  task load_new_values;
    begin
      s_1      = 32'h99999999;
      s_2      = 32'h88888888;
      i_sc     = 16'h0777;
      alpha_1  = 32'h77777777;
      lambda_1 = 32'h66666666;
      i_bat    = 16'h0555;
      alpha_2  = 32'h44444444;
      lambda_2 = 32'h33333333;
      v_bus    = 16'h0222;
      v_sc     = 16'h0111;
      v_bat    = 16'h0999;
      d_1      = 16'h0888;
      d_2      = 16'h0666;
    end
  endtask

  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Fase 1.11: Secuenciador de telemetria");
    $display("========================================");

    reset_n = 1'b0;
    enable  = 1'b0;
    take    = 1'b0;
    sel     = 13'h1FFF;
    load_old_values();
    repeat (5) @(posedge clk);
    reset_n = 1'b1;
    repeat (2) @(posedge clk);

    check("parado, no ofrece nada",        chunk_valid == 1'b0);
    check("parado, no cuenta perdidas",    drops == 16'd0);
    check("las trece senales dan div 194", div == 8'd194);

    //------------------------------------------------------------------
    // Test 1: la fila es una foto
    //------------------------------------------------------------------
    $display("  Congelado de la fila...");
    enable = 1'b1;

    // Primer paquete de la primera fila.
    grab_chunk();
    check("paquete 0: clave 0, cinco palabras", got_packet[95:80] == 16'hFF0A);
    check("paquete 0: doce bytes",               got_len == 8'd12);
    check("paquete 0: s_1, s_2, i_sc en orden canonico",
          got_packet[79:0] == {32'h11111111, 32'h22222222, 16'h0AAA});

    // Acá está el punto: las entradas cambian con la fila a medio salir.
    load_new_values();

    grab_chunk();
    check("paquete 1: clave 1, cinco palabras", got_packet[95:80] == 16'hFF1A);
    check("paquete 1: alpha_1, lambda_1, i_bat de la foto vieja",
          got_packet[79:0] == {32'h33333333, 32'h44444444, 16'h0BBB});

    grab_chunk();
    check("paquete 2: clave 2, cinco palabras", got_packet[95:80] == 16'hFF2A);
    check("paquete 2: alpha_2, lambda_2, v_bus de la foto vieja",
          got_packet[79:0] == {32'h55555555, 32'h66666666, 16'h0CCC});

    grab_chunk();
    check("paquete 3: clave 3, cuatro palabras", got_packet[95:80] == 16'hFF38);
    check("paquete 3: diez bytes",                got_len == 8'd10);
    check("paquete 3: v_sc, v_bat, d_1, d_2 de la foto vieja",
          got_packet[79:16] == {16'h0DDD, 16'h0EEE, 16'h0123, 16'h0456});

    check("terminada la fila, no ofrece mas", chunk_valid == 1'b0);

    //------------------------------------------------------------------
    // Test 2: la fila siguiente sí trae los valores nuevos
    //------------------------------------------------------------------
    // La foto vieja no puede quedar pegada: lo que se congela en el tic
    // siguiente es lo que hay en ese momento.
    grab_chunk();
    check("la fila siguiente trae los valores nuevos",
          got_packet[79:0] == {32'h99999999, 32'h88888888, 16'h0777});
    // El resto de esta fila se descarta para dejar el secuenciador libre.
    grab_chunk(); grab_chunk(); grab_chunk();

    //------------------------------------------------------------------
    // Test 3: el período es el divisor
    //------------------------------------------------------------------
    $display("  Periodo de muestreo...");
    // Se mide de arranque de fila a arranque de fila, acusando enseguida para
    // que el transmisor nunca sea el que limita.
    wait_chunk();
    t_first = $time / CLK_PERIOD;
    grab_chunk(); grab_chunk(); grab_chunk(); grab_chunk();

    wait_chunk();
    t_second = $time / CLK_PERIOD;
    cycles = t_second - t_first;
    check("dos filas separadas por el divisor exacto", cycles == 194);
    $display("  (medido: %0d ciclos del lazo, divisor %0d)", cycles, div);
    grab_chunk(); grab_chunk(); grab_chunk(); grab_chunk();

    check("sin atrasos no se pierde ninguna fila", drops == 16'd0);

    //------------------------------------------------------------------
    // Test 4: filas perdidas
    //------------------------------------------------------------------
    // El consumidor deja de acusar. Cada tic que encuentra la fila anterior
    // sin terminar tiene que contarse.
    $display("  Filas perdidas por atraso...");
    repeat (194*4) @(posedge clk);
    check("un consumidor atascado hace subir el contador", drops >= 16'd3);
    $display("  (contador: %0d)", drops);

    // Y el enlace se recupera: acusada la fila que quedó a medias, la
    // siguiente arranca normalmente.
    grab_chunk(); grab_chunk(); grab_chunk(); grab_chunk();
    wait_chunk();
    check("despues del atasco vuelve a arrancar una fila", chunk_valid == 1'b1);
    grab_chunk(); grab_chunk(); grab_chunk(); grab_chunk();

    //------------------------------------------------------------------
    // Test 5: el contador sobrevive a la parada y se limpia al arrancar
    //------------------------------------------------------------------
    // El anfitrión lee el contador DESPUÉS de escribir STREAM=0, así que
    // limpiarlo al parar hacía que leyera cero siempre -- justo el caso que el
    // contador existe para delatar. Se limpia al arrancar la corrida
    // siguiente, que es lo que evita sumar dos experimentos distintos.
    enable = 1'b0;
    repeat (4) @(posedge clk);
    check("parar conserva el contador para que el anfitrion lo lea",
          drops >= 16'd3);
    check("parado, no ofrece nada", chunk_valid == 1'b0);

    // Y la corrida siguiente empieza de cero.
    enable = 1'b1;
    repeat (4) @(posedge clk);
    check("arrancar de nuevo limpia el contador", drops == 16'd0);
    enable = 1'b0;
    repeat (4) @(posedge clk);

    //------------------------------------------------------------------
    // Test 6: una sola senal
    //------------------------------------------------------------------
    // El otro extremo: un paquete de cuatro bytes y el divisor en su piso.
    $display("  Seleccion minima...");
    sel = (13'd1 << SIG_V_BUS);
    load_old_values();
    repeat (2) @(posedge clk);
    check("una senal del ADC da div 20", div == 8'd20);
    enable = 1'b1;

    grab_chunk();
    check("una senal: clave 0, una palabra", got_packet[95:80] == 16'hFF02);
    check("una senal: cuatro bytes",          got_len == 8'd4);
    check("una senal: el valor es v_bus",     got_packet[79:64] == 16'h0CCC);

    wait_chunk();
    check("una senal: la fila siguiente llega igual", chunk_valid == 1'b1);

    //------------------------------------------------------------------
    // Test 7: seleccion vacia
    //------------------------------------------------------------------
    // Sin señales no hay filas. El tic sigue corriendo pero no arma nada, y
    // sobre todo no cuenta perdidas: no se perdió nada.
    take = 1'b0;
    enable = 1'b0;
    sel = 13'b0;
    repeat (4) @(posedge clk);
    enable = 1'b1;
    repeat (100) @(posedge clk);
    check("seleccion vacia: nunca ofrece un paquete", chunk_valid == 1'b0);
    check("seleccion vacia: no cuenta perdidas",      drops == 16'd0);

    //------------------------------------------------------------------
    $display("========================================");
    $display(" SECUENCIADOR: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLIDOS ***", fail_count);
    else
      $display(" TODOS LOS TESTS APROBADOS");
    $display("========================================");
    $stop;
  end

endmodule
