//======================================================================
//
// @file       tb_telemetry_planner.v
// @brief      Banco de pruebas del plan de empaquetado de telemetría.
//
//======================================================================
//
// `telemetry_planner` es combinacional y su dominio de entrada tiene 8192
// valores, así que se recorre entero en vez de elegir casos. Lo que se
// comprueba de cada selección:
//
//   - ningún paquete pasa de cinco palabras (diez bytes: el máximo que
//     permiten el campo de longitud de 4 bits y el camino interno de 96 bits);
//   - ninguna selección necesita más de cuatro paquetes, que es lo que hace
//     que las claves 0 a 3 alcancen;
//   - las palabras de los paquetes suman exactamente las de la fila, o sea que
//     ninguna señal se perdió ni se contó dos veces;
//   - los paquetes son contiguos: el primero arranca en cero y cada uno
//     empieza donde terminó el anterior;
//   - ninguna señal de 32 bits queda partida entre dos paquetes;
//   - el divisor coincide con la fórmula publicada, que es la que la interfaz
//     repite del lado de la PC para dibujar el eje temporal.
//
// El último punto es el que más importa. Si la placa y la interfaz calculan
// distinto el divisor, los datos llegan bien y el eje de tiempo está mal: un
// error que no se ve en ninguna parte hasta que alguien compara dos corridas.
//
//======================================================================

`timescale 1ns / 1ps

module tb_telemetry_planner;

  localparam integer N_SIGNALS = 13;

  // Indices del orden canonico, los mismos que documenta telemetry_plan.
  localparam integer SIG_S_1   =  0;
  localparam integer SIG_I_SC  =  2;
  localparam integer SIG_I_BAT =  5;
  localparam integer SIG_V_BUS =  8;
  localparam integer MAX_CHUNK_WORDS = 5;
  localparam integer MAX_CHUNKS = 4;

  reg  [12:0] sel;
  wire [ 4:0] n_words;
  wire [ 2:0] n_chunks;
  wire [ 7:0] n_bytes;
  wire [19:0] chunk_first;
  wire [11:0] chunk_words;
  wire [64:0] word_pos;
  wire [12:0] wide;
  wire [ 7:0] div;

  telemetry_planner DUT (
      .sel        (sel        ),
      .n_words    (n_words    ),
      .n_chunks   (n_chunks   ),
      .n_bytes    (n_bytes    ),
      .chunk_first(chunk_first),
      .chunk_words(chunk_words),
      .word_pos   (word_pos   ),
      .wide       (wide       ),
      .div        (div        )
  );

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

  //--------------------------------------------------------------------
  // Modelo de referencia
  //--------------------------------------------------------------------
  // El mismo cálculo, escrito de otra manera: el divisor esperado a partir de
  // las palabras y los paquetes. Repetir la fórmula con aritmética de enteros
  // del banco de pruebas es lo que detecta un error de ancho o de redondeo en
  // la versión sintetizable.
  function integer expected_div;
    input integer words;
    input integer chunks;
    integer units;
    integer raw;
    begin
      units = 2*words + 3*chunks;
      raw   = (units*31 + 7) / 8;
      expected_div = (raw < 16) ? 16 : raw;
    end
  endfunction

  //--------------------------------------------------------------------
  // Recorrido exhaustivo
  //--------------------------------------------------------------------
  integer m, i, k;
  integer sum_words, expect_words;
  integer prev_end;
  integer this_first, this_words;
  integer bad_size, bad_count, bad_sum, bad_contig, bad_split, bad_div;
  integer worst_chunks;
  integer pos;

  initial begin
    $display("========================================");
    $display(" Fase 1.10: Plan de telemetria");
    $display("========================================");

    bad_size = 0; bad_count = 0; bad_sum = 0;
    bad_contig = 0; bad_split = 0; bad_div = 0;
    worst_chunks = 0;

    for (m = 1; m < (1 << N_SIGNALS); m = m + 1) begin
      sel = m[12:0];
      #1;

      // Palabras que la selección debería ocupar.
      expect_words = 0;
      for (i = 0; i < N_SIGNALS; i = i + 1)
        if (sel[i]) expect_words = expect_words + (wide[i] ? 2 : 1);

      if (n_words !== expect_words[4:0]) bad_sum = bad_sum + 1;
      if (n_chunks > MAX_CHUNKS[2:0])    bad_count = bad_count + 1;
      if (n_chunks > worst_chunks)       worst_chunks = n_chunks;

      // Cada paquete: tamaño legal, contiguo con el anterior.
      sum_words = 0;
      prev_end  = 0;
      for (k = 0; k < MAX_CHUNKS; k = k + 1) begin
        if (k < n_chunks) begin
          this_first = chunk_first[5*k+:5];
          this_words = chunk_words[3*k+:3];
          if (this_words == 0 || this_words > MAX_CHUNK_WORDS)
            bad_size = bad_size + 1;
          if (this_first != prev_end) bad_contig = bad_contig + 1;
          prev_end  = this_first + this_words;
          sum_words = sum_words + this_words;
        end
      end
      if (sum_words != expect_words) bad_sum = bad_sum + 1;

      // Ninguna señal de dos palabras puede cruzar un borde de paquete: sus
      // dos palabras tienen que caer en el mismo tramo.
      for (i = 0; i < N_SIGNALS; i = i + 1) begin
        if (sel[i] && wide[i]) begin
          pos = word_pos[5*i+:5];
          for (k = 0; k < MAX_CHUNKS; k = k + 1) begin
            if (k < n_chunks) begin
              this_first = chunk_first[5*k+:5];
              this_words = chunk_words[3*k+:3];
              // La palabra alta cae acá pero la baja no: está partida.
              if (pos >= this_first && pos < this_first + this_words)
                if (!(pos + 1 >= this_first && pos + 1 < this_first + this_words))
                  bad_split = bad_split + 1;
            end
          end
        end
      end

      if (div !== expected_div(expect_words, n_chunks)) bad_div = bad_div + 1;
    end

    check("ningun paquete pasa de cinco palabras",        bad_size   == 0);
    check("ninguna seleccion pasa de cuatro paquetes",    bad_count  == 0);
    check("las palabras de los paquetes suman la fila",   bad_sum    == 0);
    check("los paquetes son contiguos desde cero",        bad_contig == 0);
    check("ningun valor de 32 bits queda partido",        bad_split  == 0);
    check("el divisor coincide con la formula",           bad_div    == 0);
    $display("  (peor caso observado: %0d paquetes)", worst_chunks);

    //------------------------------------------------------------------
    // Casos con nombre, los que la interfaz muestra
    //------------------------------------------------------------------
    // Los mismos números aparecen en interfaz/serial_protocol/telemetry.py y
    // en sus tests. Si una de las dos partes cambia, esta lista deja de
    // coincidir y algo falla ruidosamente en vez de correr el eje temporal.
    sel = 13'b0; #1;
    check("seleccion vacia: ningun paquete", n_chunks == 3'd0 && n_words == 5'd0);

    // Los indices son los del orden canonico. Se escriben como
    // desplazamientos y no como literales binarios: un literal de trece bits
    // escrito a mano es facil de contar mal, y contarlo mal da un test que
    // pasa midiendo otra cosa.
    sel = (13'd1 << SIG_V_BUS); #1;
    check("una senal del ADC: 1 paquete, 4 bytes, div 20",
          n_chunks == 3'd1 && n_words == 5'd1 && n_bytes == 8'd4 && div == 8'd20);

    sel = (13'd1 << SIG_S_1); #1;
    check("una superficie: 1 paquete, 6 bytes, div 28",
          n_chunks == 3'd1 && n_words == 5'd2 && n_bytes == 8'd6 && div == 8'd28);

    sel = (13'd1 << SIG_I_SC) | (13'd1 << SIG_V_BUS); #1;
    check("dos senales del ADC: 1 paquete, 6 bytes, div 28",
          n_chunks == 3'd1 && n_words == 5'd2 && n_bytes == 8'd6 && div == 8'd28);

    sel = (13'd1 << SIG_I_SC) | (13'd1 << SIG_I_BAT) | (13'd1 << SIG_V_BUS); #1;
    check("tres senales del ADC: 1 paquete, 8 bytes, div 35",
          n_chunks == 3'd1 && n_words == 5'd3 && n_bytes == 8'd8 && div == 8'd35);

    sel = 13'h1FFF; #1;
    check("las trece: 4 paquetes, 46 bytes, div 194",
          n_chunks == 3'd4 && n_words == 5'd19 && n_bytes == 8'd46 && div == 8'd194);
    check("las trece: los paquetes miden 5,5,5,4 palabras",
          chunk_words[2:0] == 3'd5 && chunk_words[5:3] == 3'd5 &&
          chunk_words[8:6] == 3'd5 && chunk_words[11:9] == 3'd4);

    //------------------------------------------------------------------
    $display("========================================");
    $display(" PLAN: %0d/%0d APROBADOS", pass_count, total_tests);
    if (fail_count > 0)
      $display(" *** %0d FALLIDOS ***", fail_count);
    else
      $display(" TODOS LOS TESTS APROBADOS");
    $display("========================================");
    $stop;
  end

endmodule
