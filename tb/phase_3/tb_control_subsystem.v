//======================================================================
//
// @file       tb_control_subsystem.v
// @brief      Testbench de integración del subsistema de control.
//
// @author     bengubkien
// @date       2026-03-27
//
//======================================================================

//======================================================================
// @module    tb_control_subsystem
// @brief     Verifica el control coordinado de los convertidores del HESS.
//
// @details
// Utiliza modelos de planta para el convertidor del supercapacitor y de la
// batería para cerrar los lazos de control y verificar:
// 1. Regulación del bus DC a 24V y de la tensión del SC a 12.5V.
// 2. Respuesta ante saltos de carga (load jumps) y dinámica del bus.
// 3. Mapeo de la palabra de configuración del control (control_config[15:0]),
//    que ahora escribe la interfaz gráfica por UART en vez de los switches:
//    [0]: Selección de controlador PI/STC,
//    [1]: Cascada del convertidor 1, [2]: Cascada del convertidor 2,
//    [3]: Habilitación feedforward, [5:4]: Ley adaptiva (sin efecto todavía),
//    [7]: Habilitación gain scheduling, [15:8]: libres.
//    El bit [6] manejaba la acción integral del PI de corriente de batería;
//    esa habilitación se eliminó y el bit quedó sin uso.
//
// La corrida en modo STC vuelve a ejecutarse: ver RUN_STC_SIM más abajo.
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_control_subsystem ();

  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 4000; // 4 us
  parameter Q20 = 1 << 20;

  // Debe seguir a control_subsystem.USE_STC. Con la rama STC fuera del diseño
  // la segunda corrida mediría los PI y etiquetaría el resultado como STC, así
  // que se saltea entera y no se regenera su archivo de datos.
  localparam RUN_STC_SIM = 1;

  // Con 1, la corrida STC usa el desacoplamiento difeomórfico
  // (control_config[10]) y las ganancias del trabajo publicado divididas por
  // 2^W_SHIFT. Con 0, la salida del STC se usa como ciclo de trabajo directo y
  // las ganancias son las que midió tb_stc_current. Los dos juegos no son
  // intercambiables: cada uno vale para su modo.
  localparam USE_DECOUPLING = 1;

  // Ley adaptiva de ganancias, bits 4 y 5. Sólo tiene sentido con el
  // desacoplamiento: sus constantes son las del trabajo, y sin desacoplar
  // lambda_0 arrancaría unas 8000 veces por encima de lo que el lazo admite.
  // Con 1 las ganancias fijas de abajo dejan de tener efecto — la ley arranca
  // justo en ellas y se mueve desde ahí.
  localparam USE_ADAPTIVE = 1;

  // Canal 1 del trabajo = batería = convertidor 2; canal 2 = bus = convertidor 1.
  //   lambda_1 = 1.7e5 / 2^18 = 0.6485   alpha_1 = 10 * lambda_1
  //   lambda_2 = 1.62e4 / 2^13 = 1.9775  alpha_2 = 20 * lambda_2
  localparam signed [31:0] LAM_SC  = USE_DECOUPLING ? 32'h0001FA4 : 32'h0000800;
  localparam signed [31:0] ALP_SC  = USE_DECOUPLING ? 32'h00278D0 : 32'h000A000;
  localparam signed [31:0] LAM_BAT = USE_DECOUPLING ? 32'h0000A60 : 32'h0000800;
  localparam signed [31:0] ALP_BAT = USE_DECOUPLING ? 32'h00067C2 : 32'h000A000;

  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg                clk;
  reg                reset_n;
  reg [15:0]         control_config;

  // Señales medidas de modelo de planta
  reg  signed [31:0] i_sc_meas;
  reg  signed [31:0] i_bat_meas;
  reg  signed [31:0] v_sc_meas;
  reg  signed [31:0] v_bat_meas;
  reg  signed [31:0] v_bus_meas;

  // Referencias (externas/UART)
  reg  signed [31:0] i_sc_ref;
  reg  signed [31:0] i_bat_ref;
  reg  signed [31:0] i_bat_ref_target;
  reg  signed [31:0] v_sc_ref;
  reg  signed [31:0] v_bus_ref;

  // Salidas
  wire [11:0] d_1;
  wire [11:0] d_2;

  //--------------------------------------------------------------------
  // Modelo de planta de bus compartido — topología HESS (activa en paralelo)
  //
  //   DC/DC 1: Bidireccional (SC <-> Bus). Regula v_bus = 24V.
  //   DC/DC 2: Bidireccional (BAT <-> Bus). Regula v_sc = 12.5V.
  //
  // Dinámica escalada para simulación: C_sc = 0.4F para ver curvatura en 450ms.
  //--------------------------------------------------------------------
  localparam signed [63:0] TS_OVER_L_64    = 64'sd20972;  // (4us / 200uH) << 20
  localparam signed [63:0] TS_OVER_CBUS_64 = 64'sd953;    // (4us / 4400uF) << 20
  localparam signed [63:0] TS_OVER_CSC_64  = 64'sd4295;   // (4us / 1.0F) << 30 [Q30!]
  localparam signed [63:0] ONE_Q20_64      = 64'sd1048576;

  reg signed [63:0] d1_64, d2_64, om_d1_64, om_d2_64;
  reg signed [63:0] i_sc_q20, i_bat_q20;
  reg signed [63:0] v_bus_q20, v_sc_q20;
  reg signed [63:0] temp1, temp2, temp_dv1, temp_dv2, temp_leak;
  reg signed [63:0] load_power_W; // Potencia de carga en Watts
  reg signed [63:0] i_o_q20;

  always @(posedge clk) begin
    if (~reset_n) begin
      i_sc_q20  <= 64'sd0;
      i_bat_q20 <= 64'sd0;
      v_bus_q20 <= 48 * ONE_Q20_64;      
      v_sc_q20  <= 24 * ONE_Q20_64;      
      i_sc_meas <= 0; i_bat_meas <= 0; 
      v_bus_meas <= 48 * Q20; 
      v_sc_meas  <= 24 * Q20;
      v_bat_meas <= 24 * Q20; // Fuente de tensión constante de 24V para baterías
      load_power_W <= 64'sd150;         
      i_bat_ref <= 0;
    end else begin
      // Evitar propagación de 'x' desde las salidas del DUT
      d1_64    = (!(^d_1 === 1'bx)) ? ({52'd0, d_1} << 8) : 64'sd524288; // Valor predeterminado sensato 0.5
      d2_64    = (!(^d_2 === 1'bx)) ? ({52'd0, d_2} << 8) : 64'sd524288;
      om_d1_64 = ONE_Q20_64 - d1_64;
      om_d2_64 = ONE_Q20_64 - d2_64;

      temp1 = (om_d1_64 * v_bus_q20) >>> 20;
      temp1 = ((v_sc_q20 - temp1) * TS_OVER_L_64) >>> 20;
      i_sc_q20 <= i_sc_q20 + temp1; 

      temp2 = (om_d2_64 * v_bus_q20) >>> 20;
      temp2 = (($signed({32'd0, v_bat_meas}) - temp2) * TS_OVER_L_64) >>> 20;
      i_bat_q20 <= i_bat_q20 + temp2; 

      temp_dv1  = (om_d1_64 * i_sc_q20)  >>> 20;
      temp_dv2  = (om_d2_64 * i_bat_q20) >>> 20;
      
      // Modelo de Carga de Potencia Constante (CPL): i_o = P_o / v_bus
      if (v_bus_q20 > 64'sd0) begin
          i_o_q20 = (load_power_W <<< 40) / v_bus_q20;
      end else begin
          i_o_q20 = 64'sd0;
      end
      temp_leak = (i_o_q20 * TS_OVER_CBUS_64) >>> 20;
      
      v_bus_q20 <= v_bus_q20
                   + ((temp_dv1 * TS_OVER_CBUS_64) >>> 20)
                   + ((temp_dv2 * TS_OVER_CBUS_64) >>> 20)
                   - temp_leak;

      v_sc_q20 <= v_sc_q20 - ((i_sc_q20 * TS_OVER_CSC_64) >>> 30);

      i_sc_meas  <= i_sc_q20[31:0];
      i_bat_meas <= i_bat_q20[31:0];
      v_bus_meas <= v_bus_q20[31:0];
      v_sc_meas  <= v_sc_q20[31:0];
      
      // Filtro paso bajo para la referencia de corriente de batería del EMS (aproximando constante de tiempo de 1.28ms)
      i_bat_ref <= i_bat_ref + ((i_bat_ref_target - i_bat_ref) >>> 8);
    end
  end

  //--------------------------------------------------------------------
  // Infraestructura de pruebas
  //--------------------------------------------------------------------
  integer pass_count = 0;
  integer fail_count = 0;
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
  // Instanciación del DUT
  //--------------------------------------------------------------------
  // Las ganancias dejaron de ser parámetros: entran por los registros
  // 0x20-0x23 y llegan acá como puertos. El banco las ata a constantes, que es
  // lo mismo que hacía antes, pero ahora se podrían mover a mitad de una
  // corrida sin recompilar.
  control_subsystem DUT (
    .clk              (clk),
    .reset_n          (reset_n),
    .control_config (control_config),
    .lambda_sc        (LAM_SC ),
    .alpha_sc         (ALP_SC ),
    .lambda_bat       (LAM_BAT),
    .alpha_bat        (ALP_BAT),
    .i_sc             (i_sc_meas),
    .i_bat            (i_bat_meas),
    .v_sc             (v_sc_meas),
    .v_bat            (v_bat_meas),
    .v_bus            (v_bus_meas),
    .i_sc_ref         (i_sc_ref),
    .i_bat_ref        (i_bat_ref),
    .v_sc_ref         (v_sc_ref),
    .v_bus_ref        (v_bus_ref),
    .d_1              (d_1),
    .d_2              (d_2)
  );

  //--------------------------------------------------------------------
  // Generación de reloj
  //--------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_PERIOD/2) clk = ~clk;

  //--------------------------------------------------------------------
  // Registro de datos para graficado externo
  //--------------------------------------------------------------------
  integer log_file;
  initial begin
    log_file = $fopen("scripts/matlab/data/tb_control_subsystem_data.txt", "w");
    $fdisplay(log_file, "time,v_bus_ref,v_bus,i_sc_ref,i_sc,d1,v_sc_ref,v_sc,i_bat_ref,i_bat,d2");
  end

  always @(posedge clk) begin
    if (reset_n) begin
      // Exportar todas las señales de control relevantes directamente de los nodos internos
      // Las superficies de deslizamiento siguen sin registrarse. Con USE_STC = 1
      // la ruta DUT.g_stc.w_s1/w_s2 vuelve a existir, así que ya se podrían
      // sacar; agregarlas cambia las columnas del CSV y obliga a tocar
      // plot_controller_results.m, y eso es trabajo aparte.
      $fdisplay(log_file, "%t,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d",
                $time, v_bus_ref, v_bus_meas, DUT.Isc_ref_input_pi, i_sc_meas, d_1,
                v_sc_ref, v_sc_meas, DUT.Ibat_ref_input_pi, i_bat_meas, d_2);
    end
  end

  //--------------------------------------------------------------------
  // Secuencia de prueba: dos ejecuciones separadas (PI y STC)
  //--------------------------------------------------------------------
  initial begin
    $display("========================================");
    $display(" Fase 3.2: Subsistema de control");
    $display("========================================");

    //------------------------------------------------------------------
    // SIMULACIÓN 1: MODO PI
    //------------------------------------------------------------------
    log_file = $fopen("scripts/matlab/data/tb_control_subsystem_data_pi.txt", "w");
    $fdisplay(log_file, "time,v_bus_ref,v_bus,i_sc_ref,i_sc,d1,v_sc_ref,v_sc,i_bat_ref,i_bat,d2");
    
    $display(">>> INICIANDO SIMULACIÓN EN MODO PI");
    reset_n = 1'b0;
    control_config = 16'b0000_0000_0000_0000;
    v_bus_ref = 48 * Q20; 
    v_sc_ref  = 32'h1800000; // 24.0V
    i_sc_ref  = 32'd0;
    i_bat_ref_target = 32'd0;
    repeat (100) @(posedge clk);
    
    reset_n = 1'b1;
    // bit1 (SW3) habilita la cascada del bus; bit2 (SW4) la de tension de SC.
    // Antes bit2 quedaba en 0 y el banco forzaba el reset del PI a mano para
    // sortear la polaridad invertida; con el RTL corregido ya no hace falta.
    control_config = 16'b0000_0000_1000_0110; // Ambas cascadas activas, FF OFF, GS ON
    
    // Escenario de prueba completo: 150W -> 400 -> 150 -> 100 -> 150 -> 500 -> 150 -> -50 -> 150
    $display("  [PI: 0ms]   Carga base = 150W");
    i_bat_ref_target = 32'h640000; load_power_W = 150;    
    repeat (65000) @(posedge clk); // 325ms

    $display("  [PI: 325ms] Pulso 1: +250W (total 400W)");
    i_bat_ref_target = 32'h10AAB2A; load_power_W = 400;   
    repeat (1000) @(posedge clk);  // 5ms pulse (325-330ms)
    
    $display("  [PI: 330ms] Retorno a base: 150W");
    i_bat_ref_target = 32'h640000; load_power_W = 150;
    repeat (19000) @(posedge clk); // 425ms total

    $display("  [PI: 425ms] Pulso 2: -50W (total 100W)");
    i_bat_ref_target = 32'h42AAA8; load_power_W = 100;
    repeat (1000) @(posedge clk);  // 5ms (425-430ms)

    $display("  [PI: 430ms] Retorno a base: 150W");
    i_bat_ref_target = 32'h640000; load_power_W = 150;
    repeat (9000) @(posedge clk);  // 475ms total

    $display("  [PI: 475ms] Pulso 3: +350W (total 500W)");
    i_bat_ref_target = 32'h14D5500; load_power_W = 500;
    repeat (1000) @(posedge clk);  // 5ms (475-480ms)

    $display("  [PI: 480ms] Retorno a base: 150W");
    i_bat_ref_target = 32'h640000; load_power_W = 150;
    repeat (9000) @(posedge clk);  // 525ms total

    $display("  [PI: 525ms] Pulso 4: -200W (total -50W)");
    i_bat_ref_target = -32'h215540; load_power_W = -50;
    repeat (1000) @(posedge clk);  // 5ms (525-530ms)

    $display("  [PI: 530ms] Recuperación final: 150W");
    i_bat_ref_target = 32'h640000; load_power_W = 150;
    repeat (44000) @(posedge clk); // Hasta 750ms total
    
    $fclose(log_file);
    $display(">>> FINALIZADA SIMULACIÓN PI");

    //------------------------------------------------------------------
    // SIMULACIÓN 2: MODO STC (ver RUN_STC_SIM)
    //------------------------------------------------------------------
    if (RUN_STC_SIM) begin
      //------------------------------------------------------------------
      // RESET COMPLETO PARA SIGUIENTE SIMULACIÓN
      //------------------------------------------------------------------
      reset_n = 1'b0;
      repeat (500) @(posedge clk);

      //------------------------------------------------------------------
      // SIMULACIÓN 2: MODO STC
      //------------------------------------------------------------------
      log_file = $fopen("scripts/matlab/data/tb_control_subsystem_data_stc.txt", "w");
      $fdisplay(log_file, "time,v_bus_ref,v_bus,i_sc_ref,i_sc,d1,v_sc_ref,v_sc,i_bat_ref,i_bat,d2");

      $display(">>> INICIANDO SIMULACIÓN EN MODO STC");
      v_bus_ref = 48 * Q20; 
      v_sc_ref  = 32'h1800000;
      i_sc_ref  = 32'd0;
      i_bat_ref_target = 32'd0;
      repeat (100) @(posedge clk);

      reset_n = 1'b1;
      // Bits 8 y 9 encendidos: superficies cruzadas. Es lo que corresponde
      // acá, porque este banco cierra el bus con los dos convertidores y las
      // superficies de corriente pura no regulan el bus: con ellas la carga
      // de potencia constante lo dispara y lo que se mediría es eso.
      // El paso 1, con corriente pura y un solo convertidor, se mide en
      // tb_stc_current.
      // Bit 10: desacoplamiento, según USE_DECOUPLING. En modo desacoplado se
      // enciende también la prealimentación (bit 3): el desacoplamiento
      // entrega una corrección alrededor del ciclo de trabajo de equilibrio, y
      // en Simulink ese equilibrio lo pone la etapa "Control nominal", que en
      // el RTL no existe y cuyo pariente más cercano es feedforward_voltage.
      // Bits 4 y 5: ley adaptiva por convertidor, según USE_ADAPTIVE.
      control_config = (USE_DECOUPLING ? 16'b0000_0111_1000_0011
                                       : 16'b0000_0011_1000_0011)
                     | (USE_ADAPTIVE   ? 16'b0000_0000_0011_0000
                                       : 16'b0000_0000_0000_0000);

      // Escenario de prueba completo
      $display("  [STC: 0ms]   Carga base = 150W");
      i_bat_ref_target = 32'h640000; load_power_W = 150;    
      repeat (65000) @(posedge clk); // 325ms

      $display("  [STC: 325ms] Pulso 1: +250W (total 400W)");
      i_bat_ref_target = 32'h10AAB2A; load_power_W = 400;   
      repeat (1000) @(posedge clk);  // 5ms pulse
    
      $display("  [STC: 330ms] Retorno a base: 150W");
      i_bat_ref_target = 32'h640000; load_power_W = 150;
      repeat (19000) @(posedge clk); // 425ms total

      $display("  [STC: 425ms] Pulso 2: -50W (total 100W)");
      i_bat_ref_target = 32'h42AAA8; load_power_W = 100;
      repeat (1000) @(posedge clk); 

      $display("  [STC: 430ms] Retorno a base: 150W");
      i_bat_ref_target = 32'h640000; load_power_W = 150;
      repeat (9000) @(posedge clk); 

      $display("  [STC: 475ms] Pulso 3: +350W (total 500W)");
      i_bat_ref_target = 32'h14D5500; load_power_W = 500;
      repeat (1000) @(posedge clk); 

      $display("  [STC: 480ms] Retorno a base: 150W");
      i_bat_ref_target = 32'h640000; load_power_W = 150;
      repeat (9000) @(posedge clk); 

      $display("  [STC: 525ms] Pulso 4: -200W (total -50W)");
      i_bat_ref_target = -32'h215540; load_power_W = -50;
      repeat (1000) @(posedge clk); 

      $display("  [STC: 530ms] Recuperación final: 150W");
      i_bat_ref_target = 32'h640000; load_power_W = 150;
      repeat (44000) @(posedge clk); // Hasta 750ms total

      $fclose(log_file);
      $display(">>> FINALIZADA SIMULACIÓN STC");
    end else begin
      $display(">>> SIMULACIÓN STC OMITIDA (RUN_STC_SIM = 0)");
      $display("    La rama super-twisting está fuera del diseño (USE_STC = 0).");
      $display("    tb_control_subsystem_data_stc.txt NO se regeneró: si quedó");
      $display("    uno de una corrida anterior, está desactualizado.");
    end

    $display("========================================");
    $display(" Fin de la simulación");
    $display("========================================");
    $stop;
  end

endmodule
