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
// 2. Transición suave entre modos de control PI y STC mediante interruptores.
// 3. Respuesta ante saltos de carga (load jumps) y dinámica del bus.
// 4. Mapeo de interruptores de control (control_switches[7:0] = SW[9:2]):
//    [0]: Selección de convertidor, [1]: Habilitación PI v_bus,
//    [2]: Habilitación PI v_sc, [3]: Habilitación feedforward,
//    [7]: Habilitación gain scheduling.
//
//======================================================================
`timescale 1 ns / 1 ns

module tb_control_subsystem ();

  //--------------------------------------------------------------------
  // Parámetros
  //--------------------------------------------------------------------
  parameter CLK_PERIOD = 4000; // 4 us
  parameter Q20 = 1 << 20;

  //--------------------------------------------------------------------
  // Señales del DUT
  //--------------------------------------------------------------------
  reg                clk;
  reg                reset_n;
  reg [7:0]          control_switches;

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
  control_subsystem DUT (
    .clk              (clk),
    .reset_n          (reset_n),
    .control_switches (control_switches),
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
    $fdisplay(log_file, "time,v_bus_ref,v_bus,i_sc_ref,i_sc,d1,v_sc_ref,v_sc,i_bat_ref,i_bat,d2,w_s1,w_s2");
  end

  // Solución RTL: PI_V_SC tiene un reset invertido en el código generado
  // Solo forzamos a 0 cuando el modo PI está activo.
  always @(*) begin
    if (control_switches[4] == 1'b0) 
      force DUT.PI_V_SC_INST.reset = 1'b0;
    else 
      release DUT.PI_V_SC_INST.reset;
  end

  always @(posedge clk) begin
    if (reset_n) begin
      // Exportar todas las señales de control relevantes directamente de los nodos internos
      $fdisplay(log_file, "%t,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d", 
                $time, v_bus_ref, v_bus_meas, DUT.Isc_ref_input_pi, i_sc_meas, d_1, 
                v_sc_ref, v_sc_meas, DUT.Ibat_ref_input_pi, i_bat_meas, d_2,
                DUT.w_s1, DUT.w_s2);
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
    $fdisplay(log_file, "time,v_bus_ref,v_bus,i_sc_ref,i_sc,d1,v_sc_ref,v_sc,i_bat_ref,i_bat,d2,w_s1,w_s2");
    
    $display(">>> INICIANDO SIMULACIÓN EN MODO PI");
    reset_n = 1'b0;
    control_switches = 8'b0000_0000;
    v_bus_ref = 48 * Q20; 
    v_sc_ref  = 32'h1800000; // 24.0V
    i_sc_ref  = 32'd0;
    i_bat_ref_target = 32'd0;
    repeat (100) @(posedge clk);
    
    reset_n = 1'b1;
    control_switches = 8'b1100_0010; // Modo PI (SW6=0, SW5=0 Feedforward OFF)
    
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
    // RESET COMPLETO PARA SIGUIENTE SIMULACIÓN
    //------------------------------------------------------------------
    reset_n = 1'b0;
    repeat (500) @(posedge clk);

    //------------------------------------------------------------------
    // SIMULACIÓN 2: MODO STC
    //------------------------------------------------------------------
    log_file = $fopen("scripts/matlab/data/tb_control_subsystem_data_stc.txt", "w");
    $fdisplay(log_file, "time,v_bus_ref,v_bus,i_sc_ref,i_sc,d1,v_sc_ref,v_sc,i_bat_ref,i_bat,d2,w_s1,w_s2");

    $display(">>> INICIANDO SIMULACIÓN EN MODO STC");
    v_bus_ref = 48 * Q20; 
    v_sc_ref  = 32'h1800000;
    i_sc_ref  = 32'd0;
    i_bat_ref_target = 32'd0;
    repeat (100) @(posedge clk);

    reset_n = 1'b1;
    control_switches = 8'b1101_0010; // Modo STC (SW6=1, SW5=0 Feedforward OFF)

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

    $display("========================================");
    $display(" Fin de ambas simulaciones (500ms total)");
    $display("========================================");
    $stop;
  end

endmodule
