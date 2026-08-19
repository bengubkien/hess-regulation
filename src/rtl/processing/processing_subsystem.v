//======================================================================
//
// @file       processing_subsystem.v
// @brief      Subsistema de acondicionamiento de señales que escala y filtra
//             las lecturas crudas del ADC.
//
// @author     Benjamín Gubkien
// @date       2025-06-25
//
// @note       Este subsistema aplica una refactorización clave al utilizar
//             módulos genéricos parametrizables para el escalado y el filtrado.
//
//======================================================================


//======================================================================
// @module    processing_subsystem
// @brief     Escala y filtra las 5 señales analógicas del sistema.
//
// @details
// Este módulo toma las 5 lecturas crudas de 12 bits del ADC y las procesa en
// dos etapas para entregar señales limpias y en formato de punto fijo, listas
// para ser usadas por los lazos de control.
//
// 1.  Etapa de escalado (scaling): Cada señal cruda pasa por una instancia
//     de un escalador lineal genérico (`generic_scaler`). Este aplica una
//     ganancia y un offset específicos para cada canal, convirtiendo el valor
//     del ADC a su unidad física correspondiente (Amperios o Voltios) en un
//     formato de punto fijo de 32 bits.
//
// 2.  Etapa de filtrado (filtering): Las señales escaladas (pero aún con
//     ruido) pasan a través de un filtro IIR paso bajo (`iir_filter`) para
//     suavizar la lectura y eliminar el ruido de alta frecuencia.
//
// El resultado es un conjunto de 5 señales de 32 bits, filtradas y listas
// para el sistema de control.
//
// @port      clk             	  - Entrada, 1-bit,  Reloj para los filtros (ej. loop_clk).
// @port      reset_n         	  - Entrada, 1-bit,  Reset activo en bajo para los filtros.
// @port      adc_ch_1_raw     	  - Entrada, 12-bit, Dato crudo del ADC para I_sc.
// @port      adc_ch_2_raw     	  - Entrada, 12-bit, Dato crudo del ADC para V_bus.
// @port      adc_ch_3_raw         - Entrada, 12-bit, Dato crudo del ADC para I_bat.
// @port      adc_ch_4_raw    	  - Entrada, 12-bit, Dato crudo del ADC para V_sc.
// @port      adc_ch_5_raw  	     - Entrada, 12-bit, Dato crudo del ADC para V_bat.
// @port      i_sc_filtered        - Salida,  32-bit, Señal I_sc escalada y filtrada.
// @port      v_bus_filtered       - Salida,  32-bit, Señal V_bus escalada y filtrada.
// @port      i_bat_filtered       - Salida,  32-bit, Señal I_bat escalada y filtrada.
// @port      v_sc_filtered        - Salida,  32-bit, Señal V_sc escalada y filtrada.
// @port      v_bat_filtered       - Salida,  32-bit, Señal V_bat escalada y filtrada.
//======================================================================

`timescale 1ns / 1ps

module processing_subsystem (
    input                clk,
    input                reset_n,
    input         [11:0] adc_ch_1_raw,    // i_sc
    input         [11:0] adc_ch_2_raw,    // v_bus
    input         [11:0] adc_ch_3_raw,    // i_bat
    input         [11:0] adc_ch_4_raw,    // v_sc
    input         [11:0] adc_ch_5_raw,    // v_bat
    output signed [31:0] i_sc_filtered,
    output signed [31:0] v_bus_filtered,
    output signed [31:0] i_bat_filtered,
    output signed [31:0] v_sc_filtered,
    output signed [31:0] v_bat_filtered
);

  // Señales internas (salidas de la etapa de escalado)
  wire signed [31:0] i_sc_scaled;
  wire signed [31:0] v_bus_scaled;
  wire signed [31:0] i_bat_scaled;
  wire signed [31:0] v_sc_scaled;
  wire signed [31:0] v_bat_scaled;

  //--------------------------------------------------------------------
  // Etapa 1: Escalado (conversión de ADC a punto fijo)
  //--------------------------------------------------------------------
  // Recta de calibración de cada canal: valor = GAIN * cuenta + OFFSET, con
  // ambas constantes en sfix32_En20. GAIN/2^20 son unidades de ingeniería por
  // cuenta del ADC y OFFSET/2^20 el valor correspondiente a la cuenta cero.
  // Los canales de corriente tienen pendiente negativa: el sensor está
  // invertido y entrega su fondo de escala positivo en la cuenta baja.
  //
  //   canal   pendiente          origen        procedencia
  //   i_sc    -9.0179e-3 A/cta   +19.0686 A    recalibrado 2026-08-18
  //   v_bus    2.0462e-2 V/cta   + 0.8624 V    recalibrado 2026-08-18
  //   i_bat   -8.9722e-3 A/cta   +19.0086 A    heredado de hss-vehicular
  //   v_sc     7.3719e-3 V/cta   + 0.4516 V    recalibrado 2026-07-02
  //   v_bat    7.5703e-3 V/cta   - 0.0564 V    heredado de hss-vehicular
  //
  // Estos valores deben coincidir con los de interfaz-python/calibration.py:
  // allí COEFF = GAIN/2^20 y OFFSET_py = OFFSET/2^20.
  localparam signed [31:0] GAIN_I_SC  = -32'sd9456;
  localparam signed [31:0] OFF_I_SC   =  32'sd19994879;
  localparam signed [31:0] GAIN_V_BUS =  32'sd21456;
  localparam signed [31:0] OFF_V_BUS  =  32'sd904320;
  localparam signed [31:0] GAIN_I_BAT = -32'sd9408;
  localparam signed [31:0] OFF_I_BAT  =  32'sd19931931;
  localparam signed [31:0] GAIN_V_SC  =  32'sd7730;
  localparam signed [31:0] OFF_V_SC   =  32'sd473560;
  localparam signed [31:0] GAIN_V_BAT =  32'sd7938;
  localparam signed [31:0] OFF_V_BAT  = -32'sd59165;

  // Canal 1: Corriente del supercapacitor (i_sc)
  adc_scaler #(.GAIN(GAIN_I_SC), .OFFSET(OFF_I_SC)) SCALER_I_SC_INST (
      .adc_raw(adc_ch_1_raw), .scaled(i_sc_scaled)
  );

  // Canal 2: Tensión del bus (v_bus)
  adc_scaler #(.GAIN(GAIN_V_BUS), .OFFSET(OFF_V_BUS)) SCALER_V_BUS_INST (
      .adc_raw(adc_ch_2_raw), .scaled(v_bus_scaled)
  );

  // Canal 3: Corriente de la batería (i_bat)
  adc_scaler #(.GAIN(GAIN_I_BAT), .OFFSET(OFF_I_BAT)) SCALER_I_BAT_INST (
      .adc_raw(adc_ch_3_raw), .scaled(i_bat_scaled)
  );

  // Canal 4: Tensión del supercapacitor (v_sc)
  adc_scaler #(.GAIN(GAIN_V_SC), .OFFSET(OFF_V_SC)) SCALER_V_SC_INST (
      .adc_raw(adc_ch_4_raw), .scaled(v_sc_scaled)
  );

  // Canal 5: Tensión de la batería (v_bat)
  adc_scaler #(.GAIN(GAIN_V_BAT), .OFFSET(OFF_V_BAT)) SCALER_V_BAT_INST (
      .adc_raw(adc_ch_5_raw), .scaled(v_bat_scaled)
  );

  //--------------------------------------------------------------------
  // Etapa 2: Filtrado Digital
  //--------------------------------------------------------------------

  iir_filter FILTER_I_SC_INST (
      .clk(clk),
      .reset(~reset_n),
      .signal(i_sc_scaled),
      .filtered_signal(i_sc_filtered)
  );

  iir_filter FILTER_V_BUS_INST (
      .clk(clk),
      .reset(~reset_n),
      .signal(v_bus_scaled),
      .filtered_signal(v_bus_filtered)
  );

  iir_filter FILTER_I_BAT_INST (
      .clk(clk),
      .reset(~reset_n),
      .signal(i_bat_scaled),
      .filtered_signal(i_bat_filtered)
  );

  iir_filter FILTER_V_SC_INST (
      .clk(clk),
      .reset(~reset_n),
      .signal(v_sc_scaled),
      .filtered_signal(v_sc_filtered)
  );

  iir_filter FILTER_V_BAT_INST (
      .clk(clk),
      .reset(~reset_n),
      .signal(v_bat_scaled),
      .filtered_signal(v_bat_filtered)
  );

endmodule
