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
  // Etapa 1: Escalado (conversión de ADC a punto Fijo)
  //--------------------------------------------------------------------

  // Canal 1: Corriente del supercapacitor (i_sc)
  scaler_sc_current SCALER_I_SC_INST(
      .i_sc_raw(adc_ch_1_raw), .i_sc_scaled(i_sc_scaled)
  );

  // Canal 2: Tensión del bus (v_bus)
  scaler_load_voltage SCALER_V_BUS_INST(
      .v_bus_raw(adc_ch_2_raw), .v_bus_scaled(v_bus_scaled)
  );

  // Canal 3: Corriente de la batería (i_bat)
  scaler_bat_current SCALER_I_BAT_INST(
      .i_bat_raw(adc_ch_3_raw), .i_bat_scaled(i_bat_scaled)
  );

  // Canal 4: Tensión del supercapacitor (v_sc)
  scaler_sc_voltage SCALER_V_SC_INST(
      .v_sc_raw(adc_ch_4_raw), .v_sc_scaled(v_sc_scaled)
  );

  // Canal 5: Tensión de la Batería (V_bat)	 
  scaler_bat_voltage SCALER_V_BAT_INST(
      .v_bat_raw(adc_ch_5_raw), .v_bat_scaled(v_bat_scaled)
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
