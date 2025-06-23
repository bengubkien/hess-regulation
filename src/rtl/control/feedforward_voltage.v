//======================================================================
//
// @file       feedforward_voltage.v
// @brief      Calcula la componente de prealimentación (feedforward) del
//             ciclo de trabajo basándose en las tensiones de entrada y salida.
//
// @author     Generado por MATLAB HDL Coder, adaptado por Equipo de Diseño.
// @company    Tu Empresa S.A.
// @date       2024-05-21
//
// @copyright  Copyright (c) 2024, Tu Empresa S.A. Todos los derechos reservados.
//
// @note       Este módulo es puramente combinacional e implementa una división
//             para calcular la relación de conversión de tensión.
//
//======================================================================
//
// Historial de Revisiones:
//
// Versión | Fecha      | Autor                   | Descripción
// --------|------------|-------------------------|---------------------------------
//   1.0   | 2024-05-21 | Equipo de Diseño Digital| Creación inicial a partir de modelo
//         |            |                         | MATLAB y aplicación del estándar
//         |            |                         | de documentación.
//
//======================================================================


//======================================================================
// @module    feedforward_Tension
// @brief     Calculador de la componente de prealimentación (feedforward) del ciclo de trabajo.
//
// @details
// Este módulo implementa una estrategia de control por prealimentación para
// mejorar la respuesta dinámica del convertidor. Calcula la componente del
// ciclo de trabajo (D) que teóricamente se necesita para alcanzar la tensión
// de salida deseada, basándose en la tensión de entrada.
//
// Para un convertidor elevador (Boost), la relación ideal es:
//   V_salida / V_entrada = 1 / (1 - D)
//
// Despejando D, la ecuación que este módulo implementa es:
//   D_feedforward = 1 - (V_entrada / V_salida_ref)
//
// Donde `V_entrada` es `i_Vsc` y `V_salida_ref` es `i_Vbus_ref`.
//
// El módulo realiza esta operación usando aritmética de punto fijo y una
// división combinacional. Incluye lógica de protección para evitar la división
// por cero y satura el resultado si este excede los límites representables.
//
// La salida puede ser deshabilitada a través de la entrada `enable`, en cuyo
// caso la componente de feedforward será cero.
//
// @port      i_Vsc           - Entrada, 32-bit, Tensión de entrada del convertidor (ej. supercapacitor) en formato sfix32_En20.
// @port      i_Vbus_ref      - Entrada, 32-bit, Tensión de salida de referencia (bus DC) en formato sfix32_En20.
// @port      enable          - Entrada, 1-bit,  Habilita la salida de feedforward (1: Habilitado, 0: Salida es cero).
// @port      o_D_feedforward - Salida,  12-bit, Componente de prealimentación del ciclo de trabajo en formato ufix12_En12.
//======================================================================

`timescale 1 ns / 1 ns

module feedforward_Tension (
    input  signed [31:0] i_Vsc,           // sfix32_En20
    input  signed [31:0] i_Vbus_ref,      // sfix32_En20
    input                enable,
    output        [11:0] o_D_feedforward  // ufix12_En12
);


  wire signed [31:0] Data_Type_Conversion1_out1;  // sfix32_En5
  wire signed [31:0] Sum1_sub_cast;  // sfix32_En20
  wire signed [31:0] Sum1_out1;  // sfix32_En20
  wire signed [32:0] Sum1_out1_dtc;  // sfix33_En20
  reg signed [31:0] Divide2_out1;  // sfix32_En15
  wire [11:0] Data_Type_Conversion2_out1;  // ufix12_En12
  reg signed [32:0] Divide2_c;  // sfix33_En15
  reg signed [32:0] Divide2_div_temp;  // sfix33_En15


  assign Data_Type_Conversion1_out1 = {{15{i_Vbus_ref[31]}}, i_Vbus_ref[31:15]};



  assign Sum1_sub_cast = {Data_Type_Conversion1_out1[16:0], 15'b000000000000000};
  assign Sum1_out1 = Sum1_sub_cast - i_Vsc;



  assign Sum1_out1_dtc = {Sum1_out1[31], Sum1_out1};



  always @(Data_Type_Conversion1_out1, Sum1_out1_dtc) begin
    Divide2_div_temp = 33'sh000000000;
    if (Data_Type_Conversion1_out1 == 32'sb00000000000000000000000000000000) begin
      if (Sum1_out1_dtc < 33'sh000000000) begin
        Divide2_c = 33'sh100000000;
      end else begin
        Divide2_c = 33'sh0FFFFFFFF;
      end
    end else begin
      Divide2_div_temp = Sum1_out1_dtc / Data_Type_Conversion1_out1;
      Divide2_c = Divide2_div_temp;
    end
    if ((Divide2_c[32] == 1'b0) && (Divide2_c[31] != 1'b0)) begin
      Divide2_out1 = 32'sb01111111111111111111111111111111;
    end else if ((Divide2_c[32] == 1'b1) && (Divide2_c[31] != 1'b1)) begin
      Divide2_out1 = 32'sb10000000000000000000000000000000;
    end else begin
      Divide2_out1 = Divide2_c[31:0];
    end
  end



  assign Data_Type_Conversion2_out1 = Divide2_out1[14:3];



  assign o_D_feedforward = (enable) ? Data_Type_Conversion2_out1 : 12'b0000_0000_0000;

endmodule  // feedforward_Tension

