//======================================================================
//
// @file       feedforward_voltage.v
// @brief      Calcula la componente de prealimentación (feedforward) del
//             ciclo de trabajo basándose en las tensiones de entrada y salida.
//
// @author     
// @date       2024-05-21
//
// @note       Este módulo es puramente combinacional e implementa una división
//             para calcular la relación de conversión de tensión.
//
//======================================================================


//======================================================================
// @module    feedforward_voltage
// @brief     Calculador de la componente de prealimentación (feedforward) del ciclo de trabajo.
//
// @details
// Este módulo implementa una estrategia de control por prealimentación para
// mejorar la respuesta dinámica del convertidor. Calcula la componente del
// ciclo de trabajo (D) que teóricamente se necesita para alcanzar la tensión
// de salida deseada, basándose en la tensión de entrada.
//
// Para un convertidor elevador, la relación ideal es:
//   V_salida / V_entrada = 1 / (1 - D)
//
// Despejando D, la ecuación que este módulo implementa es:
//   D_feedforward = 1 - (V_entrada / V_salida_ref)
//
// Donde `V_entrada` es `v_sc` y `V_salida_ref` es `v_bus_ref`.
//
// El módulo realiza esta operación usando aritmética de punto fijo y una
// división combinacional. Incluye lógica de protección para evitar la división
// por cero y satura el resultado si este excede los límites representables.
//
// La salida puede ser deshabilitada a través de la entrada `enable`, en cuyo
// caso la componente de feedforward será cero.
//
// @port      v_sc           	- Entrada, 32-bit, Tensión de entrada del convertidor (ej. supercapacitor) en formato sfix32_En20.
// @port      v_bus_ref      	- Entrada, 32-bit, Tensión de salida de referencia (bus DC) en formato sfix32_En20.
// @port      enable          - Entrada, 1-bit,  Habilita la salida de feedforward (1: Habilitado, 0: Salida es cero).
// @port      o_D_feedforward - Salida,  12-bit, Componente de prealimentación del ciclo de trabajo en formato ufix12_En12.
//======================================================================

`timescale 1 ns / 1 ns

module feedforward_voltage (
    input  signed [31:0] v_sc,         
    input  signed [31:0] v_bus_ref,    
    input                enable,
    output        [11:0] control_action
);

  //------------------------------------------------------------------
  // Señales internas
  //------------------------------------------------------------------
    // Lógica para el término '1 - v_sc'
    wire signed [31:0] Data_Type_Conversion1_out1; // v_bus_ref con formato ajustado
    wire signed [31:0] Sum1_sub_cast;              // v_bus_ref con formato ajustado para la resta
    wire signed [31:0] Sum1_out1;                  // Numerador de la división: (v_bus_ref - v_sc)
    wire signed [32:0] Sum1_out1_dtc;              // Numerador con extensión de signo
	 
      // Lógica de la división
    reg signed [31:0]  Divide2_out1;               // Resultado de la división, saturado
    reg signed [32:0]  Divide2_c;                  // Resultado de la división antes de la saturación
    reg signed [32:0]  Divide2_div_temp;           // Variable temporal para la división

    // Lógica de la salida
    wire [11:0]        Data_Type_Conversion2_out1; // Resultado final ajustado a 12 bits


  //------------------------------------------------------------------
  // Lógica de cálculo
  //------------------------------------------------------------------
  
  // La ecuación implementada es D = 1 - (v_sc / v_bus_ref), que es equivalente a (v_bus_ref - v_sc) / v_bus_ref.

    // 1. Preparar el denominador para la división (v_bus_ref)
    // Se ajusta el formato de punto fijo de v_bus_ref.
  assign Sum1_sub_cast = {Data_Type_Conversion1_out1[16:0], 15'b000000000000000};
  assign Sum1_out1 = Sum1_sub_cast - v_sc;

    // 2. Calcular el numerador (v_bus_ref - v_sc)
  assign Sum1_out1_dtc = {Sum1_out1[31], Sum1_out1};

    // 3. Realizar la división combinacional: (v_bus_ref - v_sc) / v_bus_ref
    // Este bloque 'always' describe un divisor combinacional con protección contra división por cero.
  always @(Data_Type_Conversion1_out1, Sum1_out1_dtc) begin
    Divide2_div_temp = 33'sh0;
         // Protección contra división por cero
    if (Data_Type_Conversion1_out1 == 32'sb0) begin
      if (Sum1_out1_dtc < 33'sh0) begin
        Divide2_c = 33'sh100000000; // Resultado mínimo si el numerador es negativo
      end else begin
        Divide2_c = 33'sh0FFFFFFFF; // Resultado máximo si el numerador es positivo
      end
    end else begin
	          // Operación de división
      Divide2_div_temp = Sum1_out1_dtc / Data_Type_Conversion1_out1;
      Divide2_c = Divide2_div_temp;
    end
	         // Saturación del resultado de la división
    if ((Divide2_c[32] == 1'b0) && (Divide2_c[31] != 1'b0)) begin
      Divide2_out1 = 32'sb01111111111111111111111111111111; // Saturar a máximo positivo
    end else if ((Divide2_c[32] == 1'b1) && (Divide2_c[31] != 1'b1)) begin
      Divide2_out1 = 32'sb10000000000000000000000000000000; // Saturar a mínimo negativo
    end else begin
      Divide2_out1 = Divide2_c[31:0];
    end
  end

	// 4. Convertir el resultado al formato de salida final (ufix12_En12)
  assign Data_Type_Conversion2_out1 = Divide2_out1[14:3];

    // 5. Habilitar o deshabilitar la salida de feedforward
  assign o_D_feedforward = (enable) ? Data_Type_Conversion2_out1 : 12'b0000_0000_0000;

endmodule 

