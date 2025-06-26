//======================================================================
//
// @file       pwm_generator.v
// @brief      Genera señales PWM complementarias con tiempo muerto (dead time)
//             para controlar una etapa de potencia (ej. medio puente).
//
// @author     
// @date       2024-05-21
//
// @note       Este módulo es síncrono y la frecuencia del PWM está determinada
//             por la frecuencia del reloj de entrada `pwm_clk`.
//
//======================================================================


//======================================================================
// @module    pwm_generator
// @brief     Generador de PWM complementario con tiempo muerto.
//
// @details
// El módulo PWM se encarga de excitar las llaves de los convertidores según
// el ciclo de trabajo (`D`) ingresado. Genera dos señales de salida, `pwm_low` y
// `pwm_high`, que son complementarias para controlar una etapa de potencia.
//
// El funcionamiento se basa en un contador (`HDL_Counter_out1`) que utiliza el
// `pwm_clk` de entrada. Este contador genera una portadora de diente de sierra.
// - La señal `pwm_low` se mantiene en alto hasta que el contador alcanza el valor del
//   ciclo de trabajo `D`.
// - La señal `pwm_high`, al ser complementaria, está en bajo mientras `pwm_low` está en
//   alto. Para evitar que ambas llaves de potencia se cierren al mismo tiempo
//   `pwm_high` espera un ciclo de reloj adicional después de que `pwm_low`
//   se desactiva antes de ponerse en alto. Este retardo implementa el
//   tiempo muerto (dead time).
//
// La entrada `SW` actúa como una habilitación general del módulo, y la salida
// `on` refleja su estado para verificación.
//
// @port      pwm_clk  		 - Entrada, 1-bit,  Reloj de alta frecuencia que define la resolución y frecuencia del PWM.
// @port      pwm_en   		 - Entrada, 1-bit,  Habilitación del generador PWM (1: habilitado, 0: deshabilitado/reset).
// @port      duty_cycle    - Entrada, 12-bit, Valor del ciclo de trabajo (0 a 4095).
// @port      pwm_active 	 - Salida,  1-bit,  Refleja el estado de la habilitación `SW`.
// @port      pwm_low 		 - Salida,  1-bit,  Señal PWM para la llave inferior de la etapa de potencia.
// @port      pwm_high 		 - Salida,  1-bit,  Señal PWM para la llave superior (complementaria a pwm_low con tiempo muerto).
//======================================================================

`timescale 1 ns / 1 ns

module pwm_generator (
    input pwm_clk,
    input pwm_en,
    input [11:0] duty_cycle,  // ufix12
    output pwm_active,
    output pwm_low,
    output pwm_high
);

  //--------------------------------------------------------------------
  // Señales internas
  //--------------------------------------------------------------------
  reg  [15:0] HDL_Counter_out1;  // Contador principal de 12 bits (diente de sierra).
  reg  [15:0] HDL_Counter_stepreg;  // Lógica para el incremento/reset del contador.


  // Señales para llave inferior (pwm_low)
  wire        switch_compare_1;
  wire        Constant1_out1;  // Renombrado para evitar conflicto
  wire [15:0] Comparator_A_1_1;
  wire        Comparator_A_relop1;
  wire        Switch_out1;

  // Señales para llave superior (pwm_high)
  wire [11:0] Constant_out1;  // ufix12
  wire [12:0] Sum2_1;
  wire [12:0] Sum2_2;
  wire [12:0] Sum2_out1;
  wire [15:0] Comparator_B_1_1;
  wire        Comparator_B_relop1;

  //--------------------------------------------------------------------
  // Lógica del contador
  //--------------------------------------------------------------------
  // Este contador genera una portadora de diente de sierra de 0 a 4094.
  always @(posedge pwm_clk) begin : HDL_Counter_step_process
    if (pwm_en == 1'b0) begin
      HDL_Counter_stepreg <= 16'b0000000000000001;
    end else begin
      if (HDL_Counter_out1 == 16'b0000111111111110) begin
        HDL_Counter_stepreg <= 16'b1111000000000001;
      end else begin
        HDL_Counter_stepreg <= 16'b0000000000000001;
      end
    end
  end

  always @(posedge pwm_clk) begin : HDL_Counter_process
    if (pwm_en == 1'b0) begin
      HDL_Counter_out1 <= 16'b0000000000000000;
    end else begin
      HDL_Counter_out1 <= HDL_Counter_out1 + HDL_Counter_stepreg;
    end
  end

  //--------------------------------------------------------------------
  // Lógica de generación de pwm_low
  //--------------------------------------------------------------------
  // pwm_low se activa cuando el contador es menor o igual que el ciclo de trabajo D. 
  assign switch_compare_1 = HDL_Counter_out1 >= 16'd1; // Dead time de un ciclo de clock PWM (~12ns)
  assign Constant1_out1 = 1'b0;  // Asignación para el caso de contador en 0.
  assign Comparator_A_1_1 = {4'b0, duty_cycle};
  assign Comparator_A_relop1 = Comparator_A_1_1 >= HDL_Counter_out1;
  assign Switch_out1 = (switch_compare_1 == 1'b0 ? Constant1_out1 : Comparator_A_relop1);
  assign pwm_low = Switch_out1;
  assign Constant_out1 = 12'b000000000001;  // Dead time de un ciclo de clock PWM (~12ns)

  //--------------------------------------------------------------------
  // Lógica de generación de pwm_high
  //--------------------------------------------------------------------
  // pwm_low se activa cuando el contador es mayor que D más el tiempo muerto.
  // El tiempo muerto es de 1 ciclo de reloj.
  assign Sum2_1 = {1'b0, Constant_out1};
  assign Sum2_2 = {1'b0, duty_cycle};
  assign Sum2_out1 = Sum2_1 + Sum2_2;  // Umbral para pwm_high = D + 1
  assign Comparator_B_1_1 = {3'b0, Sum2_out1};
  assign Comparator_B_relop1 = Comparator_B_1_1 < HDL_Counter_out1;
  assign pwm_high = Comparator_B_relop1;


  // Salida de estado
  assign pwm_active = pwm_en;

endmodule

