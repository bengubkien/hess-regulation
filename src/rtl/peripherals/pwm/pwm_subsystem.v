//======================================================================
//
// @file       pwm_subsystem.v
// @brief      Subsistema de generación de PWM que controla las dos etapas
//             de potencia del convertidor.
//
// @author     Benjamín Gubkien
// @date       2025-06-27
//
//======================================================================


//======================================================================
// @module    pwm_subsystem
// @brief     Genera y dirige las señales PWM para dos convertidores.
//
// @details
// Este módulo encapsula la lógica de generación de PWM para los dos
// convertidores del sistema. Recibe los valores de ciclo de trabajo calculados
// por el subsistema de control y utiliza dos instancias del `pwm_generator`
// para crear las señales complementarias (low-side y high-side) con tiempo
// muerto para cada convertidor.
//
// Además, este subsistema se encarga de la asignación final de estas señales
// a los pines de salida físicos, basándose en las señales de habilitación
// correspondientes. Si un PWM está deshabilitado, su pin de salida se
// mantendrá en bajo.
//
// @port      pwm_clk          	- Entrada, Reloj de alta frecuencia para los generadores PWM.
// @port      duty_clk            - Reloj de 250 kHz de las entradas de duty registradas.
// @port      reset_n             - Reset global; liberacion local sincronizada a pwm_clk.
// @port      duty_cycle_1     	- Entrada, Ciclo de trabajo de 12 bits para el convertidor 1.
// @port      duty_cycle_2     	- Entrada, Ciclo de trabajo de 12 bits para el convertidor 2.
// @port      pwm_1_enable      	- Entrada, Habilitación para las salidas del PWM 1.
// @port      pwm_2_enable      	- Entrada, Habilitación para las salidas del PWM 2.
// @port      pwm_1_active_led  	- Salida,  Señal para un LED que indica si el PWM 1 está activo.
// @port      pwm_2_active_led  	- Salida,  Señal para un LED que indica si el PWM 2 está activo.
// @port      pwm_1_low     		- Salida,  Señal para el pin físico de la llave inferior del convertidor 1.
// @port      pwm_1_high    		- Salida,  Señal para el pin físico de la llave superior del convertidor 1.
// @port      pwm_2_low     		- Salida,  Señal para el pin físico de la llave inferior del convertidor 2.
// @port      pwm_2_high    		- Salida,  Señal para el pin físico de la llave superior del convertidor 2.
//======================================================================

`timescale 1ns / 1ps

module pwm_subsystem (
    // --- Entradas ---
    input        duty_clk,
    input        reset_n,
    input        pwm_clk,
    input [11:0] duty_cycle_1,
    input [11:0] duty_cycle_2,
    input        pwm_1_enable,
    input        pwm_2_enable,

    // --- Salidas ---
    output pwm_1_active_led,
    output pwm_2_active_led,
    output pwm_1_low,
    output pwm_1_high,
    output pwm_2_low,
    output pwm_2_high
);

  //----------- Wires Internos para las señales PWM generadas -----------
  wire pwm1A, pwm1B;  // Salidas del generador PWM 1
  wire pwm2A, pwm2B;  // Salidas del generador PWM 2

  // reset_n is generated at 50 MHz. Only these two reset synchronizer FFs
  // may see its asynchronous release; all PWM state receives local release.
  (* async_reg = "true" *) reg reset_meta = 0, reset_sync = 0;
  always @(posedge pwm_clk or negedge reset_n) begin
    if (!reset_n) begin
      reset_meta <= 0;
      reset_sync <= 0;
    end else begin
      reset_meta <= 1;
      reset_sync <= reset_meta;
    end
  end

  // Bundled transfer from loop_clk to pwm_clk. The inputs are the registered
  // control_subsystem outputs: they change on duty_clk and hold for 4 us.
  // A toggle from that same edge crosses two FFs before the pair is captured.
  // Capture takes at most three 81.94 MHz clocks (<37 ns), well inside the
  // 4 us hold interval. Do not use this interface with a slower destination
  // clock or combinational duty inputs. SDC bounds the data path to 12 ns.
  // Both clocks run even while PWM is disabled. No per-bit bus synchronizers.
  reg duty_request = 0;
  reg req_seen = 0;
  (* async_reg = "true" *) reg req_meta = 0, req_sync = 0;
  reg [23:0] duty_received = 0;
  always @(posedge duty_clk) begin
    if (!reset_n) begin
      duty_request <= 0;
    end else begin
      duty_request <= ~duty_request;
    end
  end
  always @(posedge pwm_clk or negedge reset_sync) begin
    if (!reset_sync) begin
      req_meta <= 0;
      req_sync <= 0;
      duty_received <= 0;
      req_seen <= 0;
    end else begin
      req_meta <= duty_request;
      req_sync <= req_meta;
      if (req_sync != req_seen) begin
        duty_received <= {duty_cycle_2, duty_cycle_1};
        req_seen <= req_sync;
      end
    end
  end

  //--------------------------------------------------------------------
  // Instanciación de los Generadores PWM
  //--------------------------------------------------------------------

  pwm_generator PWM_1_INST (
      .pwm_clk(pwm_clk),
      .pwm_en(pwm_1_enable & reset_sync),
      .duty_cycle(duty_received[11:0]),
      .pwm_active(pwm_1_active_led),
      .pwm_low(pwm1A),
      .pwm_high(pwm1B)
  );

  pwm_generator PWM_2_INST (
      .pwm_clk(pwm_clk),
      .pwm_en(pwm_2_enable & reset_sync),
      .duty_cycle(duty_received[23:12]),
      .pwm_active(pwm_2_active_led),
      .pwm_low(pwm2A),
      .pwm_high(pwm2B)
  );

  //--------------------------------------------------------------------
  // Asignación de las señales PWM a los pines de salida
  //--------------------------------------------------------------------
  // Si el PWM está deshabilitado, la salida se fuerza a 0.

  // Convertidor 1
  assign pwm_1_high = (pwm_1_enable) ? pwm1B : 1'b0;  // High-side (1-D1)
  assign pwm_1_low  = (pwm_1_enable) ? pwm1A : 1'b0;  // Low-side (D1)

  // Convertidor 2
  assign pwm_2_high = (pwm_2_enable) ? pwm2B : 1'b0;  // High-side (1-D2)
  assign pwm_2_low  = (pwm_2_enable) ? pwm2A : 1'b0;  // Low-side (D2)

endmodule
