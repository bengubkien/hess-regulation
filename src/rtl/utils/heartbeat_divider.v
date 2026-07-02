//======================================================================
//
// @file       heartbeat_divider.v
// @brief      Divisor de reloj simple usado como indicador visual ("heartbeat")
//             de que un dominio de reloj sigue activo.
//
// @author
// @date
//
//======================================================================


//======================================================================
// @module    heartbeat_divider
// @brief     Genera una señal que togglea a baja frecuencia a partir de clk_in.
//
// @details
// Cuenta flancos de `clk_in` y alterna `heartbeat` cada vez que el contador
// alcanza 125000 ciclos. Con un `clk_in` de 5 kHz (loop_clk del sistema,
// periodo de 5 us), esto produce un toggle cada 25 s (0.5 Hz), útil como
// indicador de vida del lazo de control en un LED.
//
// @port      clk_in    - Entrada, 1-bit, Reloj de entrada a dividir.
// @port      heartbeat - Salida,  1-bit, Señal que togglea a baja frecuencia.
//======================================================================

module heartbeat_divider (
    input      clk_in,
    output reg heartbeat = 1'b1
);

  localparam TOGGLE_COUNT = 125000;

  reg [17:0] counter = 18'd0;

  always @(posedge clk_in) begin
    if (counter == TOGGLE_COUNT - 1) begin
      counter   <= 18'd0;
      heartbeat <= ~heartbeat;
    end else begin
      counter <= counter + 18'd1;
    end
  end

endmodule
