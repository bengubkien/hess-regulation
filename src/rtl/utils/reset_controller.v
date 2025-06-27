//======================================================================
// @module    reset_controller
// @brief     Genera un pulso de reset de sistema sencillo, activo en bajo.
//
// @details
// Este módulo implementa un detector de flanco de subida síncrono para
// generar un pulso de reset con un ancho de un ciclo de reloj. Toma una
// señal de entrada manual y convierte su flanco de subida en un reset
// activo en bajo.
//
// @warning   Este módulo NO incluye lógica de antirrebote (debouncing).
//            Está diseñado para usarse con una señal de entrada limpia y
//            sin glitches. Si se utiliza con un pulsador físico, puede
//            generar múltiples pulsos de reset no deseados debido al
//            rebote mecánico.
//
// @port      clk           	 - Input,  1-bit, Reloj del sistema.
// @port      manual_reset		 - Input,  1-bit, Señal de entrada de reset en crudo (ej. desde un pulsador).
// @port      reset_n_out      - Output, 1-bit, Salida de pulso de reset activo en bajo.
//======================================================================

module reset_controller (
    input  wire clk,
    input  wire manual_reset,
    output wire reset_n
);

    // Registro interno para almacenar el estado anterior de la entrada
    reg sig_dly;

    // Señal (wire) para representar el pulso activo en alto de un ciclo
    wire pulse_edge;

    // Muestrea síncronamente la entrada para detectar un flanco
    always @(posedge clk) begin
        sig_dly <= manual_reset;
    end

    // El flanco de subida se detecta cuando la entrada actual está en alto Y la
    // entrada anterior (retrasada) estaba en bajo.
    assign pulse_edge = manual_reset & ~sig_dly;

    // La salida final es la versión activa en bajo del pulso.
    // Estará en bajo durante un ciclo de reloj cuando se detecte un flanco.
    assign reset_n = ~pulse_edge;

endmodule