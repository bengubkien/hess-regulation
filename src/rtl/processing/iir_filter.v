//======================================================================
//
// @file       filter.v
// @brief      Implementa un filtro digital IIR de primer orden, genérico
//             y parametrizable.
//
// @author     
// @date       2024-05-21
//
// @note       Este módulo utiliza aritmética de punto fijo para una implementación
//             eficiente en hardware. Incluye lógica de saturación para prevenir
//             desbordamientos (overflow).
//
//======================================================================


//======================================================================
// @module    iir_filter
// @brief     Implementa un filtro digital IIR de primer orden.
//
// @details
// Este módulo realiza un filtrado paso bajo de una señal de entrada. La ecuación
// en diferencias que implementa es:
//
//   y[n] = b0 * x[n] + a1 * y[n-1]
//
// Donde:
// - y[n] es la salida actual (`o_filter`)
// - x[n] es la entrada actual (`i_filter`)
// - y[n-1] es la salida anterior (almacenada en el registro `z1_a`)
// - b0 y a1 son los coeficientes del filtro.
//
// La estructura del filtro es la siguiente:
//
//      --->  X ----------b0----------> + -----Z1------> Y
//                                      ^          |
//                                      |          |
//                                      |          |
//                                      └----a1----┘
//
// Todas las operaciones se realizan en aritmética de punto fijo. Los parámetros
// `NB_*` y `NBF_*` definen los anchos de bits y las posiciones del punto
// fraccionario. El módulo incluye lógica de saturación para evitar
// desbordamientos si el resultado de la suma excede el rango representable.
//
// @port      clk    		   - Entrada, 1-bit, Señal de reloj síncrona.
// @port      reset  		   - Entrada, 1-bit, Reset síncrono activo en alto.
// @port      signal    		- Entrada, 32-bit, Muestra de entrada en punto fijo (sfix32_En20).
// @port      filtered_signal	- Salida,  32-bit, Muestra de salida filtrada en punto fijo (sfix32_En20).
//======================================================================
`timescale 1 ns / 1 ns

module iir_filter ( 
    input                clk,
    input                reset,
    input  signed [31:0] signal,
    output signed [31:0] filtered_signal
);

    //------------------------------------------------------------------
    // Parámetros de punto fijo
    //------------------------------------------------------------------
	 
    // Definen la precisión de las señales y los coeficientes.
    localparam NB_INPUT   = 32; // Ancho de bits total de la entrada.
    localparam NBF_INPUT  = 20; // Bits fraccionarios de la entrada.
    localparam NB_OUTPUT  = 32; // Ancho de bits total de la salida.
    localparam NBF_OUTPUT = 20; // Bits fraccionarios de la salida.
    localparam NB_COEFF   = 32; // Ancho de bits total de los coeficientes.
    localparam NBF_COEFF  = 30; // Bits fraccionarios de los coeficientes.

    // Parámetros derivados para cálculos internos
    localparam NB_ADD     = NB_COEFF + NB_INPUT + 1; // Ancho de bits del sumador interno.
    localparam NBF_ADD    = NBF_COEFF + NBF_INPUT;   // Bits fraccionarios del sumador.
    localparam NBI_ADD    = NB_ADD - NBF_ADD;        // Bits enteros del sumador.
    localparam NBI_OUTPUT = NB_OUTPUT - NBF_OUTPUT;  // Bits enteros de la salida.
    localparam NB_SAT     = NBI_ADD - NBI_OUTPUT;    // Bits de guarda para detectar saturación.

    //------------------------------------------------------------------
    // Señales internas
    //------------------------------------------------------------------
	 
    reg  signed [31:0] z1_a;          // Registro de estado (implementa el retardo z^-1, y[n-1]).
    wire signed [31:0] z1_a_next;     // Próximo valor del registro de estado.
    wire signed [63:0] b_out;         // Resultado de la multiplicación feed-forward (b0 * x[n]).
    wire signed [64:0] a_out;         // Resultado de la suma completa antes de la saturación.
    wire signed [31:0] a1;            // Coeficiente de realimentación (feedback).
    wire signed [31:0] b0;            // Coeficiente de prealimentación (feed-forward).

    //------------------------------------------------------------------
    // Coeficientes del filtro
    //------------------------------------------------------------------
	 
    // Coeficientes precalculados para una frecuencia de corte específica.
    // Formato: sfix32_En30 (Q2.30)
    assign b0 = 32'h0269A989; // 2*pi*1500*4e-6 = 0.0376991118 (fc=1500 Hz @ Ts=4us)
    assign a1 = 32'h3D965677; // 1 - b0 = 0.9623008882 (b0+a1 = 2^30 exacto)

    //------------------------------------------------------------------
    // Lógica del filtro
    //------------------------------------------------------------------

    // Multiplicación de la ruta feed-forward: sfix64_En50 = sfix32_En20 * sfix32_En30
    assign b_out = signal * b0;

    // Suma con la ruta de feedback: sfix65_En50 = (b0*x[n]) + (a1*y[n-1])
    assign a_out = b_out + filtered_signal * a1;

    // Lógica de Saturación:
    // Comprueba si el resultado 'a_out' se ha desbordado.
    // - Si no hay desbordamiento (~|a_out[...] || &a_out[...]), se trunca al formato de salida.
    // - Si hay desbordamiento positivo (a_out[MSB] == 0), se satura al valor máximo positivo.
    // - Si hay desbordamiento negativo (a_out[MSB] == 1), se satura al valor mínimo negativo.
    assign z1_a_next = ( ~|a_out[NB_ADD-1 -: NB_SAT+1] || &a_out[NB_ADD-1 -: NB_SAT+1]) ? a_out[NB_ADD-(NBI_ADD-NBI_OUTPUT) - 1 -: NB_OUTPUT] :
                       (a_out[NB_ADD-1]) ? {{1'b1},{NB_OUTPUT-1{1'b0}}} : {{1'b0},{NB_OUTPUT-1{1'b1}}};

    // La salida del filtro es el valor almacenado en el registro de estado.
    assign filtered_signal = z1_a;

    // Registro de estado del filtro (implementa el retardo z^-1).
    always @(posedge clk or posedge reset) begin
        if (reset) begin
            z1_a <= 32'd0;
        end else begin
            z1_a <= z1_a_next;
        end
    end

endmodule