/**
 * @file iir_filter.v
 * @brief First-order IIR low-pass filter (`y[n] = b0*x[n] + a1*y[n-1]`).
 * @ingroup processing
 *
 * Fixed-point first-order filter (fc = 1.5 kHz @ 250 kHz) with saturating
 * accumulation (`NB_*` / `NBF_*` parameters set widths and binary points):
 *
 * @verbatim
 *   ---> X ----------b0---------> (+) -----Z1-----> Y
 *                                  ^         |
 *                                  +---a1----+
 * @endverbatim
 *
 * @param clk              Sample clock (`loop_clk`, 250 kHz).
 * @param reset            Asynchronous, active high.
 * @param signal           Input sample, `sfix32_En20`.
 * @param filtered_signal  Filtered output, `sfix32_En20`.
 */

`timescale 1 ns / 1 ns

module iir_filter ( 
    input                clk,
    input                reset,
    input  signed [31:0] signal,
    output signed [31:0] filtered_signal
);

    //------------------------------------------------------------------
    // Fixed-point parameters
    //------------------------------------------------------------------
	 
    // Widths and binary point positions for signals and coefficients.
    localparam NB_INPUT   = 32; // input width
    localparam NBF_INPUT  = 20; // input fractional bits
    localparam NB_OUTPUT  = 32; // output width
    localparam NBF_OUTPUT = 20; // output fractional bits
    localparam NB_COEFF   = 32; // coefficient width
    localparam NBF_COEFF  = 30; // coefficient fractional bits

    // Derived parameters
    localparam NB_ADD     = NB_COEFF + NB_INPUT + 1; // internal adder width
    localparam NBF_ADD    = NBF_COEFF + NBF_INPUT;   // adder fractional bits
    localparam NBI_ADD    = NB_ADD - NBF_ADD;        // adder integer bits
    localparam NBI_OUTPUT = NB_OUTPUT - NBF_OUTPUT;  // output integer bits
    localparam NB_SAT     = NBI_ADD - NBI_OUTPUT;    // Guard bits for saturation detection.

    //------------------------------------------------------------------
    // Internal signals
    //------------------------------------------------------------------
	 
    reg  signed [31:0] z1_a;          // state register, the z^-1 delay, y[n-1]
    wire signed [31:0] z1_a_next;     // Next state register value.
    wire signed [63:0] b_out;         // Feedforward product, b0 * x[n].
    wire signed [64:0] a_out;         // Full sum before saturation.
    wire signed [31:0] a1;            // Feedback coefficient.
    wire signed [31:0] b0;            // Feedforward coefficient.

    //------------------------------------------------------------------
    // Filter coefficients
    //------------------------------------------------------------------
	 
    // Coefficients precomputed for a given cutoff frequency.
    // Formato: sfix32_En30 (Q2.30)
    assign b0 = 32'h0269A989; // 2*pi*1500*4e-6 = 0.0376991118 (fc=1500 Hz @ Ts=4us)
    assign a1 = 32'h3D965677; // 1 - b0 = 0.9623008882 (b0+a1 = 2^30 exacto)

    //------------------------------------------------------------------
    // Filter logic
    //------------------------------------------------------------------

    // Feedforward path: sfix64_En50 = sfix32_En20 * sfix32_En30
    assign b_out = signal * b0;

    // Add the feedback path: sfix65_En50 = (b0*x[n]) + (a1*y[n-1])
    assign a_out = b_out + filtered_signal * a1;

    // Saturation:
    // Check whether a_out overflowed.
    // - With no overflow it is truncated to the output format.
    // - Positive overflow (a_out[MSB] == 0) saturates to the maximum.
    // - Negative overflow (a_out[MSB] == 1) saturates to the minimum.
    assign z1_a_next = ( ~|a_out[NB_ADD-1 -: NB_SAT+1] || &a_out[NB_ADD-1 -: NB_SAT+1]) ? a_out[NB_ADD-(NBI_ADD-NBI_OUTPUT) - 1 -: NB_OUTPUT] :
                       (a_out[NB_ADD-1]) ? {{1'b1},{NB_OUTPUT-1{1'b0}}} : {{1'b0},{NB_OUTPUT-1{1'b1}}};

    // The filter output is the value held in the state register.
    assign filtered_signal = z1_a;

    // Filter state register, the z^-1 delay.
    always @(posedge clk or posedge reset) begin
        if (reset) begin
            z1_a <= 32'd0;
        end else begin
            z1_a <= z1_a_next;
        end
    end

endmodule
