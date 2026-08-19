//======================================================================
//
// @file       adc_scaler.v
// @brief      Convierte una cuenta cruda del ADC en unidades de ingeniería
//             mediante una calibración afín (ganancia y desplazamiento).
//
// @author     bengubkien
// @date       2026-08-18
//
// @note       Reemplaza a los cinco escaladores por señal (scaler_sc_current,
//             scaler_load_voltage, scaler_bat_current, scaler_sc_voltage y
//             scaler_bat_voltage), que implementaban la misma operación con
//             dos estructuras distintas heredadas de HDL Coder.
//
//======================================================================

//======================================================================
// @module    adc_scaler
// @brief     Escalador afín de una señal del ADC.
//
// @details
// Aplica la recta de calibración:
//
//   scaled = GAIN * adc_raw + OFFSET
//
// GAIN está expresada en unidades de ingeniería por cuenta del ADC y OFFSET
// en unidades de ingeniería, ambas en formato de punto fijo sfix32_En20. Es
// decir, GAIN/2^20 son voltios (o amperios) por cuenta y OFFSET/2^20 es el
// valor que corresponde a la cuenta cero.
//
// Los escaladores anteriores llevaban la ganancia en un factor entero más un
// desplazamiento a izquierda fijo. Aquí ese desplazamiento está incorporado a
// GAIN, lo que unifica ambas variantes y multiplica la resolución de ajuste
// por el factor de desplazamiento que se usara antes.
//
// La ganancia es con signo: los canales de corriente tienen pendiente
// negativa porque el sensor está invertido.
//
// @param     GAIN     - Pendiente de la recta de calibración (sfix32_En20).
// @param     OFFSET   - Ordenada al origen de la recta (sfix32_En20).
//
// @port      adc_raw  - Entrada, 12-bit, cuenta cruda del ADC (ufix12).
// @port      scaled   - Salida,  32-bit, magnitud física (sfix32_En20).
//======================================================================
`timescale 1 ns / 1 ns

module adc_scaler #(
    parameter signed [31:0] GAIN   = 32'sd0,
    parameter signed [31:0] OFFSET = 32'sd0
) (
    input  wire        [11:0] adc_raw,
    output wire signed [31:0] scaled
);

  // La cuenta del ADC es siempre positiva; se extiende a 13 bits con signo
  // para que el producto con una ganancia negativa se resuelva con signo.
  wire signed [12:0] raw_signed;
  wire signed [44:0] product;

  assign raw_signed = {1'b0, adc_raw};
  assign product    = GAIN * raw_signed;

  // El producto se trunca a 32 bits antes de sumar el desplazamiento, igual
  // que hacían los escaladores originales.
  assign scaled     = $signed(product[31:0]) + OFFSET;

endmodule
