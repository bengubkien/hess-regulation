//======================================================================
//
// @file       abs_sign_extractor.v
// @brief      Escala una señal de punto fijo, y extrae su valor absoluto
//             y su signo para visualización.
//
// @author     
// @date       2024-05-21
//
// @note       Este módulo es síncrono debido a la lógica de selección de ganancia.
//
//======================================================================


//======================================================================
// @module    abs_sign_extractor
// @brief     Formateador de datos que escala, obtiene valor absoluto y signo.
//
// @details
// Este módulo realiza tres operaciones principales sobre una señal de entrada
// de punto fijo (`data_signed`) para prepararla para su visualización:
//
// 1.  Escalado condicional: Primero, la señal de entrada se multiplica por
//     una ganancia. Esta ganancia no es fija; se selecciona dinámicamente
//     en cada ciclo de reloj. Si la entrada es mayor o igual a un umbral
//     (100.0 en formato sfix32_En16), se usa una ganancia pequeña (10). De lo
//     contrario, se usa una ganancia mayor (100). Este mecanismo funciona como
//     un "auto-rango" para asegurar que el valor se pueda visualizar
//     correctamente.
//
// 2.  Cálculo del valor absoluto: Después del escalado, se calcula el valor
//     absoluto del resultado. La parte entera de este valor absoluto (los 16
//     bits superiores) se dirige a la salida `data_abs`.
//
// 3.  Extracción del signo: Se determina el signo de la señal escalada.
//     La salida `data_sign` es '1' si el valor es positivo o cero, y '0' si es
//     negativo.
//
// El módulo tiene un componente síncrono (la selección de ganancia) y
// componentes combinacionales (el resto de las operaciones).
//
// @port      clk         - Entrada, 1-bit,  Reloj del sistema para la lógica de selección de ganancia.
// @port      data_signed   - Entrada, 32-bit, Señal de entrada con signo en formato de punto fijo (sfix32_En16).
// @port      data_abs     - Salida,  16-bit, Parte entera del valor absoluto de la señal escalada (formato uint16).
// @port      data_sign    - Salida,  1-bit,  Signo de la señal escalada (1 para >= 0, 0 para < 0).
//======================================================================

`timescale 1 ns / 1 ns

module abs_sign_extractor (
    clk,
    data_signed,
    data_abs,
    data_sign
);

  // Puertos de entrada 
  input clk;
  input signed [31:0] data_signed;

  // Puertos de salida
  output [15:0] data_abs;
  output data_sign;

  // Señales y registros internos
  // Lógica de escalado
  reg  signed [15:0] disp_gain  = 16'sb0000_0000_0000_0000; // Ganancia de visualización seleccionada.
  wire signed [47:0] scale_out_temp;  // Resultado de la multiplicación (ganancia * entrada).
  wire signed [31:0] scale_out;  // Resultado escalado, truncado a 32 bits.

  // Lógica de valor absoluto
  wire signed [32:0] Abs_y;  // Valor absoluto de la señal escalada.
  wire [15:0] data_abs1;  // Parte entera del valor absoluto.

  // Lógica de signo
  wire signed [31:0] data_sign1;  // Resultado de la función sign (-1, 0, o 1).
  wire Compare_To_Zero_out1;  // Comparación final para obtener un booleano.

  // Lógica del módulo

  // 1. Selección de Ganancia Síncrona (Auto-rango)
  // Selecciona una ganancia para escalar la señal y mejorar la visualización.
  always @(posedge clk) begin
    // Umbral = 100.0 en formato sfix32_En16
    if (data_signed >= 32'sb0000_0000_0110_0100_0000_0000_0000_0000) begin
      disp_gain <= 16'd10;  // Ganancia pequeña para valores grandes
    end else begin
      disp_gain <= 16'd100;  // Ganancia grande para valores pequeños
    end
  end

  // 2. Aplicar la ganancia seleccionada
  assign scale_out_temp = disp_gain * data_signed;
  // Trunca el resultado de la multiplicación a 32 bits.
  assign scale_out = scale_out_temp[31:0];

  // 3. Calcular el valor absoluto de la señal escalada
  assign Abs_y = (scale_out < 32'sb00000000000000000000000000000000  ?  - ({scale_out[31], scale_out}) : {scale_out[31], scale_out});
  // Extrae la parte entera (16 bits superiores) del resultado absoluto.  
  assign data_abs1 = Abs_y[31:16];
  assign data_abs = data_abs1;

  // 4. Extraer el Signo de la señal escalada
  // Implementa una función signum: devuelve 1 para >0, -1 para <0, 0 para 0.
  assign data_sign1 = (scale_out > 32'sb00000000000000000000000000000000 ? 32'sb00000000000000000000000000000001 :
              (scale_out < 32'sb00000000000000000000000000000000 ? 32'sb11111111111111111111111111111111 :
              32'sb00000000000000000000000000000000));

  // Convierte el resultado de signum a un booleano simple (1 si >= 0).
  assign Compare_To_Zero_out1 = data_sign1 >= 32'sb00000000000000000000000000000000;
  assign data_sign = Compare_To_Zero_out1;

endmodule
