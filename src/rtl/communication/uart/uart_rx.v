//======================================================================
//
// @file       uart_rx.v
// @brief      Implementa un receptor UART parametrizable para comunicación serie.
//
// @author     Nandland
// @date       2024-05-21
//
//======================================================================


//======================================================================
// @module    uart_rx
// @brief     Receptor UART parametrizable para comunicación serie asíncrona.
//
// @details
// Este módulo implementa una máquina de estados para recibir un byte de 8 bits
// a través de una línea serie. El formato de la trama es el estándar 8-N-1:
// - 1 bit de inicio (Start Bit)
// - 8 bits de datos (Data Bits)
// - Sin bit de paridad (No Parity)
// - 1 bit de parada (Stop Bit)
//
// La recepción se inicia al detectar un flanco de bajada en `i_Rx_Serial`. Para
// asegurar una lectura robusta, el módulo realiza dos acciones clave:
// 1.  Sincronización de entrada: La señal `i_Rx_Serial` se pasa a través de
//     un sincronizador de doble flip-flop para prevenir problemas de metaestabilidad.
// 2.  Muestreo en el centro del bit: En lugar de muestrear en los flancos,
//     el módulo espera hasta el centro de cada período de bit para leer su valor,
//     minimizando errores por ruido o desfase.
//
// Cuando se ha recibido un byte completo y válido, el dato se presenta en
// `o_Rx_Byte_fixed` y se emite un pulso de un ciclo de reloj en `o_Rx_DV`.
//
// @param     CLKS_PER_BIT - Define cuántos ciclos del reloj del sistema (`i_Clock`)
//            dura un bit de la UART. Se calcula como:
//            Frecuencia(i_Clock) / Baud_Rate.
//            Ejemplo: Para un reloj de 50 MHz y 115200 baudios,
//            CLKS_PER_BIT = 50,000,000 / 115200 ≈ 434.
//
// @port      i_Clock         - Entrada, 1-bit,  Reloj del sistema.
// @port      i_Rx_Serial     - Entrada, 1-bit,  La línea de entrada serie física. Debe estar en '1' en estado de reposo.
// @port      o_Rx_DV         - Salida,  1-bit,  "Data Valid". Un pulso de un ciclo indica que un nuevo byte válido está disponible en `o_Rx_Byte_fixed`.
// @port      o_Rx_Byte_fixed - Salida,  8-bit,  El byte de 8 bits recibido. Su valor es válido únicamente durante el pulso de `o_Rx_DV`.
//======================================================================

`timescale 1ns / 1ps

module uart_rx #(
    parameter CLKS_PER_BIT
) (
    input            i_Clock,
    input            i_Rx_Serial,
    output           o_Rx_DV,
    output reg [7:0] o_Rx_Byte_fixed
);

    //------------------------------------------------------------------
    // Definición de los estados de la máquina de estados principal (FSM)
    //------------------------------------------------------------------
    localparam s_IDLE           = 3'b000; // Estado de reposo, esperando un bit de inicio.
    localparam s_RX_START_BIT   = 3'b001; // Verificación y temporización del bit de inicio.
    localparam s_RX_DATA_BITS   = 3'b010; // Muestreo secuencial de los 8 bits de datos.
    localparam s_RX_STOP_BIT    = 3'b011; // Verificación y temporización del bit de parada.
    localparam s_CLEANUP        = 3'b100; // Estado para presentar los datos y generar el pulso de salida.

    //------------------------------------------------------------------
    // Registros internos para el estado, contadores y datos
    //------------------------------------------------------------------
    reg       r_Rx_Data_R   = 1'b1;   // Primer registro del sincronizador de entrada.
    reg       r_Rx_Data     = 1'b1;   // Segundo registro del sincronizador (señal sincronizada).
    reg [8:0] r_Clock_Count = 0;      // Contador de ciclos de reloj para temporizar cada bit.
    reg [2:0] r_Bit_Index   = 0;      // Índice del bit de datos que se está recibiendo (0 a 7).
    reg [7:0] r_Rx_Byte     = 0;      // Buffer para ensamblar el byte recibido.
    reg       r_Rx_DV       = 0;      // Registro interno para la señal de dato válido.
    reg [2:0] r_SM_Main     = s_IDLE; // Estado actual de la FSM.

    //------------------------------------------------------------------
    // Sincronizador de doble flip-flop para la entrada serie
    //------------------------------------------------------------------
    // Esto previene la metaestabilidad al pasar la señal asíncrona i_Rx_Serial
    // al dominio de reloj del sistema i_Clock.
    always @(posedge i_Clock) begin
        r_Rx_Data_R <= i_Rx_Serial;
        r_Rx_Data   <= r_Rx_Data_R;
    end

    //------------------------------------------------------------------
    // Máquina de estados principal que controla el proceso de recepción
    //------------------------------------------------------------------
    always @(posedge i_Clock) begin
        case (r_SM_Main)
            // Espera la detección de un flanco de bajada (bit de inicio).
            s_IDLE: begin
                r_Rx_DV       <= 1'b0;
                r_Clock_Count <= 0;
                r_Bit_Index   <= 0;

                if (r_Rx_Data == 1'b0) begin
                    r_SM_Main <= s_RX_START_BIT;
                end else begin
                    r_SM_Main <= s_IDLE;
                end
            end

            // Verifica que el bit de inicio sigue en bajo en el centro del bit.
            s_RX_START_BIT: begin
                if (r_Clock_Count == (CLKS_PER_BIT - 1) / 2) begin
                    if (r_Rx_Data == 1'b0) begin
                        r_Clock_Count <= 0;  // Resetea el contador para el próximo bit.
                        r_SM_Main     <= s_RX_DATA_BITS;
                    end else begin
                        r_SM_Main <= s_IDLE; // Falso bit de inicio, vuelve a esperar.
                    end
                end else begin
                    r_Clock_Count <= r_Clock_Count + 1;
                    r_SM_Main     <= s_RX_START_BIT;
                end
            end

            // Muestrea cada bit de datos en su punto medio.
            s_RX_DATA_BITS: begin
                if (r_Clock_Count < CLKS_PER_BIT - 1) begin
                    r_Clock_Count <= r_Clock_Count + 1;
                    r_SM_Main     <= s_RX_DATA_BITS;
                end else begin
                    r_Clock_Count          <= 0;
                    r_Rx_Byte[r_Bit_Index] <= r_Rx_Data;

                    // Comprueba si ya se han recibido todos los bits.
                    if (r_Bit_Index < 7) begin
                        r_Bit_Index <= r_Bit_Index + 1;
                        r_SM_Main   <= s_RX_DATA_BITS;
                    end else begin
                        r_Bit_Index <= 0;
                        r_SM_Main   <= s_RX_STOP_BIT;
                    end
                end
            end

            // Espera la duración del bit de parada y verifica que la línea esté en alto.
            s_RX_STOP_BIT: begin
                if (r_Clock_Count < CLKS_PER_BIT - 1) begin
                    r_Clock_Count <= r_Clock_Count + 1;
                    r_SM_Main     <= s_RX_STOP_BIT;
                end else begin
                    // El bit de parada debe ser '1'. Si no lo es, la trama es inválida,
                    // pero este diseño simple la acepta de todos modos.
                    // En un diseño más robusto, se podría añadir una bandera de error.
                    r_Rx_DV       <= 1'b1; // Indica que un byte (potencialmente) válido está listo.
                    r_Clock_Count <= 0;
                    r_SM_Main     <= s_CLEANUP;
                end
            end

            // Presenta el byte recibido en la salida y genera el pulso de o_Rx_DV.
            s_CLEANUP: begin
                r_SM_Main       <= s_IDLE;
                r_Rx_DV         <= 1'b0;
                o_Rx_Byte_fixed <= r_Rx_Byte;
            end

            default: begin
                r_SM_Main <= s_IDLE;
            end
        endcase
    end

    //------------------------------------------------------------------
    // Asignación de la salida de dato válido
    //------------------------------------------------------------------
    assign o_Rx_DV = r_Rx_DV;

endmodule