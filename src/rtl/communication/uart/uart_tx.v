//======================================================================
//
// @file       uart_tx.v
// @brief      Implementa un transmisor UART parametrizable para comunicación serie.
//
// @author     Nandland
// @date       2024-05-21
//
//======================================================================


//======================================================================
// @module    uart_tx
// @brief     Transmisor UART parametrizable para comunicación serie asíncrona.
//
// @details
// Este módulo implementa una máquina de estados para transmitir un byte de 8 bits
// a través de una línea serie. El formato de la trama es el estándar 8-N-1:
// - 1 bit de inicio (Start Bit)
// - 8 bits de datos (Data Bits)
// - Sin bit de paridad (No Parity)
// - 1 bit de parada (Stop Bit)
//
// La transmisión se inicia con un pulso en `i_Tx_DV`. Mientras la transmisión
// está en curso, `o_Tx_Active` se mantiene en alto. Al finalizar, `o_Tx_Done`
// emite un pulso de un ciclo de reloj para indicar que el módulo está listo
// para enviar el siguiente byte.
//
// @param     CLKS_PER_BIT - Define cuántos ciclos del reloj del sistema (`i_Clock`)
//            dura un bit de la UART. Se calcula como:
//            Frecuencia(i_Clock) / Baud_Rate.
//            Ejemplo: Para un reloj de 50 MHz y 115200 baudios,
//            CLKS_PER_BIT = 50,000,000 / 115200 ≈ 434.
//
// @port      i_Clock     - Entrada, 1-bit,  Reloj del sistema.
// @port      i_Tx_DV     - Entrada, 1-bit,  "Data Valid". Un pulso de un ciclo en esta señal inicia la transmisión del byte presente en `i_Tx_Byte`.
// @port      i_Tx_Byte   - Entrada, 8-bit,  El byte de datos que se va a transmitir.
// @port      o_Tx_Active - Salida,  1-bit,  Indica que el transmisor está ocupado. Se mantiene en alto desde el inicio hasta el final de la transmisión.
// @port      o_Tx_Serial - Salida,  1-bit,  La línea de salida serie física. Se mantiene en '1' en estado de reposo (idle).
// @port      o_Tx_Done   - Salida,  1-bit,  "Transmission Done". Pulso de un ciclo que indica que el byte ha sido enviado completamente.
//======================================================================

`timescale 1ns / 1ps

module uart_tx #(
    parameter CLKS_PER_BIT
) (
    input            i_Clock,
    input            i_Tx_DV,
    input      [7:0] i_Tx_Byte,
    output           o_Tx_Active,
    output reg       o_Tx_Serial,
    output           o_Tx_Done
);

    //------------------------------------------------------------------
    // Definición de los estados de la máquina de estados principal (FSM)
    //------------------------------------------------------------------
    localparam s_IDLE           = 3'b000; // Estado de reposo, línea en alto, esperando datos.
    localparam s_TX_START_BIT   = 3'b001; // Transmisión del bit de inicio (Start).
    localparam s_TX_DATA_BITS   = 3'b010; // Transmisión secuencial de los 8 bits de datos.
    localparam s_TX_STOP_BIT    = 3'b011; // Transmisión del bit de parada (Stop).
    localparam s_CLEANUP        = 3'b100; // Estado de limpieza para generar el pulso o_Tx_Done.

    //------------------------------------------------------------------
    // Registros internos para el estado, contadores y datos
    //------------------------------------------------------------------
    reg [2:0] r_SM_Main     = s_IDLE; // Estado actual de la FSM.
    reg [8:0] r_Clock_Count = 0;      // Contador de ciclos de reloj para temporizar cada bit.
    reg [2:0] r_Bit_Index   = 0;      // Índice del bit de datos que se está transmitiendo (0 a 7).
    reg [7:0] r_Tx_Data     = 0;      // Buffer para almacenar el byte a transmitir.
    reg       r_Tx_Done     = 0;      // Registro interno para el pulso de finalización.
    reg       r_Tx_Active   = 0;      // Registro interno para la señal de ocupado.

    //------------------------------------------------------------------
    // Máquina de estados principal que controla el proceso de transmisión
    //------------------------------------------------------------------
    always @(posedge i_Clock) begin
        case (r_SM_Main)
            s_IDLE: begin
                o_Tx_Serial   <= 1'b1;  // La línea se mantiene en alto en estado de reposo.
                r_Tx_Done     <= 1'b0;
                r_Clock_Count <= 0;
                r_Bit_Index   <= 0;

                if (i_Tx_DV == 1'b1) begin
                    r_Tx_Active <= 1'b1;
                    r_Tx_Data   <= i_Tx_Byte;
                    r_SM_Main   <= s_TX_START_BIT;
                end else begin
                    r_SM_Main <= s_IDLE;
                end
            end

            // Envía el bit de inicio (Start Bit = 0).
            s_TX_START_BIT: begin
                o_Tx_Serial <= 1'b0;

                // Espera CLKS_PER_BIT ciclos para completar la duración del bit.
                if (r_Clock_Count < CLKS_PER_BIT - 1) begin
                    r_Clock_Count <= r_Clock_Count + 1;
                    r_SM_Main     <= s_TX_START_BIT;
                end else begin
                    r_Clock_Count <= 0;
                    r_SM_Main     <= s_TX_DATA_BITS;
                end
            end

            // Envía los 8 bits de datos, del LSB al MSB.
            s_TX_DATA_BITS: begin
                o_Tx_Serial <= r_Tx_Data[r_Bit_Index];

                if (r_Clock_Count < CLKS_PER_BIT - 1) begin
                    r_Clock_Count <= r_Clock_Count + 1;
                    r_SM_Main     <= s_TX_DATA_BITS;
                end else begin
                    r_Clock_Count <= 0;

                    // Comprueba si ya se han enviado todos los bits.
                    if (r_Bit_Index < 7) begin
                        r_Bit_Index <= r_Bit_Index + 1;
                        r_SM_Main   <= s_TX_DATA_BITS;
                    end else begin
                        r_Bit_Index <= 0;
                        r_SM_Main   <= s_TX_STOP_BIT;
                    end
                end
            end

            // Envía el bit de parada (Stop Bit = 1).
            s_TX_STOP_BIT: begin
                o_Tx_Serial <= 1'b1;

                if (r_Clock_Count < CLKS_PER_BIT - 1) begin
                    r_Clock_Count <= r_Clock_Count + 1;
                    r_SM_Main     <= s_TX_STOP_BIT;
                end else begin
                    r_Tx_Done     <= 1'b1;
                    r_Clock_Count <= 0;
                    r_SM_Main     <= s_CLEANUP;
                    r_Tx_Active   <= 1'b0;
                end
            end

            // Estado de un ciclo para asegurar que o_Tx_Done se mantenga por un pulso.
            s_CLEANUP: begin
                r_Tx_Done <= 1'b0; // El pulso de o_Tx_Done dura solo un ciclo.
                r_SM_Main <= s_IDLE;
            end

            default: begin
                r_SM_Main <= s_IDLE;
            end
        endcase
    end

    //------------------------------------------------------------------
    // Asignación de las salidas
    //------------------------------------------------------------------
    assign o_Tx_Active = r_Tx_Active;
    assign o_Tx_Done   = r_Tx_Done;

endmodule