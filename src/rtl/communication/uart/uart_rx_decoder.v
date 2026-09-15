//======================================================================
//
// @file       uart_rx_decoder.v
// @brief      Decodifica las tramas de comando recibidas por UART, mantiene el
//             banco de registros del control y arma el paquete de respuesta.
//
// @author     bengubkien
// @date       2026-08-26
//
// @note       Este módulo opera en dos dominios de reloj (`clk` y `clk_50`).
//             Se debe prestar especial atención al cruce de dominios de reloj
//             (CDC) de las señales que interactúan entre la FSM y la lógica
//             de actualización de referencias.
//
//======================================================================


//======================================================================
// @module    uart_rx_decoder
// @brief     Receptor de tramas de comando y banco de registros del control.
//
// @details
// Todo lo que la interfaz gráfica manda a la placa entra por acá, y entra
// siempre con la misma forma: una trama de nueve bytes, de longitud fija.
//
//     AA | OP | ADDR | V3 | V2 | V1 | V0 | CRC_LO | CRC_HI
//
//   - `AA` es el byte de sincronismo. Se eligió 0xAA (10101010) porque una
//     línea trabada no puede producirlo, y porque difiere del 0xFF de la
//     telemetría: en una captura del cable se sabe de qué dirección es cada
//     byte sin más contexto.
//   - `OP` vale 1 (escribir) o 2 (leer).
//   - `ADDR` elige el registro. Ver el mapa más abajo.
//   - `VALUE` son cuatro bytes big endian, como todo valor multibyte del
//     sistema. En una lectura se ignora, pero se transmite igual: la trama es
//     de largo fijo para que la FSM cuente hasta nueve y no tenga que
//     interpretar ningún campo de longitud.
//   - `CRC16` es CRC-16/MODBUS sobre los siete bytes anteriores, el
//     sincronismo incluido, y va con el byte menos significativo primero, que
//     es el orden de Modbus. Si no coincide se descarta la trama entera.
//
// Vector de prueba, para contrastar con la implementación del anfitrión:
//
//     AA 01 00 00 00 00 04  ->  CRC = 0x1811  ->  en el cable: 11 18
//
// El protocolo anterior no tenía nada de esto: despachaba según el valor
// numérico del primer byte, de modo que cualquier byte entre 0 y 15 que
// llegara a la línea RX era un comando. Un byte de telemetría acoplado a la
// entrada alcanzaba para cambiar el modo de transmisión o escribir una
// referencia sobre un convertidor energizado.
//
// Toda trama válida produce una respuesta, que este módulo arma completa —
// CRC propio incluido — y le entrega a klv_packer por resp_packet. Es un
// paquete KLV de clave 4, justo encima de las de telemetría:
//
//     FF | 4A | OP | STATUS | ADDR_H | ADDR_L | V3 V2 V1 V0 | CRC_LO CRC_HI
//
// STATUS dice qué pasó y el valor es el que quedó efectivamente en el
// registro, no el que se pidió. Escribir un valor y que la placa conteste con
// otro es información: significa que se enmascaró o se rechazó.
//
// Una trama con CRC malo no genera respuesta, porque su dirección tampoco es
// confiable: no se puede decir "falló la escritura al registro X" sin saber
// si X es realmente lo que se pidió. El anfitrión lo ve como silencio, que es
// lo que corresponde. Tampoco hay resincronización deslizante: tras un CRC
// fallido la FSM vuelve a IDLE y espera el próximo sincronismo. En el peor
// caso se pierde una trama más y el anfitrión reintenta.
//
// Mapa de registros:
//
//   0x00        palabra de configuración del control (8 bits útiles)
//   0x01        modo de transmisión (0 = detenido, 1-7 = los modos KLV)
//   0x10        i_sc_ref
//   0x11        i_bat_ref
//   0x12        v_sc_ref
//   0x13        v_bus_ref
//   0x20        lambda del convertidor 1 (supercapacitor)
//   0x21        alpha  del convertidor 1
//   0x22        lambda del convertidor 2 (batería)
//   0x23        alpha  del convertidor 2
//   0x24        lambda en uso del convertidor 1 (sólo lectura)
//   0x25        alpha  en uso del convertidor 1 (sólo lectura)
//   0x26        lambda en uso del convertidor 2 (sólo lectura)
//   0x27        alpha  en uso del convertidor 2 (sólo lectura)
//   0x28-0x2F   reservado: el resto de las ganancias del Super-Twisting
//   0x30-0x3F   reservado: ganancias de los PI
//   0x70        estado de la placa (sólo lectura)
//
// Registro 0x00 - palabra de configuración del control. Sus bits están
// alineados uno a uno con el bus control_config de control_subsystem, para
// que no haya que reordenarlos en ningún lado:
//   bit 0      selector PI/STC
//   bit 1      cascada del convertidor 1 (PI de tensión del bus)
//   bit 2      cascada del convertidor 2 (PI de tensión de los SC)
//   bit 3      prealimentación (feedforward)
//   bits 4-5   ley adaptiva por convertidor. Con el bit en uno la ley maneja
//              lambda y alpha de ese convertidor y los registros 0x20-0x23
//              dejan de tener efecto sobre él
//   bit 6      sin uso
//   bit 7      gain scheduling
//   bit 8      superficie cruzada del convertidor 1
//   bit 9      superficie cruzada del convertidor 2
//   bit 10     desacoplamiento difeomórfico
//   bits 11-15 libres
//
// El registro guarda dieciséis bits, no ocho. El campo de valor de la trama
// siempre fue de 32, así que ensancharlo no cambia nada en el cable; lo que
// evita es tener que hacerlo más adelante, con bitstreams de ocho bits ya en
// uso y una interfaz obligada a distinguirlos.
//
// Registros 0x20-0x23 - ganancias del Super-Twisting, en sfix32_En12, que es
// el formato que piden las entradas alpha y lambda de stc.v. Se numeran
// convertidor 1 primero, igual que los bits del registro 0x00.
//
// Antes eran parámetros de control_subsystem, o sea que cambiar un número
// costaba una compilación entera. Los dos modos del control necesitan juegos
// distintos — sin desacoplar, lambda del orden de 0.5; con desacoplamiento,
// los del trabajo publicado divididos por 2^W_SHIFT — así que con las
// ganancias fijas en el bitstream, el bit 10 del registro 0x00 no se podía
// usar en vivo: cualquiera de las dos posiciones corría con las ganancias de
// la otra.
//
// Los valores de arranque son los del barrido sin desacoplamiento, que es el
// modo en el que arranca la placa. Ver el bloque de comentarios de
// control_subsystem.v, que es donde están anotados los dos juegos y de dónde
// salió cada uno.
//
// Se rechaza una ganancia negativa con ST_RANGE. En el Super-Twisting las dos
// son positivas por construcción, y un signo cambiado no da un control peor
// sino uno que empuja para el lado contrario del deslizamiento. No hay tope
// superior: una ganancia enorme satura el ciclo de trabajo, que se ve enseguida
// y no rompe nada, y cualquier límite que se eligiera acá sería inventado.
//
// Cruzan al dominio del lazo con su propio bit de aviso, aparte del de las
// referencias, para que escribir una ganancia no vuelva a muestrear una
// referencia ni al revés.
//
// El 0x70 es además con lo que la interfaz saluda. No hay registro de
// identificación: había uno con un número de compilación puesto a mano, y se
// sacó porque nadie lo mantenía al día y un número viejo miente peor de lo que
// informa un registro que no existe. Lo que la interfaz necesita saber al
// conectarse no es qué versión hay del otro lado sino si hay algo que entienda
// estas tramas, y para eso alcanza con que una lectura conteste: significa que
// la placa reconoció el sincronismo, verificó el CRC y respondió a la
// dirección pedida, que ningún bitstream viejo hace por casualidad.
//
// Registros 0x24-0x27 - las ganancias que el control tiene efectivamente en
// uso, en el mismo formato y el mismo orden que las de 0x20-0x23.
//
// Son dos cosas distintas y por eso son dos bloques de direcciones. El 0x20 es
// lo que se pidió; el 0x24 es lo que está pasando. Con la ley adaptiva apagada
// coinciden. Con la ley encendida, ella maneja lambda y alpha y el 0x20 queda
// guardado sin efecto: la interfaz necesita el 0x24 para poder mostrar cómo
// evoluciona la ganancia, que es lo único de la ley que se puede observar
// desde afuera.
//
// Cruzan del dominio del lazo al de clk_50 con el mismo esquema de aviso que
// las referencias, pero al revés. El lazo copia las cuatro a un juego de
// registros de sombra cada 256 ciclos — un milisegundo, mucho más lento que
// cualquier lectura — e invierte un bit; ese bit pasa por dos flip-flops y su
// flanco dispara la copia del otro lado. La alternativa, sincronizar 128 bits
// a mano, deja leer una palabra partida entre dos valores.
//
// Registro 0x70 - estado de la placa. Es de sólo lectura y refleja cosas que
// la interfaz no puede saber de otra manera, porque no las decide ella:
//   bit 0      llave de habilitación del PWM del convertidor 1 (SW[0])
//   bit 1      llave de habilitación del PWM del convertidor 2 (SW[1])
//   bits 2-31  sin uso
//
// Existe por el enclavamiento de la interfaz. Cambiar de superficie de
// deslizamiento o entrar y salir del desacoplamiento con los convertidores
// conmutando hace saltar la acción de control, así que la interfaz bloquea
// esos cambios mientras haya una etapa habilitada. Para bloquearlos necesita
// ver las llaves, que son físicas y están en la placa.
//
// El enclavamiento es de la interfaz, no de la placa: acá no se rechaza
// ninguna escritura al 0x00 por el estado de las llaves. Es deliberado. La
// placa tiene que seguir siendo operable desde una terminal cualquiera, y un
// bloqueo en el firmware sería un camino más para dejarla trabada sin forma
// de destrabarla.
//
// Las llaves son entradas asíncronas — un dedo las mueve cuando quiere — así
// que se pasan por dos flip-flops antes de leerlas. No se filtra el rebote:
// se contesta lo que la llave dice en el instante de la lectura, y un rebote
// dura mucho menos que el tiempo entre dos lecturas de la interfaz.
//
// @port      clk             - Entrada,  1-bit, Reloj del lazo de control.
// @port      clk_50          - Entrada,  1-bit, Reloj principal, dominio de la FSM.
// @port      reset_n         - Entrada,  1-bit, Reset síncrono activo en bajo. Con las
//                                              comunicaciones siempre habilitadas queda
//                                              fijo en alto, y el estado de arranque lo
//                                              dan los valores iniciales de cada registro.
// @port      data_valid      - Entrada,  1-bit, Pulso de un ciclo desde uart_rx.
// @port      received_byte   - Entrada,  8-bit, Byte recibido. Válido el ciclo siguiente
//                                              al pulso de data_valid.
// @port      resp_ack        - Entrada,  1-bit, klv_packer tomó la respuesta (dominio clk).
// @port      pwm_enable      - Entrada,  2-bit, Llaves de habilitación del PWM, tal como
//                                              llegan del pin. Se sincronizan acá.
// @port      telem_run       - Salida ,  1-bit, Telemetría en marcha, registro 0x01.
// @port      telem_sel       - Salida , 13-bit, Máscara de señales, registro 0x02, dominio de clk.
// @port      telem_drops     - Entrada, 16-bit, Filas perdidas por el secuenciador, dominio del lazo.
// @port      resp_packet     - Salida , 96-bit, Paquete KLV de respuesta, completo.
// @port      resp_req        - Salida ,  1-bit, Hay una respuesta esperando (dominio clk_50).
// @port      control_config  - Salida , 16-bit, Registro 0x00, sincronizado al dominio de clk.
// @port      i_sc_ref        - Salida , 32-bit, Referencia de corriente del supercapacitor.
// @port      i_bat_ref       - Salida , 32-bit, Referencia de corriente de la batería.
// @port      v_sc_ref        - Salida , 32-bit, Referencia de tensión del supercapacitor.
// @port      v_bus_ref       - Salida , 32-bit, Referencia de tensión del bus (con rampa).
// @port      lambda_sc       - Salida , 32-bit, Registro 0x20, sfix32_En12.
// @port      alpha_sc        - Salida , 32-bit, Registro 0x21, sfix32_En12.
// @port      lambda_bat      - Salida , 32-bit, Registro 0x22, sfix32_En12.
// @port      alpha_bat       - Salida , 32-bit, Registro 0x23, sfix32_En12.
// @port      lambda_sc_live  - Entrada, 32-bit, Ganancia en uso, dominio del lazo.
// @port      alpha_sc_live   - Entrada, 32-bit, Idem.
// @port      lambda_bat_live - Entrada, 32-bit, Idem.
// @port      alpha_bat_live  - Entrada, 32-bit, Idem.
//======================================================================
`timescale 1ns / 1ps

module uart_rx_decoder #(
    // Ganancias con las que arranca la placa, sfix32_En12. Son las de la
    // superficie de corriente pura sin desacoplamiento, que es el modo de
    // encendido. Están acá y no como localparam porque los puertos las usan
    // como valor inicial, y un banco de pruebas puede querer arrancar con
    // otras.
    //
    // Las de antes, 0.1 y 100, venían de simulación contra la rama de la
    // batería a 24 V / 48 V. Estas salen de una medición sobre la placa: el
    // barrido de ganancias del 2026-09-15, cuatro pares dentro de una sola
    // captura de 30 s, con lo que la comparación es a igual bitstream, igual
    // punto de operación y segundos de diferencia. Ver
    // docs/stc-gain-sweep-2026-09-15.md.
    //
    // Lo que midió ese barrido es que la ondulación es lineal en alpha, y que
    // con alpha = 100 tres cuartas partes de ella las fabrica el propio
    // término integral: 0.2226 A de desviación sobre una referencia de 0.5 A,
    // contra 0.0112 A con alpha = 1. Alpha está en ciclo de trabajo por
    // segundo, y el punto de equilibrio se mueve unos 1e-3 por segundo
    // mientras el supercapacitor se descarga, así que 100 sobraba por cuatro
    // órdenes de magnitud.
    //
    // Lo único que alpha compra de verdad es el arranque: el integrador tiene
    // que trepar desde cero hasta el ciclo de trabajo de equilibrio, y tarda
    // d_eq/alpha segundos — 0.36/2 = 180 ms acá. Por debajo de 2 la
    // ondulación ya no baja (0.0245 A contra 0.0230 A en alpha = 0.5) y el
    // arranque se va a 700 ms, así que no hay motivo para seguir bajando.
    //
    // Lambda queda en 0.01 porque es donde termina la otra mitad: de 0.05 a
    // 0.02, con alpha fijo, la ondulación cayó 5.1 veces.
    parameter signed [31:0] GAIN_LAMBDA_RST = 32'h00000029,  //  0.01 (41/4096)
    parameter signed [31:0] GAIN_ALPHA_RST  = 32'h00002000   //  2.0  (8192/4096)
) (
    input  wire        clk                   ,
    input  wire        clk_50                ,
    input  wire        reset_n               ,
    input  wire        data_valid            ,
    input  wire [ 7:0] received_byte         ,
    input  wire        resp_ack              ,
    input  wire [ 1:0] pwm_enable            ,
    input  wire [31:0] lambda_sc_live        ,
    input  wire [31:0] alpha_sc_live         ,
    input  wire [31:0] lambda_bat_live       ,
    input  wire [31:0] alpha_bat_live        ,
    input  wire [15:0] telem_drops           ,
    output reg         telem_run      =  1'b0,
    output reg  [12:0] telem_sel      = 13'b0,
    output wire [95:0] resp_packet           ,
    output reg         resp_req       =  1'b0,
    output reg  [15:0] control_config = 16'b0,
    output reg  [31:0] i_sc_ref       = 32'b0,
    output reg  [31:0] i_bat_ref      = 32'b0,
    output reg  [31:0] v_sc_ref       = 32'b0,
    output reg  [31:0] v_bus_ref      = 32'b0,
    output reg  [31:0] lambda_sc      = GAIN_LAMBDA_RST,
    output reg  [31:0] alpha_sc       = GAIN_ALPHA_RST ,
    output reg  [31:0] lambda_bat     = GAIN_LAMBDA_RST,
    output reg  [31:0] alpha_bat      = GAIN_ALPHA_RST
);

  //------------------------------------------------------------------
  // Constantes del protocolo
  //------------------------------------------------------------------
  localparam [7:0] SYNC = 8'hAA;

  localparam [7:0] OP_WRITE = 8'h01;
  localparam [7:0] OP_READ  = 8'h02;

  localparam [7:0] ST_OK        = 8'h00;  // Aplicado tal cual se pidió
  localparam [7:0] ST_BAD_ADDR  = 8'h01;  // Registro inexistente
  localparam [7:0] ST_READ_ONLY = 8'h02;  // Escritura sobre un registro de sólo lectura
  localparam [7:0] ST_BAD_OP    = 8'h03;  // Operación desconocida
  localparam [7:0] ST_RANGE     = 8'h04;  // Valor fuera del rango del registro
  localparam [7:0] ST_BUSY      = 8'h05;  // El registro no se puede cambiar ahora

  localparam [7:0] REG_CONFIG    = 8'h00;
  localparam [7:0] REG_STREAM    = 8'h01;
  localparam [7:0] REG_TELEM_SEL = 8'h02;
  localparam [7:0] REG_TELEM_DIV = 8'h03;
  localparam [7:0] REG_TELEM_DRP = 8'h04;
  localparam [7:0] REG_I_SC_REF  = 8'h10;
  localparam [7:0] REG_I_BAT_REF = 8'h11;
  localparam [7:0] REG_V_SC_REF  = 8'h12;
  localparam [7:0] REG_V_BUS_REF = 8'h13;
  localparam [7:0] REG_LAMBDA_SC = 8'h20;
  localparam [7:0] REG_ALPHA_SC  = 8'h21;
  localparam [7:0] REG_LAMBDA_BT = 8'h22;
  localparam [7:0] REG_ALPHA_BT  = 8'h23;
  localparam [7:0] REG_LAM_SC_L  = 8'h24;
  localparam [7:0] REG_ALP_SC_L  = 8'h25;
  localparam [7:0] REG_LAM_BT_L  = 8'h26;
  localparam [7:0] REG_ALP_BT_L  = 8'h27;
  localparam [7:0] REG_STATUS    = 8'h70;

  //------------------------------------------------------------------
  // Estados de la FSM de recepción (dominio clk_50)
  //------------------------------------------------------------------
  // El receptor UART deja data_valid en alto un solo ciclo y actualiza
  // received_byte al final de ese ciclo, así que cada byte se toma en dos
  // estados: uno espera el pulso y el otro lee el dato cuando el pulso cae.
  localparam [3:0] S_IDLE      = 4'd0;  // Esperando el byte de sincronismo
  localparam [3:0] S_SYNC_TAKE = 4'd1;  // Leyendo el byte que podría ser el sincronismo
  localparam [3:0] S_BYTE_WAIT = 4'd2;  // Esperando el próximo byte de la trama
  localparam [3:0] S_BYTE_TAKE = 4'd3;  // Leyendo ese byte
  localparam [3:0] S_EXEC      = 4'd4;  // CRC verificado: aplicar y decidir el estado
  localparam [3:0] S_CRC_FEED  = 4'd5;  // Calculando el CRC de la respuesta
  localparam [3:0] S_CRC_DONE  = 4'd6;  // Un ciclo para que el CRC quede registrado
  localparam [3:0] S_RESP_WAIT = 4'd7;  // Esperando que el empaquetador la tome
  localparam [3:0] S_RESP_DROP = 4'd8;  // Esperando que baje el acuse

  // Índices de los ocho bytes que siguen al sincronismo.
  localparam [2:0] IDX_OP     = 3'd0;
  localparam [2:0] IDX_ADDR   = 3'd1;
  localparam [2:0] IDX_V3     = 3'd2;
  localparam [2:0] IDX_V0     = 3'd5;
  localparam [2:0] IDX_CRC_LO = 3'd6;
  localparam [2:0] IDX_CRC_HI = 3'd7;

  // Tiempo máximo de espera entre bytes de una trama.
  //
  // En el cable un byte tarda ~11 us a 921600 baudios, pero eso no acota el
  // hueco entre bytes: el anfitrión los entrega en transacciones USB separadas
  // y el adaptador serie retiene cada una entre 1 y 16 ms. Un timeout de 1 ms
  // abortaba toda carga legítima. 100 ms no lo alcanza ningún envío real y
  // sigue liberando la FSM enseguida ante una trama truncada.
  //
  // El mismo plazo vigila el acuse del empaquetador. Ahí sobra por varios
  // órdenes de magnitud — la respuesta se toma en menos de 300 us — pero
  // existe para que un empaquetador trabado no deje la recepción muerta.
  localparam [22:0] BYTE_TIMEOUT = 23'd5000000;  // 100 ms a 50 MHz

  //------------------------------------------------------------------
  // Registros de la FSM (dominio clk_50)
  //------------------------------------------------------------------
  // Con las comunicaciones siempre habilitadas la rama de reset ya no se
  // ejecuta en operación normal, así que cada registro necesita un valor
  // inicial explícito: es el que toma del bitstream al arrancar la FPGA.
  reg [ 3:0] state       =  4'd0;
  reg [ 2:0] byte_idx    =  3'd0;
  reg [ 7:0] frame_op    =  8'b0;
  reg [ 7:0] frame_addr  =  8'b0;
  reg [31:0] frame_value = 32'b0;
  reg [15:0] frame_crc   = 16'b0;  // El que vino en la trama
  reg [22:0] byte_timer  = 23'b0;

  reg [ 7:0] resp_status =  8'b0;
  reg [31:0] resp_value  = 32'b0;
  reg [ 3:0] resp_idx    =  4'd0;
  reg [15:0] resp_crc    = 16'b0;

  // Banco de registros, en el dominio de clk_50. Las referencias y la
  // configuración se copian al dominio de clk con los avisos de más abajo;
  // las lecturas se contestan desde acá, así que no cruzan nada.
  reg [31:0] cfg_flags = 32'b0;
  // Sombra de la máscara de telemetría. Cruza al dominio del lazo con su
  // propio aviso, como la configuración con el suyo: el secuenciador tiene que
  // ver los trece bits a la vez o armaría una fila con un plan y la mediría
  // con otro.
  reg [12:0] Telem_sel = 13'b0;
  // Sombra de la marcha, para contestar la lectura del 0x01 sin cruzar nada.
  // La salida hacia el lazo es su sincronización, más abajo.
  reg        Telem_run = 1'b0;
  reg [31:0] I_sc_ref  = 32'b0;
  reg [31:0] I_bat_ref = 32'b0;
  reg [31:0] V_sc_ref  = 32'b0;
  reg [31:0] V_bus_ref = 32'b0;

  // Sombras de las ganancias, en el dominio de clk_50. Cruzan al del lazo con
  // gain_toggle, igual que las referencias con el suyo.
  reg [31:0] Lambda_sc  = GAIN_LAMBDA_RST;
  reg [31:0] Alpha_sc   = GAIN_ALPHA_RST ;
  reg [31:0] Lambda_bat = GAIN_LAMBDA_RST;
  reg [31:0] Alpha_bat  = GAIN_ALPHA_RST ;

  //------------------------------------------------------------------
  // Ganancias en uso, del dominio del lazo al de clk_50
  //------------------------------------------------------------------
  // Mismo esquema de aviso que las referencias, en el sentido contrario. El
  // lazo copia las cuatro a la vez y recién entonces invierte el aviso, de
  // modo que cuando el otro lado detecta el flanco las cuatro palabras llevan
  // rato quietas. Un sincronizador de dos flip-flops por bit, sobre 128 bits
  // sin aviso, dejaría leer una palabra partida entre dos valores.
  //
  // Una copia por milisegundo alcanza de sobra: la lectura más rápida que
  // puede pedir la interfaz tarda unos cien microsegundos de ida y vuelta, y
  // lo que se está mirando es una ganancia que evoluciona en la escala de las
  // transiciones de carga.
  reg [ 7:0] mon_div    = 8'b0;
  reg        mon_toggle = 1'b0;
  reg [31:0] mon_lam_sc = 32'b0;
  reg [31:0] mon_alp_sc = 32'b0;
  reg [31:0] mon_lam_bt = 32'b0;
  reg [31:0] mon_alp_bt = 32'b0;
  // El contador de filas perdidas viaja con las ganancias, por el mismo aviso.
  // Se lee una vez al terminar una exportación, así que un milisegundo de
  // atraso no significa nada; lo que importa es que no se lea partido.
  reg [15:0] mon_drops  = 16'b0;

  always @(posedge clk) begin
    mon_div <= mon_div + 8'd1;
    if (mon_div == 8'd0) begin
      mon_lam_sc <= lambda_sc_live ;
      mon_alp_sc <= alpha_sc_live  ;
      mon_lam_bt <= lambda_bat_live;
      mon_alp_bt <= alpha_bat_live ;
      mon_drops  <= telem_drops    ;
      mon_toggle <= ~mon_toggle    ;
    end
  end

  reg        mon_tog_meta = 1'b0;
  reg        mon_tog_sync = 1'b0;
  reg        mon_tog_prev = 1'b0;
  reg [31:0] live_lam_sc  = 32'b0;
  reg [31:0] live_alp_sc  = 32'b0;
  reg [31:0] live_lam_bt  = 32'b0;
  reg [31:0] live_alp_bt  = 32'b0;
  reg [15:0] live_drops   = 16'b0;

  always @(posedge clk_50) begin
    mon_tog_meta <= mon_toggle  ;
    mon_tog_sync <= mon_tog_meta;
    mon_tog_prev <= mon_tog_sync;
    if (mon_tog_sync ^ mon_tog_prev) begin
      live_lam_sc <= mon_lam_sc;
      live_alp_sc <= mon_alp_sc;
      live_lam_bt <= mon_lam_bt;
      live_alp_bt <= mon_alp_bt;
      live_drops  <= mon_drops ;
    end
  end

  // La que corresponde a una dirección de ganancia en uso.
  function [31:0] live_of;
    input [7:0] addr;
    begin
      case (addr)
        REG_LAM_SC_L: live_of = live_lam_sc;
        REG_ALP_SC_L: live_of = live_alp_sc;
        REG_LAM_BT_L: live_of = live_lam_bt;
        default     : live_of = live_alp_bt;
      endcase
    end
  endfunction

  //------------------------------------------------------------------
  // Sincronización de las llaves del PWM (dominio clk_50)
  //------------------------------------------------------------------
  // Dos flip-flops contra la metaestabilidad. La palabra de estado se arma
  // combinacionalmente desde la segunda etapa, así que la lectura del 0x70 se
  // contesta con el valor del ciclo en que la FSM llega a S_EXEC.
  reg [1:0] pwm_enable_meta = 2'b0;
  reg [1:0] pwm_enable_sync = 2'b0;

  always @(posedge clk_50) begin
    pwm_enable_meta <= pwm_enable     ;
    pwm_enable_sync <= pwm_enable_meta;
  end

  wire [31:0] status_word = {30'b0, pwm_enable_sync};

  //------------------------------------------------------------------
  // Divisor de muestreo, para el registro 0x03
  //------------------------------------------------------------------
  // Segunda instancia del mismo módulo combinacional que usa el secuenciador,
  // acá alimentada con la sombra de este dominio. No se cruza el divisor de
  // vuelta: se recalcula, y dos instancias del mismo módulo no pueden
  // discrepar. Que discrepen sería que el anfitrión arme su eje temporal con
  // un período que la placa no está usando, y nada en los datos lo delataría.
  //
  // El sintetizador se queda sólo con la lógica de `div`; el resto del plan no
  // tiene carga en esta instancia.
  // Combinacional desde la máscara, y registrado antes de que lo vea el banco
  // de registros.
  //
  // Sin ese registro la cadena entera del planificador -- trece etapas -- caía
  // entre `Telem_sel` y `resp_value` dentro de un solo ciclo de clk_50, con el
  // multiplexor de lectura del banco encima, y era el camino crítico de todo
  // el diseño: terminó en -0.179 ns.
  //
  // Registrarlo no cuesta latencia útil. `Telem_sel` sólo cambia cuando el
  // anfitrión escribe el 0x02, y la lectura del 0x03 llega en una trama
  // aparte, unos 98 us más tarde: casi cinco mil ciclos de clk_50 para un
  // valor que ya está listo en el siguiente.
  wire [ 7:0] telem_div_c;
  reg  [ 7:0] telem_div = 8'd0;

  always @(posedge clk_50) telem_div <= telem_div_c;

  telemetry_planner PLANNER_RO_INST (
      .sel        (Telem_sel),
      .n_words    (         ),
      .n_chunks   (         ),
      .n_bytes    (         ),
      .chunk_first(         ),
      .chunk_words(         ),
      .word_pos   (         ),
      .wide       (         ),
      .div        (telem_div_c)
  );

  // La sombra que corresponde a una dirección de ganancia. Existe para que la
  // lectura y el rechazo por signo no repitan el mismo case dos veces.
  function [31:0] gain_of;
    input [7:0] addr;
    begin
      case (addr)
        REG_LAMBDA_SC: gain_of = Lambda_sc ;
        REG_ALPHA_SC : gain_of = Alpha_sc  ;
        REG_LAMBDA_BT: gain_of = Lambda_bat;
        default      : gain_of = Alpha_bat ;
      endcase
    end
  endfunction

  //------------------------------------------------------------------
  // Cálculo del CRC de recepción
  //------------------------------------------------------------------
  // Se alimenta con el sincronismo y con los seis bytes de OP..V0. Los dos
  // bytes de CRC que llegan al final no entran en el cálculo: son con lo que
  // se compara.
  wire        rx_crc_take;
  wire        rx_crc_init;
  wire [15:0] rx_crc     ;

  assign rx_crc_init = (state == S_SYNC_TAKE) && !data_valid && (received_byte == SYNC);
  assign rx_crc_take = rx_crc_init ||
                       ((state == S_BYTE_TAKE) && !data_valid && (byte_idx <= IDX_V0));

  crc16 RX_CRC_INST (
      .clk       (clk_50       ),
      .init      (rx_crc_init  ),
      .data_valid(rx_crc_take  ),
      .data_in   (received_byte),
      .crc       (rx_crc       )
  );

  //------------------------------------------------------------------
  // Cálculo del CRC de la respuesta
  //------------------------------------------------------------------
  // Los diez bytes del paquete que van antes del CRC, uno por ciclo. El
  // selector es combinacional sobre el índice, de modo que no hace falta
  // armar el paquete en un registro aparte: resp_packet lo concatena solo.
  reg  [ 7:0] resp_byte_c;
  wire        tx_crc_init;
  wire        tx_crc_take;
  wire [15:0] tx_crc     ;

  always @(*) begin
    case (resp_idx)
      4'd0   : resp_byte_c = 8'hFF            ;
      4'd1   : resp_byte_c = 8'h4A            ;  // clave 4, longitud 10
      4'd2   : resp_byte_c = frame_op         ;
      4'd3   : resp_byte_c = resp_status      ;
      4'd4   : resp_byte_c = 8'h00            ;  // ADDR_H
      4'd5   : resp_byte_c = frame_addr       ;  // ADDR_L
      4'd6   : resp_byte_c = resp_value[31:24];
      4'd7   : resp_byte_c = resp_value[23:16];
      4'd8   : resp_byte_c = resp_value[15: 8];
      default: resp_byte_c = resp_value[ 7: 0];
    endcase
  end

  assign tx_crc_init = (state == S_CRC_FEED) && (resp_idx == 4'd0);
  assign tx_crc_take = (state == S_CRC_FEED);

  crc16 TX_CRC_INST (
      .clk       (clk_50     ),
      .init      (tx_crc_init),
      .data_valid(tx_crc_take),
      .data_in   (resp_byte_c),
      .crc       (tx_crc     )
  );

  // El CRC viaja con el byte menos significativo primero, igual que en la
  // trama de comando y que en Modbus.
  assign resp_packet = {8'hFF, 8'h4A, frame_op, resp_status,
                        8'h00, frame_addr, resp_value,
                        resp_crc[7:0], resp_crc[15:8]};

  //------------------------------------------------------------------
  // Acuse del empaquetador, cruzado al dominio de clk_50
  //------------------------------------------------------------------
  reg ack_meta = 1'b0;
  reg ack_sync = 1'b0;

  always @(posedge clk_50) begin
    ack_meta <= resp_ack;
    ack_sync <= ack_meta;
  end

  //------------------------------------------------------------------
  // Avisos de cruce de dominio hacia clk
  //------------------------------------------------------------------
  // Antes las referencias se aplicaban con un flanco de KEY[0], y era la
  // demora humana entre el último byte y el pulsador lo que garantizaba que
  // los registros sombra estuvieran quietos al muestrearlos. Sin ese pulsador
  // hace falta el equivalente explícito: la FSM invierte un bit de aviso al
  // terminar de escribir, ese único bit cruza por dos flip-flops y el flanco
  // resultante es el que dispara la carga. Cuando el flanco se detecta, el
  // dato lleva al menos dos ciclos de clk (unos 8 us, ~400 ciclos de clk_50)
  // sin cambiar, así que no puede leerse mezclado.
  reg  ref_toggle   = 1'b0;
  reg  cfg_toggle   = 1'b0;
  reg  gain_toggle  = 1'b0;
  reg  ref_tog_meta = 1'b0;
  reg  ref_tog_sync = 1'b0;
  reg  ref_tog_prev = 1'b0;
  reg  cfg_tog_meta = 1'b0;
  reg  cfg_tog_sync = 1'b0;
  reg  cfg_tog_prev = 1'b0;
  reg  gan_tog_meta = 1'b0;
  reg  gan_tog_sync = 1'b0;
  reg  gan_tog_prev = 1'b0;
  reg  sel_toggle   = 1'b0;
  reg  sel_tog_meta = 1'b0;
  reg  sel_tog_sync = 1'b0;
  reg  sel_tog_prev = 1'b0;
  reg  run_meta     = 1'b0;
  wire pe                 ;  // Pulso de carga de referencias, un ciclo de clk

  // Lógica de rampa (dominio clk)
  reg [ 7:0] count      = 0                ;
  reg        change_ref = 1'b0             ;
  reg [31:0] step       = 0.001 * (2 ** 20);  // 200*0.000005

  //------------------------------------------------------------------
  // FSM de recepción (sincronizada con clk_50)
  //------------------------------------------------------------------
  always @(posedge clk_50) begin
    if (!reset_n) begin
      // Sin este reset la FSM no tendría forma de salir de un estado de
      // espera: una trama truncada la dejaría aguardando bytes que nunca
      // llegan. El timeout cubre el mismo caso en operación normal, donde
      // esta rama no se ejecuta nunca.
      state       <=  4'd0;
      byte_idx    <=  3'd0;
      byte_timer  <= 23'b0;
      resp_req    <=  1'b0;
      Telem_run   <=  1'b0;
      Telem_sel   <= 13'b0;
      cfg_flags   <= 32'b0;
      frame_op    <=  8'b0;
      frame_addr  <=  8'b0;
      frame_value <= 32'b0;
      frame_crc   <= 16'b0;
      resp_status <=  8'b0;
      resp_value  <= 32'b0;
      resp_idx    <=  4'd0;
      resp_crc    <= 16'b0;
    end else if ((state == S_BYTE_WAIT || state == S_RESP_WAIT ||
                  state == S_RESP_DROP) && byte_timer >= BYTE_TIMEOUT) begin
      // Trama truncada, o empaquetador que no acusa: se abandona y se vuelve
      // a esperar un sincronismo. Una trama a medias nunca se aplica, porque
      // aplicar es lo último que pasa y sólo con el CRC verificado.
      state      <=  4'd0;
      byte_idx   <=  3'd0;
      byte_timer <= 23'b0;
      resp_req   <=  1'b0;
    end else begin
      // El temporizador corre mientras se espera algo y se reinicia con cada
      // byte que llega.
      if (state == S_BYTE_WAIT || state == S_RESP_WAIT || state == S_RESP_DROP)
        byte_timer <= (data_valid) ? 23'b0 : byte_timer + 23'd1;
      else byte_timer <= 23'b0;

      case (state)
        //--------------------------------------------------------------
        S_IDLE: begin
          if (data_valid) state <= S_SYNC_TAKE;
        end

        // Un byte que no es el sincronismo se descarta sin más. Es el caso
        // normal si algo acopla ruido a la línea RX, y también el de los
        // bytes sobrantes de una trama que falló el CRC.
        S_SYNC_TAKE: begin
          if (!data_valid) begin
            if (received_byte == SYNC) begin
              byte_idx <= 3'd0       ;
              state    <= S_BYTE_WAIT;
            end else state <= S_IDLE;
          end
        end

        //--------------------------------------------------------------
        S_BYTE_WAIT: begin
          if (data_valid) state <= S_BYTE_TAKE;
        end

        S_BYTE_TAKE: begin
          if (!data_valid) begin
            case (byte_idx)
              IDX_OP    : frame_op        <= received_byte;
              IDX_ADDR  : frame_addr      <= received_byte;
              IDX_CRC_LO: frame_crc[ 7:0] <= received_byte;
              IDX_CRC_HI: frame_crc[15:8] <= received_byte;
              default   : frame_value[31 - 8*(byte_idx - IDX_V3)-:8] <= received_byte;
            endcase

            if (byte_idx == IDX_CRC_HI) state <= S_EXEC;
            else begin
              byte_idx <= byte_idx + 3'd1;
              state    <= S_BYTE_WAIT    ;
            end
          end
        end

        //--------------------------------------------------------------
        // Trama completa. frame_crc[15:8] se asignó en el mismo flanco que
        // llevó la FSM hasta acá, así que ya está disponible.
        S_EXEC: begin
          if (rx_crc != frame_crc) begin
            // CRC malo: no se aplica nada y no se contesta.
            state <= S_IDLE;
          end else begin
            resp_idx <= 4'd0      ;
            state    <= S_CRC_FEED;

            if (frame_op == OP_WRITE) begin
              case (frame_addr)
                REG_CONFIG: begin
                  // Sólo dieciséis bits son reales. Se guarda lo enmascarado y
                  // se contesta eso mismo, así el anfitrión ve qué quedó.
                  cfg_flags   <= {16'b0, frame_value[15:0]};
                  cfg_toggle  <= ~cfg_toggle               ;
                  resp_value  <= {16'b0, frame_value[15:0]};
                  resp_status <= ST_OK                     ;
                end
                REG_STREAM: begin
                  // Marcha o paro, y nada más. Los ocho modos de transmisión
                  // que había acá — una señal, un par, todas — desaparecieron
                  // con las claves KLV fijas: cualquiera de ellos es hoy una
                  // máscara escrita en el 0x02.
                  if (frame_value > 32'd1) begin
                    resp_value  <= {31'b0, Telem_run};
                    resp_status <= ST_RANGE          ;
                  end else begin
                    Telem_run   <= frame_value[0]         ;
                    resp_value  <= {31'b0, frame_value[0]};
                    resp_status <= ST_OK                  ;
                  end
                end
                REG_TELEM_SEL: begin
                  // Sólo trece bits existen. Se guarda lo enmascarado y se
                  // contesta eso, así una selección que no cabe vuelve
                  // visiblemente cambiada en vez de recortada en silencio.
                  //
                  // Con la telemetría en marcha no se toca: el secuenciador
                  // está armando filas con este plan, y cambiarlo a mitad de
                  // camino le daría al anfitrión una fila con un largo y otra
                  // con otro sin ninguna forma de notarlo. Hay que parar.
                  if (Telem_run) begin
                    resp_value  <= {19'b0, Telem_sel};
                    resp_status <= ST_BUSY           ;
                  end else begin
                    Telem_sel   <= frame_value[12:0]         ;
                    sel_toggle  <= ~sel_toggle               ;
                    resp_value  <= {19'b0, frame_value[12:0]};
                    resp_status <= ST_OK                     ;
                  end
                end
                REG_TELEM_DIV: begin
                  // El período de muestreo lo decide la placa a partir de la
                  // selección. Que lo fijara el anfitrión sería dejarle elegir
                  // un ritmo que no entra en el cable.
                  resp_value  <= {24'b0, telem_div};
                  resp_status <= ST_READ_ONLY      ;
                end
                REG_TELEM_DRP: begin
                  resp_value  <= {16'b0, live_drops};
                  resp_status <= ST_READ_ONLY       ;
                end
                REG_I_SC_REF: begin
                  I_sc_ref    <= frame_value;
                  ref_toggle  <= ~ref_toggle;
                  resp_value  <= frame_value;
                  resp_status <= ST_OK      ;
                end
                REG_I_BAT_REF: begin
                  I_bat_ref   <= frame_value;
                  ref_toggle  <= ~ref_toggle;
                  resp_value  <= frame_value;
                  resp_status <= ST_OK      ;
                end
                REG_V_SC_REF: begin
                  V_sc_ref    <= frame_value;
                  ref_toggle  <= ~ref_toggle;
                  resp_value  <= frame_value;
                  resp_status <= ST_OK      ;
                end
                REG_V_BUS_REF: begin
                  // Se contesta el objetivo, no el valor instantáneo de la
                  // rampa: es lo que quedó en el registro. La rampa es cosa
                  // del dominio de clk y cambia en cada ciclo del lazo.
                  V_bus_ref   <= frame_value;
                  ref_toggle  <= ~ref_toggle;
                  resp_value  <= frame_value;
                  resp_status <= ST_OK      ;
                end
                // Las cuatro ganancias comparten el mismo trato, así que se
                // resuelven con una sola rama: cuál se escribe lo decide el
                // bit bajo de la dirección, y el rechazo por signo es común.
                REG_LAMBDA_SC, REG_ALPHA_SC, REG_LAMBDA_BT, REG_ALPHA_BT: begin
                  if (frame_value[31]) begin
                    // Negativa: en el Super-Twisting las dos ganancias son
                    // positivas por construcción. Una con el signo cambiado no
                    // da un control peor, da uno que empuja para el lado
                    // contrario del deslizamiento.
                    resp_value  <= gain_of(frame_addr);
                    resp_status <= ST_RANGE           ;
                  end else begin
                    case (frame_addr)
                      REG_LAMBDA_SC: Lambda_sc  <= frame_value;
                      REG_ALPHA_SC : Alpha_sc   <= frame_value;
                      REG_LAMBDA_BT: Lambda_bat <= frame_value;
                      default      : Alpha_bat  <= frame_value;
                    endcase
                    gain_toggle <= ~gain_toggle;
                    resp_value  <= frame_value ;
                    resp_status <= ST_OK       ;
                  end
                end
                REG_LAM_SC_L, REG_ALP_SC_L, REG_LAM_BT_L, REG_ALP_BT_L: begin
                  // Lo que el control está usando no se escribe: se escribe el
                  // 0x20, o se enciende la ley adaptiva.
                  resp_value  <= live_of(frame_addr);
                  resp_status <= ST_READ_ONLY       ;
                end
                REG_STATUS: begin
                  resp_value  <= status_word ;
                  resp_status <= ST_READ_ONLY;
                end
                default: begin
                  resp_value  <= 32'b0      ;
                  resp_status <= ST_BAD_ADDR;
                end
              endcase
            end else if (frame_op == OP_READ) begin
              case (frame_addr)
                REG_CONFIG: begin
                  resp_value  <= cfg_flags;
                  resp_status <= ST_OK    ;
                end
                REG_STREAM: begin
                  resp_value  <= {31'b0, Telem_run};
                  resp_status <= ST_OK             ;
                end
                REG_TELEM_SEL: begin
                  resp_value  <= {19'b0, Telem_sel};
                  resp_status <= ST_OK             ;
                end
                REG_TELEM_DIV: begin
                  resp_value  <= {24'b0, telem_div};
                  resp_status <= ST_OK             ;
                end
                REG_TELEM_DRP: begin
                  resp_value  <= {16'b0, live_drops};
                  resp_status <= ST_OK              ;
                end
                REG_I_SC_REF: begin
                  resp_value  <= I_sc_ref;
                  resp_status <= ST_OK   ;
                end
                REG_I_BAT_REF: begin
                  resp_value  <= I_bat_ref;
                  resp_status <= ST_OK    ;
                end
                REG_V_SC_REF: begin
                  resp_value  <= V_sc_ref;
                  resp_status <= ST_OK   ;
                end
                REG_V_BUS_REF: begin
                  resp_value  <= V_bus_ref;
                  resp_status <= ST_OK    ;
                end
                REG_LAMBDA_SC, REG_ALPHA_SC, REG_LAMBDA_BT, REG_ALPHA_BT: begin
                  resp_value  <= gain_of(frame_addr);
                  resp_status <= ST_OK              ;
                end
                REG_LAM_SC_L, REG_ALP_SC_L, REG_LAM_BT_L, REG_ALP_BT_L: begin
                  resp_value  <= live_of(frame_addr);
                  resp_status <= ST_OK              ;
                end
                REG_STATUS: begin
                  resp_value  <= status_word;
                  resp_status <= ST_OK      ;
                end
                default: begin
                  resp_value  <= 32'b0      ;
                  resp_status <= ST_BAD_ADDR;
                end
              endcase
            end else begin
              resp_value  <= 32'b0    ;
              resp_status <= ST_BAD_OP;
            end
          end
        end

        //--------------------------------------------------------------
        // Diez bytes, uno por ciclo, hacia el acumulador de CRC.
        S_CRC_FEED: begin
          if (resp_idx == 4'd9) state <= S_CRC_DONE;
          else resp_idx <= resp_idx + 4'd1;
        end

        // El CRC queda registrado un ciclo después del último byte.
        S_CRC_DONE: begin
          resp_crc <= tx_crc     ;
          resp_req <= 1'b1       ;
          state    <= S_RESP_WAIT;
        end

        //--------------------------------------------------------------
        // Handshake de cuatro fases con el empaquetador. resp_packet queda
        // quieto durante toda la espera, así que el otro dominio lo muestrea
        // sin riesgo: lo único que cruza como flanco es resp_req.
        S_RESP_WAIT: begin
          if (ack_sync) begin
            resp_req <= 1'b0       ;
            state    <= S_RESP_DROP;
          end
        end

        S_RESP_DROP: begin
          if (!ack_sync) state <= S_IDLE;
        end

        default: state <= S_IDLE;
      endcase
    end
  end

  //------------------------------------------------------------------
  // Cruce de dominio y aplicación de lo recibido (sincronizado con clk)
  //------------------------------------------------------------------

  // El esquema supone que entre dos escrituras completas pasan al menos dos
  // ciclos de clk. Si dos avisos se invirtieran dentro del mismo ciclo el bit
  // volvería a su valor anterior y no habría flanco que detectar. Una trama
  // entera son nueve bytes, unos 98 us a 921600 baudios, más de veinte veces
  // el período de clk, así que no puede ocurrir por la UART.
  always @(posedge clk) begin
    ref_tog_meta <= ref_toggle  ;
    ref_tog_sync <= ref_tog_meta;
    ref_tog_prev <= ref_tog_sync;
    cfg_tog_meta <= cfg_toggle  ;
    cfg_tog_sync <= cfg_tog_meta;
    cfg_tog_prev <= cfg_tog_sync;
    gan_tog_meta <= gain_toggle ;
    gan_tog_sync <= gan_tog_meta;
    gan_tog_prev <= gan_tog_sync;
    sel_tog_meta <= sel_toggle  ;
    sel_tog_sync <= sel_tog_meta;
    sel_tog_prev <= sel_tog_sync;

    // La marcha es un bit solo, así que no puede leerse partida y no necesita
    // aviso: dos flip-flops alcanzan. Igual llega después que la máscara, que
    // es lo que importa — entre las dos escrituras hay una trama entera, unos
    // 98 us, y el aviso de la máscara tarda tres ciclos del lazo.
    if (~reset_n) begin
      run_meta  <= 1'b0;
      telem_run <= 1'b0;
    end else begin
      run_meta  <= Telem_run;
      telem_run <= run_meta ;
    end

    if (~reset_n) telem_sel <= 13'b0;
    else if (sel_tog_sync ^ sel_tog_prev) telem_sel <= Telem_sel;

    // Las ganancias se cargan de golpe en el flanco de su propio aviso. Las
    // cuatro juntas aunque se haya escrito una sola: las otras tres se copian
    // sobre sí mismas, que no es un cambio.
    if (~reset_n) begin
      lambda_sc  <= GAIN_LAMBDA_RST;
      alpha_sc   <= GAIN_ALPHA_RST ;
      lambda_bat <= GAIN_LAMBDA_RST;
      alpha_bat  <= GAIN_ALPHA_RST ;
    end else if (gan_tog_sync ^ gan_tog_prev) begin
      lambda_sc  <= Lambda_sc ;
      alpha_sc   <= Alpha_sc  ;
      lambda_bat <= Lambda_bat;
      alpha_bat  <= Alpha_bat ;
    end

    // La configuración se copia en el flanco de su propio aviso, de forma que
    // una escritura de referencia no la vuelve a muestrear ni al revés.
    //
    // El reset se atiende acá y no en el dominio de clk_50 porque este es el
    // registro que ve el control: si sólo se limpiara cfg_flags, la salida
    // seguiría entregando el valor viejo hasta la escritura siguiente.
    if (~reset_n) control_config <= 16'b0;
    else if (cfg_tog_sync ^ cfg_tog_prev) control_config <= cfg_flags[15:0];
  end

  // Un flanco en cualquier sentido del bit de aviso es una referencia nueva.
  assign pe = ref_tog_sync ^ ref_tog_prev;

  always @(posedge clk) begin
    if (~reset_n) begin
      i_sc_ref  <= 32'b0;
      i_bat_ref <= 32'b0;
      v_sc_ref  <= 32'b0;
      v_bus_ref <= 32'b0;
    end else if (pe) begin
      i_sc_ref   <= I_sc_ref ;
      i_bat_ref  <= I_bat_ref;
      v_sc_ref   <= V_sc_ref ;
      change_ref <= 1'b1     ;
      count      <= 8'b0     ;
    end else if (change_ref) begin
      // Rampa de la referencia del bus: se acerca al objetivo de a un paso por
      // ciclo del lazo en vez de saltar, para no pedirle al convertidor un
      // escalón de tensión. Quitar KEY[0] no la afectó; sigue siendo el
      // limitador de pendiente de esta referencia y de ninguna otra.
      if (v_bus_ref - V_bus_ref < step || V_bus_ref - v_bus_ref < step) begin
        v_bus_ref  <= V_bus_ref;
        change_ref <= 1'b0     ;
      end else if ((V_bus_ref - v_bus_ref > step) && (v_bus_ref < V_bus_ref)) begin
        v_bus_ref <= v_bus_ref + step;
        count     <= count     + 8'b1;
      end else if ((v_bus_ref - V_bus_ref > step) && (v_bus_ref > V_bus_ref)) begin
        v_bus_ref <= v_bus_ref - step;
        count     <= count     + 8'b1;
      end else begin
        change_ref <= 1'b0;
      end
    end
  end

endmodule
