//======================================================================
//
// @file       control_subsystem.v
// @brief      Subsistema de control que implementa los lazos de control en
//             cascada para los dos convertidores de potencia.
//
// @author     bengubkien
// @date       2025-06-27
//
//======================================================================


//======================================================================
// @module    control_subsystem
// @brief     Implementa el algoritmo de control para los convertidores.
//
// @details
// Este módulo es el núcleo del sistema de control. Recibe las señales
// medidas (ya filtradas) y las referencias de control, y calcula los ciclos
// de trabajo finales para los dos módulos PWM.
//
// TODO: Reescribir esto una vez modularizados los controladores.
//
// La arquitectura de control para cada convertidor es la siguiente:
// 1.  Lazo de control externo (tensión): Un controlador PI (con o sin
//     Gain Scheduling) calcula el error de tensión y genera una referencia
//     de corriente para el lazo interno.
// 2.  Lazo de control interno (corriente): Un controlador PI de corriente
//     fuerza a que la corriente del inductor siga la referencia generada por
//     el lazo de tensión. Su salida es la componente de feedback del ciclo
//     de trabajo.
// 3.  Prealimentación (feedforward): En paralelo, un bloque calcula la
//     componente de feedforward del ciclo de trabajo basándose en las tensiones
//     de entrada y salida, para mejorar la respuesta a transitorios.
// 4.  Cálculo del ciclo de trabajo: Finalmente, las componentes de feedback
//     y feedforward se suman para obtener el ciclo de trabajo definitivo.
//
// El módulo utiliza señales de los switches de la placa para habilitar o
// deshabilitar diferentes partes del control (ej. acción integral, feedforward, etc.).
//
// @port      clk          	  - Entrada, Reloj para la lógica síncrona del control.
// @port      reset_n    		  - Entrada, Reset principal del sistema.
// @port      control_config    - Entrada, Bus de 16 bits con la configuración del control. Ya no viene de los
//                                switches: lo escribe la interfaz gráfica por UART (registro 0x00 del
//                                decodificador). Los switches de la placa quedaron sólo para habilitar
//                                las salidas PWM.
//                                 control_config[0]: Selección de controlador (PI/STC).
//                                 control_config[1]: Cascada del convertidor 1 (PI de tensión del bus).
//                                                    En 0 el lazo de corriente toma la referencia externa.
//                                 control_config[2]: Cascada del convertidor 2 (PI de tensión de los SC).
//                                                    En 0 el lazo de corriente toma la referencia externa.
//                                 control_config[3]: Habilitación de feedforward.
//                                 control_config[4]: Ley adaptiva del convertidor 1 (supercapacitor).
//                                 control_config[5]: Ley adaptiva del convertidor 2 (batería).
//                                                    En 0 la ley queda en reset y las ganancias salen de
//                                                    los registros 0x20-0x23; en 1 la ley las maneja y
//                                                    arranca siempre desde lambda_0.
//                                 control_config[6]: Sin uso.
//                                 control_config[7]: Habilitación de gain-scheduling.
//                                 control_config[8]: Superficie cruzada del convertidor 1 (s_sc).
//                                                    En 0, corriente pura: s = i_sc - i_sc_ref.
//                                 control_config[9]: Superficie cruzada del convertidor 2 (s_bat).
//                                                    En 0, corriente pura: s = i_bat - i_bat_ref.
//                                 control_config[10]: Desacoplamiento difeomórfico.
//                                                    En 0 la salida del STC se usa como
//                                                    ciclo de trabajo directo.
//                                 control_config[15:11]: Libres.
//
// @port      pwm_enable       - Entrada, 2 bits, las llaves físicas del PWM (SW[1:0]), sin
//                                sincronizar. Bit 0 el convertidor 1 (d_1), bit 1 el
//                                convertidor 2 (d_2). Cada controlador se mantiene en reset
//                                mientras la llave de su convertidor esté abierta, de modo
//                                que ningún integrador acumule contra una etapa que no
//                                conmuta. Entra cruda y se sincroniza acá adentro.
//
// @portgroup Entradas de Señales Medidas
// @port      i_sc, i_bat, v_sc, v_bat, v_bus - Entradas de 32 bits con las señales filtradas.
//
// @portgroup Entradas de Referencias
// @port      i_sc_ref, i_bat_ref, v_sc_ref, v_bus_ref - Entradas de 32 bits con las referencias de control.
//
// @portgroup Salidas de Ciclo de Trabajo
// @port      d_1, d_2 - Salidas de 12 bits con los ciclos de trabajo finales para los PWMs.
//
// @portgroup Salidas de Visualización
// @port      isc_ref_display, ibat_ref_display - Salidas de 32 bits con la referencia de corriente
//            efectivamente utilizada por cada lazo interno (mux entre referencia externa y la
//            generada por el lazo de tensión), para mostrar en el display.
//======================================================================

`timescale 1ns / 1ps

//----------------------------------------------------------------------
// Ganancias del Super-Twisting, en sfix32_En12.
//
// Entran por los puertos lambda_* y alpha_*, que vienen de los registros
// 0x20-0x23 del decodificador. Antes eran parámetros de este módulo, o sea
// que cambiar un número costaba una compilación entera; ahora se escriben
// desde la interfaz y se pueden sintonizar sobre la mesa.
//
// Lo que sigue es de dónde salió cada juego, que es lo único que el registro
// no puede contar por sí solo.
//
// Los valores que traía el diseño (lambda 50 y 60, alpha 1000 y 1500) eran
// unas doscientas veces más grandes de lo que este control admite, y por
// eso saturaban el ciclo de trabajo de forma permanente. La cuenta es
// directa: el término proporcional es lambda*|s|^0.5 y la salida satura en
// +/-1.0, así que con errores de corriente del orden de 0.5 A hace falta
// lambda del orden de la unidad, no de las decenas.
//
// Los de acá, lambda = 0.1 y alpha = 100, son de la superficie de corriente
// pura SIN desacoplamiento, y hay que leerlos junto con el arreglo del
// integrador de stc.v: hasta ese arreglo el término integral no integraba, así
// que alpha no hacía nada en ningún valor y el barrido de tb_stc_current, que
// lo movía como 20*lambda, estaba midiendo lambda sola. Los números que había
// anotados acá — lambda = 0.5 con alpha = 10, 0.19 A de error — son de esa
// época y no dicen nada sobre alpha.
//
// Con el integrador andando el reparto es otro y es el del algoritmo:
//
//   alpha  fija cuánto tarda z en llegar al ciclo de trabajo de equilibrio,
//          0.5/(alpha*Ts). Con 100 son 5 ms. Por debajo de 25 el lazo tarda
//          más que la ventana de cualquier ensayo y parece que no controla.
//   lambda es el término que aguanta el transitorio, y también el que lleva
//          el ruido del ADC al ciclo de trabajo: el error en régimen sale
//          aproximadamente proporcional a lambda. Con 0.1 queda en un conteo
//          de ADC; con 0.5, en cinco.
//
// Contra el modelo de la rama de la batería (24 V a 48 V, 200 uH, el mismo de
// tb_stc_current) y con dos conteos de ruido: 76 us al 90 % de un salto de
// 2 A a 4 A, 10 mA de error medio, ningún extremo del PWM tocado, y sigue
// regulando cuando el bus se hunde a 40 V. Con lambda = 0 el lazo es
// inestable, que es la comprobación de que el término no está de adorno.
//
// CON desacoplamiento (control_config[10]) hacen falta OTROS valores: los
// del trabajo publicado divididos por 2^W_SHIFT de decoupling.v.
//
//   canal 1, batería  = convertidor 2 : lambda 32'h0000A60  alpha 32'h00067C2
//   canal 2, bus/SC   = convertidor 1 : lambda 32'h0001FA4  alpha 32'h00278D0
//
// Con esos, tb_control_subsystem regula el bus a 47.94 V de media contra
// una referencia de 48, con excursión de 0.86 V y sin saturar nunca el
// ciclo de trabajo. Los de encendido, en cambio, dejan el lazo desacoplado
// mal sintonizado.
//
// Los dos juegos no son intercambiables y no se llega de uno al otro con un
// solo factor: la relación dio 0.71 en un canal y 1.35 en el otro. Por eso
// el bit 10 no puede traer sus ganancias solo, y hay que escribirlas.
//
// Tres advertencias antes de creerles demasiado:
//   - Salen de simulación. Los sin desacoplar, además, de un solo punto de
//     operación (24 V a 48 V, 200 uH) y del modelo del convertidor de la
//     batería; los mismos números para el convertidor del supercapacitor son
//     una extrapolación, no una medición.
//   - Los sin desacoplar valen para la superficie de corriente pura. Las
//     cruzadas cambian la escala de s y por lo tanto la ganancia efectiva.
//   - Los CON desacoplamiento no se volvieron a mirar después del arreglo del
//     integrador. Se validaron en tb_control_subsystem cuando alpha no hacía
//     nada, así que lo que ese banco midió fue el lambda de cada canal y el
//     desacoplamiento, no el par. Hay que correrlo de nuevo antes de confiar
//     en ellos; el bit 10 con las ganancias de acá arriba tampoco vale, que es
//     lo que este comentario dice desde el principio.
//----------------------------------------------------------------------
// Ya no son parámetros: entran por los registros 0x20-0x23. Lo que queda
// acá es el comentario de arriba, que es donde están anotados los dos
// juegos de ganancias y de dónde salió cada uno. El valor de encendido lo
// pone uart_rx_decoder, y es el juego sin desacoplamiento.
module control_subsystem (
    // --- Entradas de Control y Reloj ---
    input        clk,
    input        reset_n,
    input [15:0] control_config,

    // --- Llaves de PWM, sin sincronizar (SW[1:0]) ---
    // Bit 0 el convertidor 1 (supercapacitor, d_1), bit 1 el convertidor 2
    // (batería, d_2). Entran crudas: la sincronización al dominio del lazo se
    // hace acá abajo, que es donde se usan.
    input [ 1:0] pwm_enable,

    // --- Ganancias del Super-Twisting (registros 0x20-0x23, sfix32_En12) ---
    input signed [31:0] lambda_sc,
    input signed [31:0] alpha_sc,
    input signed [31:0] lambda_bat,
    input signed [31:0] alpha_bat,

    // --- Entradas de Señales Medidas ---
    input signed [31:0] i_sc,
    input signed [31:0] i_bat,
    input signed [31:0] v_sc,
    input signed [31:0] v_bat,
    input signed [31:0] v_bus,

    // --- Entradas de Referencias ---
    input signed [31:0] i_sc_ref,
    input signed [31:0] i_bat_ref,
    input signed [31:0] v_sc_ref,
    input signed [31:0] v_bus_ref,

    // --- Salidas ---
    // Registradas, no combinacionales. Ver el bloque del final del archivo.
    output reg [11:0] d_1 = 12'b0,
    output reg [11:0] d_2 = 12'b0,

    // --- Salidas para visualización ---
    output signed [31:0] isc_ref_display,
    output signed [31:0] ibat_ref_display,

    // --- Ganancias efectivamente en uso (registros 0x24-0x27) ---
    // Las que ve el controlador ahora mismo: las de la ley adaptiva si está
    // encendida, las de los registros 0x20-0x23 si no. La interfaz las lee
    // para poder mostrar cómo evoluciona la ganancia, que es la figura del
    // trabajo que no se puede reconstruir desde afuera.
    output signed [31:0] lambda_sc_live,
    output signed [31:0] alpha_sc_live,
    output signed [31:0] lambda_bat_live,
    output signed [31:0] alpha_bat_live,

    // Las superficies de deslizamiento que cada Super-Twisting está mirando,
    // sfix32_En20, para la telemetría. Es la única variable interna del
    // control que no se puede reconstruir desde afuera: depende de qué
    // superficie eligió control_config[8]/[9], y con la ley adaptiva encendida
    // es además lo que decide hacia dónde van las ganancias.
    //
    // La numeración es la de la placa, no la del trabajo: s_1 es la del
    // convertidor 1 (supercapacitor, el que manda a d_1), que acá dentro se
    // llama w_s2. Ver el comentario del desacoplamiento sobre por
    // qué los dos números se cruzan.
    //
    output signed [31:0] s_1_live,
    output signed [31:0] s_2_live
);

  //----------- Wires Internos para interconectar los módulos -----------
  wire signed [31:0] I_sc_ref_pi;
  wire signed [31:0] Isc_ref_input_pi;
  wire signed [31:0] I_bat_ref_pi;
  wire signed [31:0] Ibat_ref_input_pi;
  wire signed [20:0] w_D_feedback1_pi;
  wire signed [20:0] w_D_feedback2_pi;
  wire signed [20:0] w_D_feedback1;
  wire signed [20:0] w_D_feedback2;
  wire signed [11:0] w_D_feedforward1;
  wire signed [11:0] w_D_feedforward2;

  //----------- Selección de arquitectura de control -----------
  //
  // La rama super-twisting está siempre elaborada y control_config[0] elige
  // cuál de las dos leyes maneja el ciclo de trabajo.
  //
  // Hubo un `localparam USE_STC` que la sacaba entera del diseño. Se fue
  // porque apuntaba al lado equivocado: ponerlo en cero quitaba la
  // arquitectura que la placa usa y dejaba la que no, que no es una
  // configuración que alguien vaya a querer. Además había que espejarlo a
  // mano en tb_control_subsystem.RUN_STC_SIM, y nadie compiló nunca la
  // variante en cero desde que la rama se reconectó: un interruptor que
  // dice funcionar y no está probado es peor que no tenerlo.
  //
  // Si en algún momento hace falta recortar área, el interruptor que sirve
  // va sobre el desacoplamiento (unas 11.600 celdas, sus dos divisores) o
  // sobre la prealimentación (2.900), no sobre esta rama. Y conviene que
  // sea un `parameter` que se pueda fijar desde el .qsf, no un localparam
  // con un espejo en un banco de pruebas.
  //
  // Dos cosas que valían cuando la rama estaba desconectada siguen valiendo:
  //   1. Las superficies s_bat/s_sc toman las referencias externas directamente
  //      y no pasan por el mux de cascada, de modo que control_config[1] y
  //      control_config[2] no significan nada en modo STC. La interfaz ya no
  //      los manda cuando el selector está en STC.
  //   2. El pasaje entre PI y STC no es sin salto: resetea el integrador de uno
  //      y libera el otro con estado cero, sin dejar de conmutar. Hoy lo único
  //      que lo contiene es el operador y los switches de PWM; el enclavamiento
  //      que lo impide con la potencia energizada es trabajo aparte.
  wire stc_en;

  assign stc_en = control_config[0];

  //----------- Sincronización de las llaves del PWM -----------
  //
  // Las llaves son mecánicas y no tienen relación con ningún flanco de este
  // reloj, así que entran por dos flip-flops antes de tocar nada. Importa más
  // que de costumbre porque de acá salen resets asíncronos: metidas crudas, la
  // liberación del reset caería en cualquier momento del ciclo del lazo y no
  // hay forma de cumplir recovery/removal contra un dedo.
  //
  // Con estos dos registros la señal que ve cada controlador es síncrona al
  // lazo, de modo que tanto la puesta como la salida del reset ocurren
  // alineadas con el flanco.
  reg [1:0] pwm_en_meta = 2'b0;
  reg [1:0] pwm_en_sync = 2'b0;

  always @(posedge clk) begin
    if (~reset_n) begin
      pwm_en_meta <= 2'b0;
      pwm_en_sync <= 2'b0;
    end else begin
      pwm_en_meta <= pwm_enable  ;
      pwm_en_sync <= pwm_en_meta ;
    end
  end

  // Una por convertidor, con la numeración de la placa: la 1 manda a d_1
  // (supercapacitor) y la 2 a d_2 (batería).
  wire stage_1_on = pwm_en_sync[0];
  wire stage_2_on = pwm_en_sync[1];

  //----------- Lógica Interna del Subsistema -----------

  // Selección de la referencia para los lazos de corriente. Cada bit elige
  // entre cascada (la referencia la genera el PI de tensión) y corriente
  // directa (la referencia la fija el operador desde la interfaz).
  assign Isc_ref_input_pi  = (control_config[1]) ? I_sc_ref_pi : i_sc_ref;
  assign Ibat_ref_input_pi = (control_config[2]) ? I_bat_ref_pi : i_bat_ref;

  assign isc_ref_display  = Isc_ref_input_pi;
  assign ibat_ref_display = Ibat_ref_input_pi;

  //====================================================================
  // --- ARQUITECTURA CON CONTROLADORES PROPORCIONALES-INTEGRALES ---
  //====================================================================

  // Lazo de control de tensión del bus (genera referencia de corriente para convertidor 1)
  pi_gs_voltage PI_V_BUS_INST (
      .clk               (clk),
      .reset_n           (control_config[1] & ~stc_en & stage_1_on),
      .gain_scheduling_en(control_config[7]),
      .v_bus_ref         (v_bus_ref),
      .v_bus             (v_bus),
      .i_sc              (i_sc),
      .control_action    (I_sc_ref_pi)
  );

  // Lazo de control de corriente del convertidor 1
  pi_current PI_I_SC_INST (
      .clk(clk),
      .reset_n(reset_n & ~stc_en & stage_1_on),
      .integral_action_en(1'b1),
      .current_ref(Isc_ref_input_pi),
      .current(i_sc),
      .control_action(w_D_feedback1_pi)
  );

  // Lazo de control de tensión de supercapacitores (genera referencia de corriente para convertidor 2)
  pi_voltage PI_V_SC_INST (
      .clk           (clk),
      .reset_n       (control_config[2] & ~stc_en & stage_2_on),
      .v_sc_ref      (v_sc_ref),
      .v_sc          (v_sc),
      .control_action(I_bat_ref_pi)
  );

  // Lazo de control de corriente del convertidor 2
  pi_current PI_I_BAT_INST (
      .clk(clk),
      .reset_n(reset_n & ~stc_en & stage_2_on),
      // Simétrica con PI_I_SC. El interruptor que la apagaba colgaba de SW[8],
      // el mismo que habilitaba las comunicaciones, y venía así desde el
      // primer commit del archivo sin ninguna razón de control detrás: los dos
      // lazos son el mismo módulo haciendo el mismo trabajo. Sin acción
      // integral queda error de régimen permanente, que es un experimento de
      // puesta en marcha, no un modo de operación.
      .integral_action_en(1'b1),
      .current_ref(Ibat_ref_input_pi),
      .current(i_bat),
      .control_action(w_D_feedback2_pi)
  );

  //====================================================================
  // --- ARQUITECTURA DE CONTROLADORES SUPER-TWISTING ---
  //====================================================================

  wire signed [31:0] w_s1;
  wire signed [31:0] w_s2;
  wire signed [31:0] w_s1_cross;
  wire signed [31:0] w_s2_cross;
  wire signed [31:0] w_s1_curr;
  wire signed [31:0] w_s2_curr;
  wire signed [20:0] w_D_feedback1_stc;
  wire signed [20:0] w_D_feedback2_stc;
  wire               stc_reset;

  // Reset del STC si el sistema está en reset o el STC está deshabilitado.
  //
  // Lo que falta acá a propósito es la llave del PWM: se agrega por separado
  // en cada instancia, porque cada controlador depende de la llave de SU
  // convertidor y no de las dos. Ver el comentario de más abajo.
  assign stc_reset = ~reset_n | ~stc_en;

  //----------------------------------------------------------------
  // Superficies de deslizamiento
  //----------------------------------------------------------------
  // Se calculan las dos formas siempre y se elige con un multiplexor. Son
  // combinacionales y baratas; alternar entre ellas con un enable dentro
  // de cada módulo costaría lo mismo y dejaría la expresión de la
  // superficie repartida en dos lugares.
  //
  // El que manda es control_config[8] y [9], en cero al arrancar, de modo
  // que el estado de encendido es el de corriente pura: un convertidor
  // siguiendo su referencia y nada más. Las cruzadas se piden a propósito.
  //
  // Cambiar de superficie con la etapa de potencia conmutando no es sin
  // salto: la superficie cambia de valor de golpe y el integrador del STC
  // sigue con el estado que traía, que corresponde a la otra. El
  // enclavamiento que lo impide vive en la interfaz, no acá.

  s_bat SURFACE_BAT_CROSS_INST (
      .i_bat(i_bat),
      .i_bat_ref(i_bat_ref),
      .v_sc_ref(v_sc_ref),
      .v_sc(v_sc),
      .s_bat(w_s1_cross)
  );

  s_sc SURFACE_SC_CROSS_INST (
      .v_bus(v_bus),
      .v_bus_ref(v_bus_ref),
      .i_sc_ref(i_sc_ref),
      .i_sc(i_sc),
      .s_sc(w_s2_cross)
  );

  s_current SURFACE_BAT_CURR_INST (
      .i    (i_bat),
      .i_ref(i_bat_ref),
      .s    (w_s1_curr)
  );

  s_current SURFACE_SC_CURR_INST (
      .i    (i_sc),
      .i_ref(i_sc_ref),
      .s    (w_s2_curr)
  );

  assign w_s1 = (control_config[9]) ? w_s1_cross : w_s1_curr;
  assign w_s2 = (control_config[8]) ? w_s2_cross : w_s2_curr;

  //----------------------------------------------------------------
  // Ley adaptiva de ganancias
  //----------------------------------------------------------------
  // control_config[4] para el convertidor 1 y [5] para el 2, en el mismo
  // orden que las cascadas y las superficies. Con el bit en cero la ley se
  // mantiene en reset y las ganancias salen de los registros 0x20-0x23;
  // con el bit en uno la ley toma el control y arranca siempre desde
  // lambda_0, no desde donde haya quedado la vez anterior.
  //
  // Las constantes son las del modelo de simulación divididas por el
  // 2^W_SHIFT de cada canal, igual que las ganancias fijas. Comprobación
  // cruzada: lambda_0 así escalado da exactamente las fijas del modo
  // desacoplado, 8100 y 2656 en En12, que son las que están anotadas
  // arriba. Si alguien toca una de las dos cosas sin la otra, dejan de
  // coincidir y tb_adaptive_law lo dice.
  //
  // Acá no se exige el desacoplamiento. Con las ganancias del trabajo, la
  // ley sólo tiene sentido desacoplada — sin desacoplar arrancaría unas
  // 8000 veces por encima de lo que el lazo admite — pero el enclavamiento
  // vive en la interfaz, como el de las superficies, para que la placa
  // siga siendo operable desde una terminal.
  wire signed [31:0] lambda_ad_sc , alpha_ad_sc ;
  wire signed [31:0] lambda_ad_bat, alpha_ad_bat;

  wire adaptive_sc_on  = control_config[4];
  wire adaptive_bat_on = control_config[5];

  adaptive_law #(
      .LAMBDA_0  (48'sd2123366400  ),  // 16200 / 2^13
      .LAMBDA_MIN(48'sd849346560   ),  //  6480 / 2^13
      .LAMBDA_MAX(48'sd67947724800 ),  // 32 * lambda_0
      .STEP_OMEGA(48'sd52429       ),  //   1e5 / 2^13 * Ts
      .STEP_GAMMA(48'sd524         ),  //   1e3 / 2^13 * Ts
      .EPSILON   (32'sd2621        ),  // 0.0025 en En20
      .ZETA      (32'sd20          )
  ) ADAPTIVE_SC_INST (
      .clk       (clk                       ),
      .reset     (stc_reset | ~adaptive_sc_on | ~stage_1_on),
      .clk_enable(1'b1                      ),
      .s         (w_s2                      ),
      .ce_out    (                          ),
      .lambda    (lambda_ad_sc              ),
      .alpha     (alpha_ad_sc               )
  );

  adaptive_law #(
      .LAMBDA_0  (48'sd696320000   ),  // 170000 / 2^18
      .LAMBDA_MIN(48'sd69632000    ),  //  17000 / 2^18
      .LAMBDA_MAX(48'sd22282240000 ),  // 32 * lambda_0
      .STEP_OMEGA(48'sd49152       ),  //    3e6 / 2^18 * Ts
      .STEP_GAMMA(48'sd16          ),  //    1e3 / 2^18 * Ts
      .EPSILON   (32'sd104858      ),  // 0.1 en En20
      .ZETA      (32'sd10          )
  ) ADAPTIVE_BAT_INST (
      .clk       (clk                         ),
      .reset     (stc_reset | ~adaptive_bat_on | ~stage_2_on),
      .clk_enable(1'b1                        ),
      .s         (w_s1                        ),
      .ce_out    (                            ),
      .lambda    (lambda_ad_bat               ),
      .alpha     (alpha_ad_bat                )
  );

  // Las ganancias que ve cada controlador: las de la ley si está
  // encendida, las de los registros si no.
  wire signed [31:0] lambda_sc_eff  = adaptive_sc_on  ? lambda_ad_sc  : lambda_sc ;
  wire signed [31:0] alpha_sc_eff   = adaptive_sc_on  ? alpha_ad_sc   : alpha_sc  ;
  wire signed [31:0] lambda_bat_eff = adaptive_bat_on ? lambda_ad_bat : lambda_bat;
  wire signed [31:0] alpha_bat_eff  = adaptive_bat_on ? alpha_ad_bat  : alpha_bat ;

  // Controladores Super-Twisting para ambos convertidores.
  //
  // Cada uno se mantiene en reset mientras la llave de su convertidor esté
  // abierta. Sin eso el integrador arranca en cuanto se elige la arquitectura
  // y se pone a integrar contra un error sobre el que no puede actuar: con la
  // fuente todavía apagada la corriente es cero, s = -i_ref, y z se va al tope
  // de -2.0 en unos 20 ms. Cuando después se cierra la llave, el ciclo de
  // trabajo ya está clavado en el recorte del 90 % y hacen falta otros 25 ms
  // de saturación para descargarlo, con la etapa de potencia energizada.
  //
  // Con el reset atado a la llave el controlador sale de cero justo cuando
  // empieza a poder actuar, que es la única condición inicial que no depende
  // de en qué orden ni con cuánta pausa el operador hizo las cosas. Es también
  // el arranque seguro para un elevador: ciclo de trabajo cero es la salida
  // por el diodo.
  //
  // Es por convertidor y no una sola condición para los dos, porque las llaves
  // son independientes y poner en marcha uno solo es el procedimiento normal.
  // La excepción es el desacoplamiento, que mezcla los dos canales: con una
  // etapa abierta su acción entra como cero en la inversa del otro. No es un
  // modo que se use — el desacoplamiento pide las dos superficies cruzadas y
  // por lo tanto los dos convertidores — pero conviene saberlo.
  stc STC_SC_INST (
      .clk(clk),
      .reset(stc_reset | ~stage_1_on),
      .clk_enable(1'b1),
      .s(w_s2),
      .alpha(alpha_sc_eff),
      .lambda(lambda_sc_eff),
      .ce_out(),
      .u(w_D_feedback1_stc)
  );

  stc STC_BAT_INST (
      .clk(clk),
      .reset(stc_reset | ~stage_2_on),
      .clk_enable(1'b1),
      .s(w_s1),
      .alpha(alpha_bat_eff),
      .lambda(lambda_bat_eff),
      .ce_out(),
      .u(w_D_feedback2_stc)
  );

  //----------------------------------------------------------------
  // Desacoplamiento difeomórfico
  //----------------------------------------------------------------
  // Con control_config[10] la salida del STC se interpreta como la acción
  // en el espacio de la derivada de la superficie (la w del modelo) y se
  // divide por la ganancia de entrada de la planta para obtener el ciclo
  // de trabajo. Sin él, se usa tal cual, que es como funcionó siempre.
  //
  // Ojo con la numeración, que se cruza. El trabajo numera los canales por
  // superficie y la placa numera los convertidores por su hardware:
  //
  //   canal 1 del trabajo = s_bat  -> convertidor 2 (batería) -> d_2
  //   canal 2 del trabajo = s_sc   -> convertidor 1 (SC)      -> d_1
  //
  // Por eso w_1 del desacoplamiento toma la salida del STC de la batería y
  // su u_1 vuelve al camino de d_2.
  //
  // Las ganancias del STC tienen que corresponder al modo: en desacoplado
  // son las del trabajo divididas por 2^W_SHIFT (ver decoupling.v), y sin
  // desacoplar son las que midió tb_stc_current. No hay un juego que sirva
  // para los dos.
  wire signed [20:0] w_D_dec_bat;
  wire signed [20:0] w_D_dec_sc;
  wire        [ 1:0] w_dec_clamped;

  decoupling DECOUPLING_INST (
      .w_1    (w_D_feedback2_stc),  // canal 1 del trabajo: batería
      .w_2    (w_D_feedback1_stc),  // canal 2 del trabajo: bus
      .i_bat  (i_bat            ),
      .i_sc   (i_sc             ),
      .v_bus  (v_bus            ),
      .u_1    (w_D_dec_bat      ),
      .u_2    (w_D_dec_sc       ),
      .clamped(w_dec_clamped    )
  );

  wire signed [20:0] w_D_stc1 = (control_config[10]) ? w_D_dec_sc
                                                     : w_D_feedback1_stc;
  wire signed [20:0] w_D_stc2 = (control_config[10]) ? w_D_dec_bat
                                                     : w_D_feedback2_stc;

  // Multiplexor de selección de controlador
  assign w_D_feedback1 = (stc_en) ? w_D_stc1 : w_D_feedback1_pi;
  assign w_D_feedback2 = (stc_en) ? w_D_stc2 : w_D_feedback2_pi;

  assign lambda_sc_live  = lambda_sc_eff ;
  assign alpha_sc_live   = alpha_sc_eff  ;
  assign lambda_bat_live = lambda_bat_eff;
  assign alpha_bat_live  = alpha_bat_eff ;

  assign s_1_live = w_s2;  // convertidor 1, supercapacitor -> d_1
  assign s_2_live = w_s1;  // convertidor 2, batería        -> d_2

  //====================================================================
  // --- ENSAMBLAJE FINAL DE SALIDA ---
  //====================================================================

  // Prealimentación (feed-forward) para ambos convertidores
  feedforward_voltage FF_V_SC_INST (
      .v_sc          (v_sc),
      .v_bus_ref     (v_bus_ref),
      .enable        (control_config[3]),
      .control_action(w_D_feedforward1)
  );
  feedforward_voltage FF_V_BUS_INST (
      .v_sc          (v_bat),
      .v_bus_ref     (v_bus_ref),
      .enable        (control_config[3]),
      .control_action(w_D_feedforward2)
  );

  // Sumador para construir el ciclo de trabajo final
  wire [11:0] w_d_1;
  wire [11:0] w_d_2;

  duty_cycle_calculator D_1_INST (
      .duty_cycle_ff(w_D_feedforward1),
      .duty_cycle_fb(w_D_feedback1),
      .duty_cycle_final(w_d_1)
  );
  duty_cycle_calculator D_2_INST (
      .duty_cycle_ff(w_D_feedforward2),
      .duty_cycle_fb(w_D_feedback2),
      .duty_cycle_final(w_d_2)
  );

  //----------------------------------------------------------------------
  // Registro de salida del ciclo de trabajo
  //----------------------------------------------------------------------
  // Todo lo que hay entre los filtros y estas dos salidas es combinacional:
  // las superficies, la raíz cuadrada, el Super-Twisting y el
  // desacoplamiento. Medido con el analizador de tiempos, esa cadena tarda
  // unos 1421 ns en asentarse, sobre un ciclo del lazo de 4000 ns.
  //
  // El problema no es que sea larga — entra de sobra — sino dónde terminaba.
  // pwm_generator compara el ciclo de trabajo contra su contador de forma
  // combinacional y saca el resultado directo a los pines, sin ningún
  // registro en el medio. Durante esos 1421 ns los doce bits van llegando en
  // instantes distintos, así que el número pasa por valores que no son ni el
  // viejo ni el nuevo, y el comparador está mirando todo el tiempo: si el
  // contador cruza el umbral justo en esa ventana, sale un flanco espurio
  // hacia el driver de la llave.
  //
  // Con este registro el comparador ve un número quieto durante los 4000 ns
  // enteros. De paso, la cadena pasa a ser un camino registro a registro que
  // el analizador comprueba solo, en vez de terminar en un pin que nadie
  // restringía.
  //
  // Cuesta un ciclo del lazo de retardo, 4 us. Contra los 112 us que sacó la
  // raíz cuadrada combinacional, es barato.
  //
  // En reset salen en cero, que es el ciclo de trabajo seguro.
  always @(posedge clk) begin
    if (~reset_n) begin
      d_1 <= 12'b0;
      d_2 <= 12'b0;
    end else begin
      d_1 <= w_d_1;
      d_2 <= w_d_2;
    end
  end

endmodule
