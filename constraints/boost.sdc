#**************************************************************
# This .sdc file is created by Terasic Tool.
# Users are recommended to modify this file to match users logic.
#**************************************************************

#**************************************************************
# Create Clock
#**************************************************************
create_clock -period "50.0 MHz" [get_ports MAX10_CLK1_50]

#**************************************************************
# Create Generated Clock
#**************************************************************
derive_pll_clocks



#**************************************************************
# Set Clock Latency
#**************************************************************



#**************************************************************
# Set Clock Uncertainty
#**************************************************************
derive_clock_uncertainty



#**************************************************************
# Set Input Delay
#**************************************************************



#**************************************************************
# Set Output Delay
#**************************************************************



#**************************************************************
# Set Clock Groups
#**************************************************************



#**************************************************************
# Set False Path
#**************************************************************

# Cruces de dominio protegidos por el aviso de uart_rx_decoder.
#
# Cada uno de estos pares es un registro sombra escrito por la maquina de
# estados en el dominio de clk_50, y su copia en el dominio del lazo. El dato
# no se copia cuando cambia: la maquina invierte un bit de aviso al terminar
# de escribir, ese bit cruza por dos flip-flops, y recien el flanco resultante
# dispara la carga. Cuando eso pasa, el dato lleva al menos dos ciclos del
# lazo quieto.
#
# Sin estas lineas el analizador los trata como caminos sincronicos normales
# entre dos relojes sin relacion, busca el peor alineamiento de flancos
# posible y les exige el periodo de clk_50. Pasaban, pero por unos 4 ns y por
# donde el fitter decidio ponerlos: un dia cualquiera el mismo diseno habria
# "fallado" tiempo por un camino que es seguro por construccion, y peor,
# estaban tapando el peor camino real del diseno en el informe.
#
# El bit de aviso en si NO se corta. Es el unico que de verdad cruza, y sus
# dos flip-flops son lo que lo hace seguro.
# Se corta hacia el dominio del lazo y no hacia un registro concreto. La
# primera version listaba pares sombra -> salida, y se le escapaba el resto de
# la logica que tambien lee la sombra: la rampa del bus, por ejemplo, compara
# contra V_bus_ref y quedaba analizada igual, pasando por 5.7 ns de pura
# suerte de emplazamiento. Cortando por reloj de destino queda cubierto todo
# lo que cruza, y siguen analizados los caminos de clk_50 a clk_50 — la
# respuesta que arma la maquina de estados con esos mismos registros.
set LOOP_CLK [get_clocks {*altpll_component|auto_generated|pll1|clk[1]}]

foreach shadow {I_sc_ref I_bat_ref V_sc_ref V_bus_ref cfg_flags \
                Lambda_sc Alpha_sc Lambda_bat Alpha_bat} {
    set_false_path -from [get_registers "*uart_rx_decoder:*|$shadow\[*\]"] \
                   -to $LOOP_CLK
}

# Las llaves fisicas del panel. Un dedo las mueve cuando quiere, asi que no
# hay flanco de reloj con el que relacionarlas. Las que importan ya entran por
# dos flip-flops: pwm_enable en uart_rx_decoder, para contestar el registro de
# estado, y otra vez en control_subsystem, donde de esos bits salen los resets
# de los controladores.
set_false_path -from [get_ports {SW[*]}]
set_false_path -from [get_ports {KEY[*]}]

# PWM bundled transfer: duty inputs are held for a complete loop period.
# req_meta is the only metastability entry; req_sync must remain timed.
# Data settles within 12 ns, before the earliest capture after two PWM ticks.
set_false_path -to [get_registers {*pwm_subsystem:*|req_meta}]
# The 50 MHz reset is asynchronous only at its two reset-release FFs.
# Paths from reset_sync to functional PWM state remain timed.
set_false_path -from [get_registers {*reset_controller:*|count[*]}] \
               -to [get_registers {*pwm_subsystem:*|reset_meta *pwm_subsystem:*|reset_sync}]
set_max_delay -from [get_registers {*control_subsystem:*|d_1[*] *control_subsystem:*|d_2[*]}] \
              -to [get_registers {*pwm_subsystem:*|duty_received[*]}] 12.0

# KLV packet mailbox: synchronized start defers capture by at least two
# 50 MHz clocks. The packer holds its packet until the transmitter is busy.
# No capture occurs on the publication edge, so that same-edge hold check
# is inapplicable. Keep an explicit data settling budget, not a blanket cut.
set_false_path -to [get_registers {*communication_subsystem:*|tx_start_meta}]
set KLV_PUBLISH [get_registers {*klv_packer:*|klv_packet_r[*] *klv_packer:*|klv_packet_len_r[*]}]
set KLV_CAPTURE [get_registers {*klv_tx:*|klv_packet_r[*] *klv_tx:*|klv_packet_len_r[*]}]
set_max_delay -from $KLV_PUBLISH -to $KLV_CAPTURE 20.0
set_false_path -hold -from $KLV_PUBLISH -to $KLV_CAPTURE

# La UART. No hay reloj comun con la PC: el receptor sobremuestrea y recupera
# el tiempo del propio flujo de bits, y a la salida no la muestrea ningun
# flanco de este lado. Con estas dos lineas el diseno queda completamente
# restringido, que es lo que hace que "cumple tiempo" signifique algo en vez
# de significar que quedaron caminos sin mirar.
set_false_path -from [get_ports {ARDUINO_IO[0]}]
set_false_path -to   [get_ports {ARDUINO_IO[1]}]

# Salidas que no las lee ningun reloj: LEDs y los siete segmentos.
set_false_path -to [get_ports {LEDR[*]}]
set_false_path -to [get_ports {HEX0[*] HEX1[*] HEX2[*] HEX3[*] HEX4[*] HEX5[*]}]



#**************************************************************
# Set Multicycle Path
#**************************************************************

# El divisor de muestreo: del registro 0x02 al 0x03.
#
# `Telem_sel` es la mascara de senales y `telem_div` es el divisor que sale de
# recorrerla entera. Ese recorrido son trece etapas combinacionales encadenadas
# -- acumular el ancho, decidir si el paquete se corta, anotar donde cae cada
# senal -- y vive comodo en el dominio del lazo, que tiene 4000 ns de ciclo y
# es donde lo usa el secuenciador. La copia que contesta la lectura del 0x03
# esta en clk_50, con 20 ns, y no entra: medida, la cadena sola da -0.295 ns.
#
# No tiene por que entrar en un ciclo. `Telem_sel` solo cambia cuando el
# anfitrion escribe el registro 0x02, y el divisor se lee en una trama aparte:
# nueve bytes a 921600 baudios son unos 98 us, casi cinco mil ciclos de clk_50.
# Pedirle un ciclo es una restriccion falsa, y lo que el analizador informaba
# era el incumplimiento de un requisito que el hardware nunca plantea.
#
# Cuatro ciclos son 80 ns sobre un camino de unos 20. Sobra por cuatro veces y
# sigue siendo mil veces mas estricto que lo que el protocolo permite, asi que
# no esconde nada: si la cadena creciera hasta pasarse de 80 ns, esto volveria
# a fallar.
#
# Depende del nombre de los dos registros. Si alguno se renombra, la excepcion
# deja de aplicar en silencio y el camino vuelve a informarse como de un ciclo
# -- que es la forma ruidosa de fallar, y la correcta.
set_multicycle_path -setup 4 \
    -from [get_registers {*uart_rx_decoder:*|Telem_sel[*]}] \
    -to   [get_registers {*uart_rx_decoder:*|telem_div[*]}]
set_multicycle_path -hold 3 \
    -from [get_registers {*uart_rx_decoder:*|Telem_sel[*]}] \
    -to   [get_registers {*uart_rx_decoder:*|telem_div[*]}]



#**************************************************************
# Set Maximum Delay
#**************************************************************

# Los cuatro pines del PWM hacia los drivers de las llaves.
#
# No los muestrea ningun reloj externo, asi que set_output_delay no dice nada
# util: del otro lado hay un driver, no un registro esperando un flanco. Lo
# que si hace falta acotar es cuanto tarda el comparador de pwm_generator en
# resolverse, porque de eso depende que el flanco caiga donde tiene que caer.
#
# 12 ns es un ciclo del reloj del PWM (12.203 ns a 81.94 MHz). Si el
# comparador no se asienta dentro de un ciclo, el contador ya avanzo y el
# flanco sale corrido o partido.
#
# Antes de esta linea el analizador no miraba estos pines: informaba cero
# caminos hacia ellos y daba el diseno por bueno igual.
set_max_delay -to [get_ports {ARDUINO_IO[10] ARDUINO_IO[11] ARDUINO_IO[12] ARDUINO_IO[13]}] 12.0

# El minimo existe para que el fitter no tenga permiso de hacerlos
# arbitrariamente rapidos y desbalancear los dos pines de una misma rama, que
# es de donde saldria un solapamiento entre la llave de arriba y la de abajo.
set_min_delay -to [get_ports {ARDUINO_IO[10] ARDUINO_IO[11] ARDUINO_IO[12] ARDUINO_IO[13]}] 0.0



#**************************************************************
# Set Minimum Delay
#**************************************************************



#**************************************************************
# Set Input Transition
#**************************************************************



#**************************************************************
# Set Load
#**************************************************************
