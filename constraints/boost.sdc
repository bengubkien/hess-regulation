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

# Shadow-register crossings protected by toggle handshakes in uart_rx_decoder.
# Each shadow is written in clk_50, then a toggle bit crosses two loop_clk FFs
# before the loop domain captures the word (>= 2 loop cycles after write).
# Cut to $LOOP_CLK (not specific sink registers) so all loop-domain consumers
# are covered while clk_50 -> clk_50 readback paths remain timed. The toggle
# bits themselves are NOT cut.
set LOOP_CLK [get_clocks {*altpll_component|auto_generated|pll1|clk[1]}]

foreach shadow {I_sc_ref I_bat_ref V_sc_ref V_bus_ref cfg_flags \
                Lambda_sc Alpha_sc Lambda_bat Alpha_bat} {
    set_false_path -from [get_registers "*uart_rx_decoder:*|$shadow\[*\]"] \
                   -to $LOOP_CLK
}

# Asynchronous panel switches and push buttons (synchronised inside RTL where
# they drive control logic).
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

# Asynchronous UART serial pins (oversampled in RX, unclocked external TX).
set_false_path -from [get_ports {ARDUINO_IO[0]}]
set_false_path -to   [get_ports {ARDUINO_IO[1]}]

# Human-interface outputs (LEDs and seven-segment displays).
set_false_path -to [get_ports {LEDR[*]}]
set_false_path -to [get_ports {HEX0[*] HEX1[*] HEX2[*] HEX3[*] HEX4[*] HEX5[*]}]



#**************************************************************
# Set Multicycle Path
#**************************************************************

# Telemetry sample divider (register 0x02 -> 0x03) in clk_50.
# The combinational planner chain (~20 ns) only changes on a 0x02 UART write
# and is read on a separate 9-byte frame (~98 us later). A 4-cycle setup budget
# (80 ns) avoids a false 20 ns failure while keeping the path bounded.
set_multicycle_path -setup 4 \
    -from [get_registers {*uart_rx_decoder:*|Telem_sel[*]}] \
    -to   [get_registers {*uart_rx_decoder:*|telem_div[*]}]
set_multicycle_path -hold 3 \
    -from [get_registers {*uart_rx_decoder:*|Telem_sel[*]}] \
    -to   [get_registers {*uart_rx_decoder:*|telem_div[*]}]



#**************************************************************
# Set Maximum Delay
#**************************************************************

# PWM gate-driver pins (ARDUINO_IO[13:10]). Bounded to one 81.94 MHz PWM clock
# period (12 ns max, 0 ns min) to prevent excessive skew between high/low arms.
set_max_delay -to [get_ports {ARDUINO_IO[10] ARDUINO_IO[11] ARDUINO_IO[12] ARDUINO_IO[13]}] 12.0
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
