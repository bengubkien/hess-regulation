# Phase 1 — Leaf Module Testbenches
# Run from the project root:
#   vsim -c -do "do tb/phase_1/run_phase_1.do; quit -f"
#
# No quit here: run_all.do sources this, and quitting would abandon the
# phases that follow.

# Create work library
vlib work

# Compile DUTs (source files)
vlog src/rtl/processing/adc_scaler.v
vlog src/rtl/processing/iir_filter.v
vlog src/rtl/peripherals/pwm/pwm_generator.v
vlog src/rtl/control/feedforward/feedforward_voltage.v
vlog src/rtl/control/pi/k_p.v
vlog src/rtl/control/pi/k_i.v
vlog src/rtl/communication/uart/uart_tx.v
vlog src/rtl/communication/uart/uart_rx.v
vlog src/rtl/communication/crc16.v
vlog src/rtl/communication/uart/uart_rx_decoder.v
vlog src/rtl/communication/klv/klv_tx.v
vlog src/rtl/communication/klv/telemetry_planner.v
vlog src/rtl/communication/klv/telemetry_sequencer.v
vlog src/rtl/communication/klv/klv_packer.v
vlog src/rtl/control/stc/s_bat.v
vlog src/rtl/control/stc/s_sc.v
vlog src/rtl/control/stc/s_current.v
vlog src/rtl/utils/sqrt.v
vlog src/rtl/utils/divider.v
vlog src/rtl/control/stc/adaptive_law.v
vlog src/rtl/utils/reset_controller.v

# Compile testbenches
vlog tb/phase_1/tb_scalers.v
vlog tb/phase_1/tb_iir_filter.v
vlog tb/phase_1/tb_pwm_generator.v
vlog tb/phase_1/tb_pwm_updates.v
vlog tb/phase_1/tb_feedforward.v
vlog tb/phase_1/tb_gain_scheduling.v
vlog tb/phase_1/tb_uart_transceiver.v
vlog tb/phase_1/tb_crc16.v
vlog tb/phase_1/tb_uart_rx_decoder.v
vlog tb/phase_1/tb_uart_rx_framing.v
vlog tb/phase_1/tb_klv_transmitter.v
vlog tb/phase_1/tb_telemetry_planner.v
vlog tb/phase_1/tb_telemetry_sequencer.v
vlog tb/phase_1/tb_s_bat.v
vlog tb/phase_1/tb_s_sc.v
vlog tb/phase_1/tb_s_current.v
vlog tb/phase_1/tb_divider.v
vlog tb/phase_1/tb_adaptive_law.v
vlog tb/phase_1/tb_reset_controller.v

# Run each testbench sequentially
foreach tb {tb_scalers tb_iir_filter tb_pwm_generator tb_pwm_updates tb_feedforward tb_gain_scheduling tb_uart_transceiver tb_crc16 tb_uart_rx_decoder tb_uart_rx_framing tb_klv_transmitter tb_telemetry_planner tb_telemetry_sequencer tb_s_bat tb_s_sc tb_s_current tb_divider tb_adaptive_law tb_reset_controller} {
    echo "============================================="
    echo "  Running TB: $tb"
    echo "============================================="
    vsim -c $tb
    # This bench may end in $finish, which would exit vsim and abandon the
    # rest of the list. onfinish stop makes it behave like $stop.
    onfinish stop
    run -all
}
