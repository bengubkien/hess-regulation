# Phase 1 — Leaf Module Testbenches
# Run from the project root: do tb/phase_1/run_phase1.do

# Create work library
vlib work

# Compile DUTs (source files)
vlog src/rtl/processing/scaler_sc_current.v
vlog src/rtl/processing/scaler_load_voltage.v
vlog src/rtl/processing/scaler_fp_current.v
vlog src/rtl/processing/scaler_sc_voltage.v
vlog src/rtl/processing/scaler_bat_voltage.v
vlog src/rtl/processing/iir_filter.v
vlog src/rtl/peripherals/pwm/pwm_generator.v
vlog src/rtl/control/feedforward/feedforward_voltage.v
vlog src/rtl/control/pi/k_p.v
vlog src/rtl/control/pi/k_i.v
vlog src/rtl/communication/uart/uart_tx.v
vlog src/rtl/communication/uart/uart_rx.v
vlog src/rtl/communication/uart/uart_rx_decoder.v
vlog src/rtl/communication/klv/klv_tx.v
vlog src/rtl/communication/klv/klv_packer.v
vlog src/rtl/control/stc/s_bat.v
vlog src/rtl/control/stc/s_sc.v
vlog src/rtl/utils/sqrt.v

# Compile testbenches
vlog tb/phase_1/tb_scalers.v
vlog tb/phase_1/tb_iir_filter.v
vlog tb/phase_1/tb_pwm_generator.v
vlog tb/phase_1/tb_feedforward.v
vlog tb/phase_1/tb_gain_scheduling.v
vlog tb/phase_1/tb_uart_transceiver.v
vlog tb/phase_1/tb_uart_rx_decoder.v
vlog tb/phase_1/tb_uart_rx_framing.v
vlog tb/phase_1/tb_klv_transmitter.v
vlog tb/phase_1/tb_s_bat.v
vlog tb/phase_1/tb_s_sc.v

# Run each testbench sequentially
foreach tb {tb_scalers tb_iir_filter tb_pwm_generator tb_feedforward tb_gain_scheduling tb_uart_transceiver tb_uart_rx_decoder tb_uart_rx_framing tb_klv_transmitter tb_s_bat tb_s_sc} {
    echo "============================================="
    echo "  Running TB: $tb"
    echo "============================================="
    vsim -c $tb
    run -all
}
quit -f
