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

# Compile testbenches
vlog tb/phase_1/tb_scalers.v
vlog tb/phase_1/tb_iir_filter.v
vlog tb/phase_1/tb_pwm_generator.v
vlog tb/phase_1/tb_feedforward.v
vlog tb/phase_1/tb_gain_scheduling.v
vlog tb/phase_1/tb_uart_transceiver.v
vlog tb/phase_1/tb_uart_rx_decoder.v
vlog tb/phase_1/tb_klv_transmitter.v

# Run each testbench
echo "============================================="
echo "  Running TB 1.1: Scalers"
echo "============================================="
vsim -c -do "run -all; quit -f" work.tb_scalers

echo "============================================="
echo "  Running TB 1.2: IIR Filter"
echo "============================================="
vsim -c -do "run -all; quit -f" work.tb_iir_filter

echo "============================================="
echo "  Running TB 1.3: PWM Generator"
echo "============================================="
vsim -c -do "run -all; quit -f" work.tb_pwm_generator

echo "============================================="
echo "  Running TB 1.4: Feedforward"
echo "============================================="
vsim -c -do "run -all; quit -f" work.tb_feedforward

echo "============================================="
echo "  Running TB 1.5: Gain Scheduling (Kp/Ki)"
echo "============================================="
vsim -c -do "run -all; quit -f" work.tb_gain_scheduling

echo "============================================="
echo "  Running TB 1.6: UART Loopback"
echo "============================================="
vsim -c -do "run -all; quit -f" work.tb_uart_transceiver

echo "============================================="
echo "  Running TB 1.7: RX Decoder"
echo "============================================="
vsim -c -do "run -all; quit -f" work.tb_uart_rx_decoder

echo "============================================="
echo "  Running TB 1.8: KLV TX"
echo "============================================="
vsim -c -do "run -all; quit -f" work.tb_klv_transmitter
