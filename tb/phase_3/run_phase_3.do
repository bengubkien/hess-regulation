# Phase 3 — Subsystem Integration Testbenches
# Run from the project root: do tb/phase_3/run_phase3.do

# Create work library
vlib work

# Compile all source files (subsystems need all their children)

# Processing subsystem and dependencies
vlog src/rtl/processing/scaler_sc_current.v
vlog src/rtl/processing/scaler_load_voltage.v
vlog src/rtl/processing/scaler_fp_current.v
vlog src/rtl/processing/scaler_sc_voltage.v
vlog src/rtl/processing/scaler_bat_voltage.v
vlog src/rtl/processing/iir_filter.v
vlog src/rtl/processing/processing_subsystem.v

# Control subsystem and dependencies
vlog src/rtl/control/pi/k_p.v
vlog src/rtl/control/pi/k_i.v
vlog src/rtl/control/pi/pi_current.v
vlog src/rtl/control/pi/pi_voltage.v
vlog src/rtl/control/pi/pi_gs_voltage.v
vlog src/rtl/utils/sqrt.v
vlog src/rtl/control/stc/s_bat.v
vlog src/rtl/control/stc/s_sc.v
vlog src/rtl/control/stc/stc.v
vlog src/rtl/control/feedforward/feedforward_voltage.v
vlog src/rtl/control/duty_cycle_calculator.v
vlog src/rtl/control/control_subsystem.v

# Communication subsystem and dependencies
vlog src/rtl/communication/uart/uart_tx.v
vlog src/rtl/communication/uart/uart_rx.v
vlog src/rtl/communication/uart/uart_rx_decoder.v
vlog src/rtl/communication/klv/klv_tx.v
vlog src/rtl/communication/klv/klv_packer.v

# Compile testbenches
vlog tb/phase_3/tb_processing_subsystem.v
vlog tb/phase_3/tb_control_subsystem.v
vlog tb/phase_3/tb_communication_subsystem.v

# Run each testbench sequentially in the current vsim session
echo "============================================="
echo "  Running TB 3.2: Control Subsystem"
echo "============================================="
vsim -c work.tb_control_subsystem
run -all
quit -f
