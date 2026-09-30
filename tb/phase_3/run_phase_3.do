# Phase 3 — Subsystem Integration Testbenches
# Run from the project root:
#   vsim -c -do "do tb/phase_3/run_phase_3.do; quit -f"
#
# No quit here: run_all.do sources this, and quitting would abandon the
# phases that follow.

# Create work library
vlib work

# Compile all source files (subsystems need all their children)

# Processing subsystem and dependencies
vlog src/rtl/processing/adc_scaler.v
vlog src/rtl/processing/iir_filter.v
vlog src/rtl/processing/processing_subsystem.v
vlog src/rtl/peripherals/pwm/pwm_generator.v
vlog src/rtl/peripherals/pwm/pwm_subsystem.v

# Control subsystem and dependencies
vlog src/rtl/control/pi/k_p.v
vlog src/rtl/control/pi/k_i.v
vlog src/rtl/control/pi/pi_current.v
vlog src/rtl/control/pi/pi_voltage.v
vlog src/rtl/control/pi/pi_gs_voltage.v
vlog src/rtl/utils/sqrt.v
vlog src/rtl/utils/divider.v
vlog src/rtl/control/stc/s_bat.v
vlog src/rtl/control/stc/s_sc.v
vlog src/rtl/control/stc/s_current.v
vlog src/rtl/control/stc/stc.v
vlog src/rtl/control/stc/adaptive_law.v
vlog src/rtl/control/stc/decoupling.v
vlog src/rtl/control/feedforward/feedforward_voltage.v
vlog src/rtl/control/duty_cycle_calculator.v
vlog src/rtl/control/control_subsystem.v
vlog src/rtl/utils/reset_controller.v
vlog src/rtl/peripherals/display/seg7_decoder.v
vlog src/rtl/peripherals/display/mux_display.v
vlog src/rtl/peripherals/display/abs_sign_extractor.v
vlog src/rtl/peripherals/display/display_subsystem.v
vlog src/top/boost.v

# Communication subsystem and dependencies
vlog src/rtl/communication/crc16.v
vlog src/rtl/communication/uart/uart_tx.v
vlog src/rtl/communication/uart/uart_rx.v
vlog src/rtl/communication/uart/uart_rx_decoder.v
vlog src/rtl/communication/klv/klv_tx.v
vlog src/rtl/communication/klv/telemetry_planner.v
vlog src/rtl/communication/klv/telemetry_sequencer.v
vlog src/rtl/communication/klv/klv_packer.v
vlog src/rtl/communication/communication_subsystem.v

# Compile testbenches
vlog tb/phase_3/tb_processing_subsystem.v
vlog tb/phase_3/tb_communication_subsystem.v
vlog tb/phase_3/tb_pwm_subsystem.v
vlog tb/phase_3/tb_telemetry_cdc.v
vlog tb/phase_3/tb_converter_mapping.v

# Run each testbench sequentially in the current vsim session
foreach tb {tb_processing_subsystem tb_communication_subsystem tb_pwm_subsystem tb_telemetry_cdc tb_converter_mapping} {
    echo "============================================="
    echo "  Running TB: $tb"
    echo "============================================="
    vsim -c work.$tb
    # This bench may end in $finish, which would exit vsim and abandon the
    # rest of the list. onfinish stop makes it behave like $stop.
    onfinish stop
    run -all
}
