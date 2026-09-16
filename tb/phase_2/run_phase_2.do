# Phase 2 — Controller Testbenches
# Run from the project root:
#   vsim -c -do "do tb/phase_2/run_phase_2.do; quit -f"
#
# No quit here: run_all.do sources this, and quitting would abandon the
# phases that follow.

# Create work library
vlib work

# Compile DUTs
vlog src/rtl/control/pi/pi_current.v
vlog src/rtl/control/pi/pi_voltage.v
vlog src/rtl/control/pi/pi_gs_voltage.v
vlog src/rtl/processing/iir_filter.v
vlog src/rtl/control/pi/k_p.v
vlog src/rtl/control/pi/k_i.v
vlog src/rtl/control/duty_cycle_calculator.v
vlog src/rtl/utils/sqrt.v
vlog src/rtl/control/stc/stc.v
vlog src/rtl/control/stc/s_sc.v
vlog src/rtl/control/stc/s_current.v
vlog src/rtl/utils/divider.v
vlog src/rtl/control/stc/decoupling.v

# Compile testbenches
vlog tb/phase_2/tb_pi_current.v
vlog tb/phase_2/tb_pi_voltage.v
vlog tb/phase_2/tb_pi_gs_voltage.v
vlog tb/phase_2/tb_duty_cycle_calculator.v
vlog tb/phase_2/tb_stc.v
vlog tb/phase_2/tb_stc_current.v
vlog tb/phase_2/tb_stc_filtered.v
vlog tb/phase_2/tb_decoupling.v

# Run each testbench sequentially
foreach tb {tb_pi_current tb_pi_voltage tb_pi_gs_voltage tb_duty_cycle_calculator tb_stc tb_stc_current tb_stc_filtered tb_decoupling} {
    echo "============================================="
    echo "  Running TB: $tb"
    echo "============================================="
    vsim -c $tb
    # This bench may end in $finish, which would exit vsim and abandon the
    # rest of the list. onfinish stop makes it behave like $stop.
    onfinish stop
    run -all
}
