# Phase 2 — Controller Testbenches
# Run from the project root: do tb/phase_2/run_phase2.do

# Create work library
vlib work

# Compile DUTs
vlog src/rtl/control/pi/pi_current.v
vlog src/rtl/control/pi/pi_voltage.v
vlog src/rtl/control/pi/pi_gs_voltage.v
vlog src/rtl/control/pi/k_p.v
vlog src/rtl/control/pi/k_i.v
vlog src/rtl/control/duty_cycle_calculator.v

# Compile testbenches
vlog tb/phase_2/tb_pi_current.v
vlog tb/phase_2/tb_pi_voltage.v
vlog tb/phase_2/tb_pi_gs_voltage.v
vlog tb/phase_2/tb_duty_cycle_calculator.v

# Run each testbench
echo "============================================="
echo "  Running TB 2.1: PI Current"
echo "============================================="
vsim -c -do "run -all; quit -f" work.tb_pi_current

echo "============================================="
echo "  Running TB 2.2: PI Voltage"
echo "============================================="
vsim -c -do "run -all; quit -f" work.tb_pi_voltage

echo "============================================="
echo "  Running TB 2.3: PI GS Voltage"
echo "============================================="
vsim -c -do "run -all; quit -f" work.tb_pi_gs_voltage

echo "============================================="
echo "  Running TB 2.4: Duty Cycle Calculator"
echo "============================================="
vsim -c -do "run -all; quit -f" work.tb_duty_cycle_calculator
