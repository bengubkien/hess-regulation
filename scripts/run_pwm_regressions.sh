#!/usr/bin/env bash
# Run from Windows with: wsl -- bash scripts/run_pwm_regressions.sh
set -euo pipefail
cd "$(dirname "$0")/.."
scratch=$(mktemp -d /tmp/boost-pwm-tests.XXXXXX)
trap 'rm -rf -- "$scratch"' EXIT
pwm=(src/rtl/peripherals/pwm/pwm_generator.v src/rtl/peripherals/pwm/pwm_subsystem.v)
for bench in tb_pwm_generator tb_pwm_updates tb_pwm_subsystem; do
    phase=phase_1
    if [[ "$bench" == tb_pwm_subsystem ]]; then phase=phase_3; fi
    iverilog -g2012 -s "$bench" -o "$scratch/$bench.vvp" "${pwm[@]}" "tb/$phase/$bench.v"
    # -N treats an unexpected $stop as an error. The legacy bench ends at
    # $stop even on success, so use -n for it and verify its test summary.
    if [[ "$bench" == tb_pwm_generator ]]; then
        vvp -n "$scratch/$bench.vvp" > "$scratch/legacy.log"
        cat "$scratch/legacy.log"
        grep -q '7/7 APROBADOS' "$scratch/legacy.log"
        if grep -q '\[FAIL\]' "$scratch/legacy.log"; then exit 1; fi
    else
        vvp -N "$scratch/$bench.vvp"
    fi
done
# Communication sources have no ADC or control dependency.
communication=(src/rtl/communication/communication_subsystem.v
    src/rtl/communication/crc16.v src/rtl/communication/uart/*.v
    src/rtl/communication/klv/*.v)
for bench in tb_telemetry_cdc tb_communication_subsystem; do
    iverilog -g2012 -s "$bench" -o "$scratch/$bench.vvp" \
        "${communication[@]}" "tb/phase_3/$bench.v"
    if [[ "$bench" == tb_communication_subsystem ]]; then
        vvp -n "$scratch/$bench.vvp" > "$scratch/communication.log"
        cat "$scratch/communication.log"
        grep -q 'TODOS LOS TESTS APROBADOS' "$scratch/communication.log"
        if grep -q '\[FAIL\]' "$scratch/communication.log"; then exit 1; fi
    else
        vvp -N "$scratch/$bench.vvp"
    fi
done
iverilog -g2012 -s tb_stc_filtered -o "$scratch/stc.vvp" \
    tb/phase_2/tb_stc_filtered.v src/rtl/processing/iir_filter.v \
    src/rtl/control/stc/s_current.v src/rtl/control/stc/stc.v \
    src/rtl/utils/sqrt.v src/rtl/control/duty_cycle_calculator.v
vvp -N "$scratch/stc.vvp"
