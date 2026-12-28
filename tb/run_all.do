# Master run script — Runs all testbench phases (1, 2, 3)
# Run from the project root: do tb/run_all.do

echo "============================================================"
echo "  HESS-REGULATION — Full Testbench Suite (Phases 1-3)"
echo "============================================================"

# Phase 1 — Leaf Modules
do tb/phase_1/run_phase_1.do

# Phase 2 — Controllers
do tb/phase_2/run_phase_2.do

# Phase 3 — Subsystem Integration
do tb/phase_3/run_phase_3.do

echo "============================================================"
echo "  ALL PHASES COMPLETE"
echo "============================================================"

quit -f
