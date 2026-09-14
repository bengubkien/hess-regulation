file mkdir handoff/logs
project_open boost
create_timing_netlist
read_sdc
update_timing_netlist
report_timing -hold -npaths 10 -detail full_path -file handoff/logs/pwm-hold-paths.rpt
report_timing -setup -npaths 5 -detail full_path -file handoff/logs/pwm-setup-paths.rpt
delete_timing_netlist
project_close
