file mkdir reports
project_open boost
create_timing_netlist
read_sdc
update_timing_netlist
report_timing -hold -npaths 10 -detail full_path -file reports/pwm-hold-paths.rpt
report_timing -setup -npaths 5 -detail full_path -file reports/pwm-setup-paths.rpt
delete_timing_netlist
project_close
