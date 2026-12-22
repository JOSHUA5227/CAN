read_ddc ./mapped/mapped_can_controller.ddc
read_sdc ./script/can_constraints.sdc
check_timing

report_clock > ../../reports/sta/clock_reports.rpt

report_clock -skew > ../../reports/sta/clock_skew_reports.rpt

report_timing -delay_type max -nworst 20 -max_paths 20 -path_type full_clock_expanded > ../../reports/sta/setup.rpt

report_timing -delay_type min -nworst 20 -max_paths 20 -path_type full_clock_expanded > ../../reports/sta/hold.rpt

report_timing -delay_type max -nworst 20 -max_paths 20 -from [all_registers] -to [all_registers] > ../../reports/sta/setup_fast_clk.rpt

report_timing -delay_type max -nworst 20 -max_paths 20 > ../../reports/sta/setup_slow_clk.rpt

# Fast clock hold
report_timing -delay_type min -nworst 20 -max_paths 20 > ../../reports/sta/hold_fast_clk.rpt

# Slow clock hold
report_timing -delay_type min -nworst 20 -max_paths 20 > ../../reports/sta/hold_slow_clk.rpt

report_constraint -all_violators > ../../reports/sta/all_violations.rpt

report_analysis_coverage > ../../reports/sta/analysis_coverage.rpt
