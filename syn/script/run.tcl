analyze -f verilog ../src/async_fifo/g2b.v
analyze -f verilog ../src/async_fifo/sync_multi.v
analyze -f verilog ../src/async_fifo/async_fifo.v


analyze -f verilog ../src/acceptance_filter.v
analyze -f verilog ../src/apb_can_cdc.v
analyze -f verilog ../src/bit_stuffer.v
analyze -f verilog ../src/bit_timing_engine.v
analyze -f verilog ../src/bus_monitor.v
analyze -f verilog ../src/can_apb_cdc.v
analyze -f verilog ../src/can_controller.v
analyze -f verilog ../src/can_controller_top.v
analyze -f verilog ../src/can_frame_controller.v
analyze -f verilog ../src/can_rx_sample.v
analyze -f verilog ../src/reset_sync.v
analyze -f verilog ../src/rx_datapath.v
analyze -f verilog ../src/tx_datapath.v
analyze -f verilog ../src/tx_buffer.v

elaborate can_controller_top

link
check_design

write -format ddc -hier -output unmapped/unmapped_can_controller.ddc
write -format verilog -hier -output unmapped/unmapped_can_controller.v

source ./script/can_constraints.sdc

check_timing

compile_ultra

write -format ddc -hier -output mapped/mapped_can_controller.ddc

write -format verilog -hier -output mapped/mapped_can_controller.v

# Area report
report_area > ../../reports/synthesis/area_report.rpt

# Clock reports
report_clocks > ../../reports/synthesis/clocks_report.rpt
report_clock -skew > ../../reports/synthesis/clock_skew_report.rpt

# Timing reports
report_timing -delay max -max_paths 20 > ../../reports/synthesis/max_delay_report.rpt
report_timing -delay min -max_paths 20 > ../../reports/synthesis/min_delay_report.rpt

# Constraint violations
report_constraint -all_violators > ../../reports/synthesis/constraint_violators.rpt

# Quality of Results
report_qor > ../../reports/synthesis/qor_report.rpt
