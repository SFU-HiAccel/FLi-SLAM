# Generate a random integer seed
proc get_random_seed {} {
    return [expr {1 + int(rand() * 1000000)}]
}

#-----------------------------------------------------------------------
# Tcl Procedure: create_and_launch_runs
# Description: Creates Vivado synthesis and implementation runs with
#              specified strategies and launches the implementation run.
# Arguments:
#   synth_strat_arg  - The synthesis strategy to use (e.g., "Flow_AreaOptimized_high")
#   impl_strat_arg   - The implementation strategy to use (e.g., "Performance_Auto_2")
# Returns:
#   The name of the launched implementation run.
# Assumes:
#   A Vivado project context where create_run and launch_runs are valid.
#   A constraint set named 'constrs_1' exists.
#-----------------------------------------------------------------------
proc create_and_launch_runs {synth_strat_arg impl_strat_arg launch_jobs_arg} {

    # --- Use input arguments ---
    set synth_strat $synth_strat_arg
    set impl_strat $impl_strat_arg
    set launch_jobs $launch_jobs_arg

		# Random numbers
		set synth_num [get_random_seed]
		set impl_num  [get_random_seed]

		# Create unique run names
		set run_name_synth "synth_run_$synth_strat$synth_num"
		set run_name_impl  "impl_run_$impl_strat$impl_num"

    # --- Hardcoded values (consider making these arguments if they change often) ---
    set part_name          "xczu9eg-ffvb1156-2-e"
    set synth_report_strat "Vivado Synthesis Default Reports"
    set impl_report_strat  "Vivado Implementation Default Reports"
    set launch_to_step     "write_bitstream"
    # --- End Hardcoded values ---

    # Print status messages
    puts "\n=== Starting new run creation ==="
    puts "Synthesis Strategy:      $synth_strat"
    puts "Implementation Strategy: $impl_strat"
    puts "Synthesis Run Name:      $run_name_synth"
    puts "Implementation Run Name: $run_name_impl"
    puts "Target Part:             $part_name"
    puts "==================================="

    # 4A) CREATE A NEW SYNTHESIS RUN
    puts "INFO: Creating synthesis run '$run_name_synth'..."
    if {[catch {create_run -name $run_name_synth -part $part_name -flow {Vivado Synthesis 2023} -strategy $synth_strat -report_strategy $synth_report_strat -constrset constrs_1} result]} {
        puts "ERROR: Failed to create synthesis run '$run_name_synth'. Vivado message: $result"
        return -code error "Synthesis run creation failed."
    }
    puts "INFO: Synthesis run '$run_name_synth' created successfully."

    # 4B) CREATE A NEW IMPLEMENTATION RUN
    puts "INFO: Creating implementation run '$run_name_impl'..."
    if {[catch {create_run -name $run_name_impl -part $part_name -flow {Vivado Implementation 2023} -strategy $impl_strat -report_strategy $impl_report_strat -constrset constrs_1 -parent_run $run_name_synth} result]} {
        puts "ERROR: Failed to create implementation run '$run_name_impl'. Vivado message: $result"
        # Optional: Clean up the synth run if impl creation fails
        # remove_run $run_name_synth
        return -code error "Implementation run creation failed."
    }
    puts "INFO: Implementation run '$run_name_impl' created successfully."

    # 4C) LAUNCH RUNS in parallel
    puts "INFO: Launching run '$run_name_impl' up to step '$launch_to_step' with $launch_jobs jobs..."
    if {[catch {launch_runs $run_name_impl -to_step $launch_to_step -jobs $launch_jobs} result]} {
        puts "ERROR: Failed to launch run '$run_name_impl'. Vivado message: $result"
        # Optional: Clean up runs if launch fails
        # remove_run $run_name_impl
        # remove_run $run_name_synth
        return -code error "Run launch failed."
    }

    puts "INFO: Launch command issued for run '$run_name_impl'."
    puts "===================================\n"

    # Return the name of the implementation run that was launched
    return $run_name_impl
}


set current_dir [pwd]

# Get the root directory of the current Git repository
set git_root [exec git rev-parse --show-toplevel]

open_project lidar_slam_hls.xpr 
update_compile_order -fileset sources_1 
# open_bd_design {`ls`trans_hls_250MHz.srcs/sources_1/bd/conv/conv.bd}
open_bd_design ${current_dir}/lidar_slam_hls.srcs/sources_1/bd/conv/conv.bd

startgroup
set_property -dict [list \
  CONFIG.CLKOUT1_REQUESTED_OUT_FREQ {250}  \
] [get_bd_cells clk_wiz_0]
endgroup

set_property ip_repo_paths {} [current_project] 
update_ip_catalog 

set_property ip_repo_paths ${git_root}/build_project_files.prj/solution1/impl/ip [current_project]

update_ip_catalog 
report_ip_status -name ip_status 
upgrade_ip -vlnv xilinx.com:hls:lidar_slam_hw:1.0 [get_ips conv_lidar_slam_hw_0_0] -log ip_upgrade.log 
export_ip_user_files -of_objects [get_ips conv_lidar_slam_hw_0_0] -no_script -sync -force -quiet 
report_ip_status -name ip_status 
reset_run lidar_slam_hls 
reset_run lidar_slam_hls_flow_alternative_routability 
#launch_runs perf_extra_timing_opt -to_step write_bitstream -jobs 24 
#launch_runs alt_route_perf_extra_timing_opt -to_step write_bitstream -jobs 24
#launch_runs spread_logic_medium -to_step write_bitstream -jobs 24 
#launch_runs alt_route_net_delay_high -to_step write_bitstream -jobs 24

set synth_strat "Flow_AreaOptimized_high" 
set impl_strat "Performance_Auto_2"
set launch_jobs_val 18
set launched_run [create_and_launch_runs $synth_strat $impl_strat $launch_jobs_val]

set synth_strat "Flow_AreaOptimized_high" 
set impl_strat "Performance_EarlyBlockPlacement"
set launch_jobs_val 18
set launched_run [create_and_launch_runs $synth_strat $impl_strat $launch_jobs_val] 

exit

