# Open your project
#open_project lidar_slam_hls.xpr

# Get all implementation runs
foreach run [get_runs -filter {IS_IMPLEMENTATION == 1}] {
    puts "Generating Timing Report for Run: $run"
    
    # Open the run
    open_run $run -name $run

    # Generate timing summary report
    report_timing_summary -file "$run\_timing_summary.rpt"

    # Generate detailed timing report
    report_timing -max_paths 100 -file "$run\_timing.rpt"

    # Optionally generate slack histogram
    report_timing_histogram -file "$run\_timing_histogram.rpt"
}

