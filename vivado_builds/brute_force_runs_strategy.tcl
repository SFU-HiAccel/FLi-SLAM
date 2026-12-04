#=================================================================
# File: brute_force_random_runs.tcl
# Description: Demonstrates a brute-force approach to achieving
#              higher frequency by randomly selecting synthesis
#              and implementation strategies in Vivado,
#              until timing passes or we run out of patience.
#=================================================================

#####################
# 1) STRATEGY LISTS #
#####################

# Synthesis strategies from your environment
# (You can adjust, remove, or add as needed.)
set synthesis_strategies {
    Flow_AreaOptimized_high
    Flow_AreaOptimized_medium
    Flow_AreaMultThresholdDSP
    Flow_AlternateRoutability
    Flow_PerfOptimized_high
    Flow_PerfThresholdCarry
    Flow_RuntimeOptimized
}

# Implementation strategies from your environment
set implementation_strategies {
    Performance_Auto_1
    Performance_Auto_2
    Performance_Auto_3
    Performance_Explore
    Performance_ExplorePostRoutePhysOpt
    Performance_ExploreWithRemap
    Performance_WLBlockPlacement
    Performance_WLBlockPlacementFanoutOpt
    Performance_EarlyBlockPlacement
    Performance_NetDelay_high
    Performance_NetDelay_low
    Performance_Retiming
    Performance_ExtraTimingOpt
    Performance_RefinePlacement
    Performance_SpreadSLLs
    Performance_BalanceSLLs
    Performance_BalanceSLRs
    Performance_HighUtilSLRs
    Congestion_SpreadLogic_high
    Congestion_SpreadLogic_medium
    Congestion_SpreadLogic_low
    Congestion_SSI_SpreadLogic_high
    Congestion_SSI_SpreadLogic_low
    Area_Explore
    Area_ExploreSequential
    Area_ExploreWithRemap
    Power_DefaultOpt
    Power_ExploreArea
    Flow_RunPhysOpt
    Flow_RunPostRoutePhysOpt
    Flow_RuntimeOptimized
    Flow_Quick
}

###############################
# 2) UTILITY FUNCTIONS        #
###############################
#
# Seed the random number generator with the current time
expr srand([clock seconds])

# Return a random element from a Tcl list
proc get_random_element {some_list} {
    set size [llength $some_list]
    set r [expr {int(rand() * $size)}]
    return [lindex $some_list $r]
}

# Generate a random integer seed
proc get_random_seed {} {
    return [expr {1 + int(rand() * 1000000)}]
}

###############################
# 3) OPEN EXISTING PROJECT    #
###############################

# This assumes you've already run your big creation script
# which made 'lidar_slam_hls.xpr' with the device xczu9eg-ffvb1156-2-e
open_project lidar_slam_hls.xpr

# Grab the part from the project
set thePart [get_property PART [current_project]]

###############################
# 4) MAIN LOOP                #
###############################

while {1} {
    # Create 8 randomized runs in a loop
    for {set i 1} {$i <= 8} {incr i} {
	    # Randomly pick one strategy each for synthesis & implementation
	    set synth_strat [get_random_element $synthesis_strategies]
	    set impl_strat  [get_random_element $implementation_strategies]

	    # Random seeds
	    set synth_seed [get_random_seed]
	    set impl_seed  [get_random_seed]

	    # Create unique run names
	    set run_name_synth "synth_run_$synth_strat$synth_seed"
	    set run_name_impl  "impl_run_$impl_strat$impl_seed"

	    puts "\n=== Starting new random run ==="
	    puts "Synthesis Strategy:      $synth_strat"
	    puts "Implementation Strategy: $impl_strat"
	    puts "Synthesis Seed:          $synth_seed"
	    puts "Implementation Seed:     $impl_seed"
	    puts "==============================="

	    #-----------------------------------------
	    # 4A) CREATE A NEW SYNTHESIS RUN
	    #-----------------------------------------
	    create_run -name $run_name_synth -part xczu9eg-ffvb1156-2-e -flow {Vivado Synthesis 2023} -strategy $synth_strat -report_strategy "Vivado Synthesis Default Reports" -constrset constrs_1 
	    #set_property STEPS.SYNTH_DESIGN.SEED $synth_seed [get_runs $run_name_synth]

	    #-----------------------------------------
	    # 4B) CREATE A NEW IMPLEMENTATION RUN
	    #-----------------------------------------
	    create_run -name $run_name_impl -part xczu9eg-ffvb1156-2-e -flow {Vivado Implementation 2023} -strategy $impl_strat -report_strategy "Vivado Implementation Default Reports" -constrset constrs_1 -parent_run $run_name_synth
	    #set_property STEPS.OPT_DESIGN.SEED  $impl_seed [get_runs $run_name_impl]
	    #set_property STEPS.PLACE_DESIGN.SEED $impl_seed [get_runs $run_name_impl]
	    #set_property STEPS.PHYS_OPT_DESIGN.SEED $impl_seed [get_runs $run_name_impl]
	    #set_property STEPS.ROUTE_DESIGN.SEED $impl_seed [get_runs $run_name_impl]

	    #-----------------------------------------
	    # 4C) LAUNCH RUNS in parallel
	    #    "8 runs at once, each with 24 jobs" => you typically
	    #    call this script multiple times, or do your HPC logic externally
	    #-----------------------------------------
	    launch_runs $run_name_impl -to_step write_bitstream -jobs 18
    }

    #-----------------------------------------
    # 4D) WAIT 4 HOURS
    #-----------------------------------------
    close_project
    exit


    close_design
}

# If we exit the loop for some reason
close_project
exit

