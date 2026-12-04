############################################################
### This file is generated automatically by Vivado HLS.
### Please DO NOT edit it.
### Copyright (C) 1986-2020 Xilinx, Inc. All Rights Reserved.
#############################################################
#open_project build_project_files.prj -reset
open_project ds_build_project_files.prj
set_top lidar_downsample_hw

# Add the design files
#add_files lidar_slam_sw.cpp
add_files lidar_downsample_hw.cpp
add_files lidar_slam.hpp

open_solution "solution1"

#ZCU104
#set_part {xczu7ev-ffvc1156-2-e}
#ZCU102 
set_part {xczu9eg-ffvb1156-2-e}

create_clock -period 4.0 -name default

# config_compile -pragma_strict_mode=true
config_compile -unsafe_math_optimizations
config_array_partition -throughput_driven off -complete_threshold 1

set sim_opt 2

if {$sim_opt == 0} {
    # do a c simulation generate test vectors
	add_files -tb testbench.cpp
	csim_design
} elseif {$sim_opt == 1} {
    # do a c simulation /w test vectors
	add_files -tb testbench_cosim.cpp
	csim_design
	#csim_design -ldflags {-z stack-size=80485760}
} elseif {$sim_opt == 2} {
	# synthesize the design
	exec cp lidar_downsample_hw.hpp lidar_downsample_hw.cpp 
 	csynth_design
	exec rm lidar_downsample_hw.cpp 
    #export_design -rtl verilog -format ip_catalog -version 1.0.1;
} elseif {$sim_opt == 3} {
	#do a co-simulation
	#add_files -tb testbench_cosim.cpp
	add_files -tb testbench.cpp
	csynth_design
	cosim_design -trace_level all
	#cosim_design -trace_level all -ldflags {-z stack-size=200485760}
} elseif {$sim_opt == 4} {
	#generate design

	csynth_design
    export_design -rtl verilog -format ip_catalog -version 1.0.1;

    set freq 250
    exec sed -i "s/^freq=.*/freq=${freq}/" vivado_builds/make_folder_start_build.sh
    cd vivado_builds
    exec nohup ./make_folder_start_build.sh &
} 

exit
