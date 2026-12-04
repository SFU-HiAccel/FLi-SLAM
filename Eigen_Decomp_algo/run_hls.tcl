############################################################
### This file is generated automatically by Vivado HLS.
### Please DO NOT edit it.
### Copyright (C) 1986-2020 Xilinx, Inc. All Rights Reserved.
#############################################################
open_project eigen_decomp.prj -reset
#open_project eigen_decomp.prj
set_top eigen_decomp_hw

# Add the design files
add_files eigen_decomp_algo.cpp
add_files eigen_decomp_algo.hpp

# Add the testbench files

add_files -tb testbench.cpp

open_solution "solution1"

#ZCU104
#set_part {xczu7ev-ffvc1156-2-e}
#ZCU102 
set_part {xczu9eg-ffvb1156-2-e}

create_clock -period 3.3 -name default

config_compile -pragma_strict_mode=true
config_compile -unsafe_math_optimizations
config_array_partition -throughput_driven off -complete_threshold 1

set sim_opt 3

# do a c simulation
if {$sim_opt == 1} {
	csim_design
	#csim_design -ldflags {-z stack-size=80485760}
} elseif {$sim_opt == 2} {
	# synthesize the design
 	csynth_design
} elseif {$sim_opt == 3} {
	#do a co-simulation
	csynth_design
	cosim_design
	#cosim_design -trace_level all
} 

# export_design -rtl verilog -format ip_catalog -version 1.0.1;
exit
