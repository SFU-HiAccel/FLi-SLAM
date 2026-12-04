#!/bin/bash
freq=250

#sed -i "s/^set freq .*/set freq $freq/" run_build.tcl
#!/bin/bash

# Path to the input header file with design parameters
header_file="../lidar_slam.hpp"

# Extract parameters from the header file
bucket_size=$(grep "const int BUCKET_SIZE" "$header_file" | awk -F '[=;]' '{print $2}' | xargs)
corknnq_point_size=$(grep "const int CorKNNqPointSize" "$header_file" |  awk -F '[=;]' '{print $2}' | xargs)
surknnq_point_size=$(grep "const int SurKNNqPointSize" "$header_file" |  awk -F '[=;]' '{print $2}' | xargs)
sp_sep_size=$(grep "const int SP_SEP" "$header_file" |  awk -F '[=;]' '{print $2}' | xargs)
corknn_ii=$(grep "const int CorKNN_II" "$header_file" |  awk -F '[=;]' '{print $2}' | xargs)
surknn_ii=$(grep "const int SurKNN_II" "$header_file" |  awk -F '[=;]' '{print $2}' | xargs)
corner_prune_par_factor=$(grep "const int CORNER_PRUNE_PAR_FACTOR" "$header_file" | awk -F '[=;]' '{print $2}' | xargs)
surface_prune_par_factor=$(grep "const int SURFACE_PRUNE_PAR_FACTOR" "$header_file" | awk -F '[=;]' '{print $2}' | xargs)


# Ensure all parameters were found
if [ -z "$bucket_size" ] || [ -z "$corknnq_point_size" ] || [ -z "$surknnq_point_size" ] || [ -z "$sp_sep_size" ] || [ -z "$corknn_ii" ] || [ -z "$surknn_ii" ] || [ -z "$corner_prune_par_factor" ] || [ -z "$surface_prune_par_factor" ]; then
  echo "Error: One or more parameters were not found in $header_file."
  exit 1
fi

# Create the filename extension based on the extracted parameters and frequency
filename="lidar_slam_hls_${bucket_size}_${corknnq_point_size}_${surknnq_point_size}_${sp_sep_size}_${corknn_ii}_${surknn_ii}_${corner_prune_par_factor}_${surface_prune_par_factor}_${freq}_MHz_$(git rev-parse --short HEAD).bit"

 

# Create the new directory with the current date, time, and latest Git commit hash
new_dir="$(date +%Y%m%d_%H%M%S)_${bucket_size}_${corknnq_point_size}_${surknnq_point_size}_${sp_sep_size}_${corknn_ii}_${surknn_ii}_${corner_prune_par_factor}_${surface_prune_par_factor}_"$freq"MHz_$(git rev-parse --short HEAD)"
mkdir "$new_dir"

# Create the vivado project
vivado -mode tcl -script lidar_slam_hls_vivado_proj.tcl

template_root="./"
template_dir="lidar_slam_hls"

# Copy the specified folder into the newly created directory
mv "$template_root$template_dir" "$new_dir"
cp run_build.tcl "$new_dir"/"$template_dir"

sed -i "s/CONFIG.CLKOUT1_REQUESTED_OUT_FREQ {.*}/CONFIG.CLKOUT1_REQUESTED_OUT_FREQ {$freq}/" "$new_dir"/"$template_dir"/run_build.tcl

cp wrap_bitstream_file.sh "$new_dir"/"$template_dir"

cp run_brute_force.sh "$new_dir"/"$template_dir"
cp brute_force_runs_strategy.tcl "$new_dir"/"$template_dir"

sed -i "s/^.*bitfile_name=.*$/    bitfile_name=\"$filename\"/" "$new_dir"/"$template_dir"/wrap_bitstream_file.sh

cp ../lidar_slam.hpp "$new_dir"/"$template_dir"
cd "$new_dir"/"$template_dir"

vivado -mode tcl -script run_build.tcl

nohup sh wrap_bitstream_file.sh -w &


