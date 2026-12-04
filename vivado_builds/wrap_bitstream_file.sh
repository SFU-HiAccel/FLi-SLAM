#!/bin/bash

# Function to check for the conv_wrapper.bit file
check_file() {
  directory=$1
  file_path="$directory/conv_wrapper.bit"
  
  if [ -f "$file_path" ]; then
    echo "[$(date)] File exists: $file_path"
    return 0
  else
    echo "[$(date)] File does not exist: $file_path"
    return 1
  fi
}

# Get list of all directories in lidar_slam_hls.runs
# Changed from static arrays to dynamically listing all folders in the directory
extra_directories=()
for dir in lidar_slam_hls.runs/impl*; do
  if [ -d "$dir" ]; then
    extra_directories+=("$dir")
  fi
done



# Function to check for timing requirements in the runme.log file
check_timing() {
  directory=$1
  file_path="$directory/runme.log"

  echo -e "\n"
  echo -e "\n"

  if [ ! -f "$file_path" ]; then
    echo "[$(date)] File does not exist: $file_path"
    return 1
  fi

  if grep -q "RDI_PROG" "$file_path"; then
    echo "[$(date)] Process Killed: $file_path"
    return 1
  fi

  if grep -q "Design is not legally routed" "$file_path"; then
    echo "[$(date)] Design is not legally routed : $file_path"
    return 1
  fi

  if grep -q "The design met the timing requirement" "$file_path"; then
    echo "[$(date)] The design met the timing requirement in $file_path"
    echo -e "\n"

    # Copy and rename the bitstream file

    bitfile_name="lidar_slam_hls" # this name will be changed by sed in the make_folder_start_build.sh file

    bitstream_dir="bitstream"
    mkdir -p "$bitstream_dir"
    conv_bitfile="$directory/conv_wrapper.bit"
    new_bitfile="$bitstream_dir"/"$bitfile_name".bit
    
    if [ -f "$conv_bitfile" ]; then
      cp "$conv_bitfile" "$new_bitfile"
      echo "Copied and renamed $conv_bitfile to $new_bitfile"
    else
      echo "[$(date)] Bitstream file does not exist: $conv_bitfile"
    fi

    # Copy and rename the hwh file
    hwh_src="./lidar_slam_hls.gen/sources_1/bd/conv/hw_handoff/conv.hwh"
    new_hwh="$bitstream_dir"/"$bitfile_name".hwh
    
    if [ -f "$hwh_src" ]; then
      cp "$hwh_src" "$new_hwh"
      echo "Copied and renamed $hwh_src to $new_hwh"
    else
      echo "[$(date)] HWH file does not exist: $hwh_src"
    fi

    file_to_copy="$directory/conv_wrapper_utilization_placed.rpt"
    if [ -f "$file_to_copy" ]; then
      cp "$file_to_copy" "$bitstream_dir"
      echo "Copied and moved $file_to_copy to $bitstream_dir"
    else
      echo "[$(date)] file does not exist: $file_to_copy"
    fi

    file_to_copy="lidar_slam.hpp"
    if [ -f "$file_to_copy" ]; then
      cp "$file_to_copy" "$bitstream_dir"
      echo "Copied and moved $file_to_copy to $bitstream_dir"
    else
      echo "[$(date)] file does not exist: $file_to_copy"
    fi

    zip -r "$bitfile_name".zip "$bitstream_dir" 

    echo "Writing bitstream zip file: $bitfile_name.zip"
    readlink -f "$bitfile_name".zip


    # Extract the resource information
    input_file="$directory/conv_wrapper_utilization_placed.rpt"

    # Function to extract and print specific lines
    extract_lines() {
      local start_line=$1
      local end_line=$2

      # Use sed to extract the specific lines
      sed -n "${start_line},${end_line}p" "$input_file"
    }

    # Extract and print CLB Logic section (example line numbers)
    extract_lines 30 48

    # Print a separator
    echo ""

    # Extract and print CLB Logic Distribution section (example line numbers)
    extract_lines 71 99

    # Print a separator
    echo ""

    # Extract and print BLOCKRAM section (example line numbers)
    extract_lines 103 114

    # Print a separator
    echo ""

    # Extract and print ARITHMETIC section (example line numbers)
    extract_lines 118 126


  elif grep -q "The design did not meet timing requirements" "$file_path"; then
    echo "[$(date)] The design did not meet timing requirements in $file_path"

    # Extract the resource information
    input_file="$directory/conv_wrapper_utilization_placed.rpt"

    if [ -f "$input_file" ]; then
		# Function to extract and print specific lines
		extract_lines() {
		  local start_line=$1
		  local end_line=$2

		  # Use sed to extract the specific lines
		  sed -n "${start_line},${end_line}p" "$input_file"
		}

		# Extract and print CLB Logic section (example line numbers)
		extract_lines 30 48

		# Print a separator
		echo ""

		# Extract and print CLB Logic Distribution section (example line numbers)
		extract_lines 71 99

		# Print a separator
		echo ""

		# Extract and print BLOCKRAM section (example line numbers)
		extract_lines 103 114

		# Print a separator
		echo ""

		# Extract and print ARITHMETIC section (example line numbers)
		extract_lines 118 126
	fi
  else
    echo "[$(date)] No timing information found in $file_path"

    # Extract the resource information
    input_file="$directory/conv_wrapper_utilization_placed.rpt"

    if [ -f "$input_file" ]; then
		# Function to extract and print specific lines
		extract_lines() {
		  local start_line=$1
		  local end_line=$2

		  # Use sed to extract the specific lines
		  sed -n "${start_line},${end_line}p" "$input_file"
		}

		# Extract and print CLB Logic section (example line numbers)
		extract_lines 30 48

		# Print a separator
		echo ""

		# Extract and print CLB Logic Distribution section (example line numbers)
		extract_lines 71 99

		# Print a separator
		echo ""

		# Extract and print BLOCKRAM section (example line numbers)
		extract_lines 103 114

		# Print a separator
		echo ""

		# Extract and print ARITHMETIC section (example line numbers)
		extract_lines 118 126
	fi

  fi

  echo -e "\n"

  # Find and print all instances of the "Current Timing Summary" line
  grep -E "Current Timing Summary \| WNS=[0-9.-]+ \| TNS=[0-9.-]+ \| WHS=[0-9.-]+ \| THS=[0-9.-]+ \|" "$file_path"

  # Find and print specific lines with variable numbers and dates
  grep -E "Router Completed Successfully" "$file_path"
  grep -E "[0-9]+ Infos, [0-9]+ Warnings, [0-9]+ Critical Warnings and [0-9]+ Errors encountered" "$file_path"
  grep -E "DRC finished with [0-9]+ Errors, [0-9]+ Warnings, [0-9]+ Advisories" "$file_path"
  grep -E "write_bitstream completed successfully" "$file_path"
  grep -E "Exiting Vivado at .+" "$file_path"

  echo -e "\n"
}

# Initialize flag variables
wait_flag=false

# Function to display usage
usage() {
  echo "Usage: $0 [-w|--wait] [-h|--help]"
  exit 1
}

# Parse command-line options
while [[ "$1" != "" ]]; do
  case "$1" in
    -w | --wait )
      wait_flag=true
      ;;
    -h | --help )
      usage
      ;;
    * )
      usage
      ;;
  esac
  shift
done

# Execute code conditionally based on the wait_flag
if $wait_flag; then
  echo "Wait flag is set. Executing conditional code..."
  # Your conditional code here
  # Wait for 1 hour (3600 seconds) before starting the loop
  echo "Waiting for 1 hour before starting the checks..."
  sleep 3600

else
  echo "Wait flag is not set. Skipping conditional code."
fi

# Time limit: 3 hours (10800 seconds)
end_time=$(( $(date +%s) + 10800 ))

if $wait_flag; then
    while true; do
      num_files_exist=0
      
      for dir in "${extra_directories[@]}"; do
        if check_file "$dir"; then
          num_files_exist=$((num_files_exist+1))
        fi
      done
      
      if [ "$num_files_exist" -ge 2 ]; then
        echo "Two or more bitstreams exist. Exiting..."
        break
      fi
      
      current_time=$(date +%s)
      
      if [ "$current_time" -ge "$end_time" ]; then
        echo "3 hours have passed. Breaking out of the loop..."
        break
      fi
      
      # Sleep for 6 minutes (360 seconds)
      sleep 360
    done
fi

echo "Script has finished."

for dir in "${extra_directories[@]}"; do
    check_timing "$dir"
done
