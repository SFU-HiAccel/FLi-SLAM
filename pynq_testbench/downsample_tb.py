#
# PYNQ Test Script for LiDAR Downsampling Kernel
#
# This script is designed to test the downsampling functionality of the 
# 'lidar_slam_hw' FPGA kernel. It operates by setting a specific mode via a 
# register write (arrIndexOut = 55), which instructs the kernel to perform
# downsampling instead of SLAM optimization.
#
# The script performs the following steps:
# 1. Initializes the PYNQ environment and programs the specified bitstream.
# 2. Reads the input point clouds (corner and surface) before downsampling.
# 3. Reads the "golden" reference output point clouds to get expected sizes
#    and for final verification.
# 4. Allocates physically contiguous memory buffers for inputs and outputs.
# 5. Sets up the hardware kernel's registers:
#    - The input point clouds are passed via the 'TreeBuckets' pointers.
#    - The 'Scan' and 'TreeNodes' pointers are unused and set to null (0).
#    - The expected OUTPUT sizes are passed via the 'TreeDepth' registers.
#    - The leaf sizes for the voxel grid are passed via the 'InputTransform' pointer.
#    - A value of 55 is written to 'arrIndexOut' to enable DOWNSAMPLING_MODE.
# 6. Starts the kernel, waits for completion, and measures the execution time.
# 7. Retrieves the output point clouds from the hardware.
# 8. Verifies the hardware output against the golden reference by sorting both
#    sets of points (since order is not guaranteed) and checking for equality
#    within a tolerance.
# 9. Prints the execution time and verification results.
#

PYNQ_3_0 = 0
PYNQ_2_5 = 1

import numpy as np
import struct
import time
import sys
from datetime import datetime
import os
import math

if PYNQ_3_0:
    from pynq import Overlay, allocate
if PYNQ_2_5:
    from pynq import Overlay, Xlnk

# Use the bitstream that contains both SLAM and Downsampling logic
bit_path_curr = "/home/xilinx/jupyter_notebooks/lidar_slam_hls/pynq_testbench/unzipped/2025-12-04_17-23-09_lidar_slam_hls_4096_4_28_2_1_1_6_8_280_MHz_ef12b68.bit/bitstream/lidar_slam_hls_4096_4_28_2_1_1_6_8_280_MHz_ef12b68.bit.bit"

def read_array_float(file_name, multiplier):
    """Reads a binary file containing a size header followed by float data."""
    try:
        with open(file_name, 'rb') as input_file:
            # Read the size of the array (number of points)
            size_bytes = input_file.read(4)
            if not size_bytes: return 0, 0, np.array([], dtype=np.float32)
            size = struct.unpack('<i', size_bytes)[0]

            # Skip forward 4 bytes from the current position
            input_file.seek(4, 1)

            # Read the array elements as floats
            floats_to_read = size * multiplier
            data_bytes = input_file.read(floats_to_read * struct.calcsize('<f'))
            data_array = np.frombuffer(data_bytes, dtype=np.float32)
            
            return floats_to_read, size, data_array
    except IOError:
        print(f"Error opening file for reading: {file_name}")
        return None, None, None

# Addresses for the lidar_slam_hw bitstream (repurposed for downsampling)
#ADDR_AP_CTRL                  = 0x00
#ADDR_GIE                      = 0x04
#ADDR_IER                      = 0x08
#ADDR_ISR                      = 0x0c
#ADDR_CORNERSCAN_DATA          = 0x10  # Unused in Downsample Mode
#ADDR_CSSIZE_DATA              = 0x1c  # Used for INPUT Corner Cloud Size
#ADDR_SURFACESCAN_DATA         = 0x28  # Unused in Downsample Mode
#ADDR_SSSIZE_DATA              = 0x34  # Used for INPUT Surface Cloud Size
#ADDR_CORNERTREENODES_DATA     = 0x40  # Unused in Downsample Mode
#ADDR_CTNSIZE_DATA             = 0x4c  # Unused in Downsample Mode
#ADDR_CT_DEPTH_I_DATA          = 0x58  # Used for EXPECTED OUTPUT Corner Cloud Size
#ADDR_CT_DEPTH_O_DATA          = 0x64  # Used for EXPECTED OUTPUT Corner Cloud Size
#ADDR_CORNERTREEBUCKETS_DATA   = 0x70  # Used for Corner Cloud INPUT/OUTPUT Buffer
#ADDR_SURFACETREENODES_DATA    = 0x7c  # Unused in Downsample Mode
#ADDR_STNSIZE_DATA             = 0x88  # Unused in Downsample Mode
#ADDR_ST_DEPTH_I_DATA          = 0x94  # Used for EXPECTED OUTPUT Surface Cloud Size
#ADDR_ST_DEPTH_O_DATA          = 0xa0  # Used for EXPECTED OUTPUT Surface Cloud Size
#ADDR_SURFACETREEBUCKETS_DATA  = 0xac  # Used for Surface Cloud INPUT/OUTPUT Buffer
#ADDR_INPUTTRANSFORM_DATA      = 0xb8  # Used for Leaf Size Parameters
#ADDR_OUTPUTTRANSFORM_DATA     = 0xc4  # Unused in Downsample Mode
#ADDR_LASERCLOUDORIARROUT_DATA = 0xd0  # Unused in Downsample Mode
#ADDR_COEFFSELARROUT_DATA      = 0xdc  # Unused in Downsample Mode
#ADDR_ARRINDEXOUT_DATA         = 0xe8  # Set to 55 to enable Downsample Mode

ADDR_AP_CTRL                   =0x00
ADDR_GIE                       =0x04
ADDR_IER                       =0x08
ADDR_ISR                       =0x0c
ADDR_CORNERSCAN_DATA           =0x10
BITS_CORNERSCAN_DATA           =64
ADDR_CSSIZE_DATA               =0x1c
BITS_CSSIZE_DATA               =64
ADDR_SURFACESCAN_DATA          =0x28
BITS_SURFACESCAN_DATA          =64
ADDR_SSSIZE_DATA               =0x34
BITS_SSSIZE_DATA               =64
ADDR_CORNERTREENODES_DATA      =0x40
BITS_CORNERTREENODES_DATA      =64
ADDR_CTNSIZE_DATA              =0x4c
BITS_CTNSIZE_DATA              =64
ADDR_CT_DEPTH_DATA             =0x58
BITS_CT_DEPTH_DATA             =64
ADDR_CORNERTREEBUCKETS_DATA    =0x64
BITS_CORNERTREEBUCKETS_DATA    =64
ADDR_SURFACETREENODES_DATA     =0x70
BITS_SURFACETREENODES_DATA     =64
ADDR_STNSIZE_DATA              =0x7c
BITS_STNSIZE_DATA              =64
ADDR_ST_DEPTH_DATA             =0x88
BITS_ST_DEPTH_DATA             =64
ADDR_SURFACETREEBUCKETS_DATA   =0x94
BITS_SURFACETREEBUCKETS_DATA   =64
ADDR_INPUTTRANSFORM_DATA       =0xa0
BITS_INPUTTRANSFORM_DATA       =64
ADDR_OUTPUTTRANSFORM_DATA      =0xac
BITS_OUTPUTTRANSFORM_DATA      =64
ADDR_LASERCLOUDORIARROUT_DATA  =0xb8
BITS_LASERCLOUDORIARROUT_DATA  =64
ADDR_COEFFSELARROUT_DATA       =0xc4
BITS_COEFFSELARROUT_DATA       =64
ADDR_ARRINDEXOUT_DATA          =0xd0
BITS_ARRINDEXOUT_DATA          =32

# Initialize PYNQ
xlnk = None
def Initialize(bit_path=bit_path_curr):
    if PYNQ_3_0:
        print('PYNQ 3.0')
    if PYNQ_2_5:
        print('PYNQ 2.5')
        print('Initialize Xlnk')
        global xlnk
        xlnk = Xlnk()
        xlnk.xlnk_reset()
    print(f'Downloading Bitstream from {bit_path}')
    start_time = time.time()
    ol = Overlay(bit_path)
    ol.download()
    elapsed_time = time.time() - start_time
    print(f"Program Bitstream time {elapsed_time:.4f} seconds")
    return ol.lidar_slam_hw_0

def alloc(shape, dtype=np.uint8):
    if PYNQ_3_0:
        return allocate(shape=shape, dtype=dtype)
    if PYNQ_2_5:
        return xlnk.cma_array(shape=shape, cacheable=0, dtype=dtype)

def dealloc(buffer):
    buffer.freebuffer()

def verify_point_cloud_original(golden_cloud, hw_output_cloud, cloud_name, tolerance=1e-4):
    """
    Verifies a hardware-generated point cloud against a golden reference.
    Since point order is not guaranteed, both clouds are sorted before comparison.
    """
    print(f"\n--- Verifying {cloud_name} ---")
    if golden_cloud.shape != hw_output_cloud.shape:
        print(f"Verification FAILED: Size mismatch.")
        print(f"  Golden reference size: {golden_cloud.shape[0]} points")
        print(f"  Hardware output size:  {hw_output_cloud.shape[0]} points")
        return False

    if golden_cloud.shape[0] == 0:
        print("Verification PASSED: Both clouds are empty.")
        return True

    # Sort both arrays lexicographically to ensure canonical order for comparison
    # We sort based on columns in reverse order (intensity, z, y, x)
    golden_sorted = golden_cloud[np.lexsort(golden_cloud.T[::-1])]
    hw_sorted = hw_output_cloud[np.lexsort(hw_output_cloud.T[::-1])]
    
    # Compare the sorted arrays
    if np.allclose(golden_sorted, hw_sorted, atol=tolerance):
        print(f"Verification PASSED for {cloud_name}.")
        return True
    else:
        print(f"Verification FAILED for {cloud_name}.")
        # Find and print the first mismatch for debugging
        diff = np.abs(golden_sorted - hw_sorted)
        mismatch_indices = np.where(diff > tolerance)
        first_mismatch_row = mismatch_indices[0][0]
        
        print("First mismatch found at sorted index:", first_mismatch_row)
        print("  Golden Point: ", golden_sorted[first_mismatch_row])
        print("  HW Point:     ", hw_sorted[first_mismatch_row])
        return False

def verify_point_cloud(golden_cloud, hw_output_cloud, cloud_name, tolerance=1e-4):
    """
    Verifies a hardware-generated point cloud against a golden reference.
    Since point order is not guaranteed, both clouds are sorted by 3D Morton
    code to establish a canonical order for comparison.
    """

    print(f"\n--- Verifying {cloud_name} ---")
    print("golden shape: " + str(golden_cloud.shape))
    print("hw output shape: " + str(hw_output_cloud.shape))

    # temporary code
    # Check if padding is needed
    padding_tolerance=10
    n_diff = golden_cloud.shape[0] - hw_output_cloud.shape[0]

    if 0 < n_diff <= padding_tolerance:
        # Case 1: HW output is smaller. Truncate golden_cloud to match.
        print(f"  Warning: HW output missing {n_diff} points. Truncating golden reference to match.")
        golden_cloud = golden_cloud[:hw_output_cloud.shape[0], :]
        print(f"  New golden_cloud shape: {golden_cloud.shape}")  

    if golden_cloud.shape != hw_output_cloud.shape:
        print(f"Verification FAILED: Size mismatch.")
        print(f"  Golden reference size: {golden_cloud.shape[0]} points")
        print(f"  Hardware output size:  {hw_output_cloud.shape[0]} points")
        return False

    if golden_cloud.shape[0] == 0:
        print("Verification PASSED: Both clouds are empty.")
        return True

    def _calculate_morton_code(point):
        """
        Calculates the 63-bit Morton code for a 3D point's coordinates,
        matching the C++ testbench logic.
        """
        LARGE_FINITE_FLOAT = 99999999
        sanitized_coords = []
        coord_names = ['x', 'y', 'z']

        # Loop through the first three coordinates (x, y, z)
        for i, coord in enumerate(point[:3]):
            if math.isinf(coord):
                print(f"Error: Infinite value found in {coord_names[i]}-coordinate: {point}")
                sanitized_coords.append(LARGE_FINITE_FLOAT)
            else:
                sanitized_coords.append(coord)

        # Scale by 100 to preserve two decimal places before converting to integer.
        ix = int(sanitized_coords[0] * 100.0)
        iy = int(sanitized_coords[1] * 100.0)
        iz = int(sanitized_coords[2] * 100.0)

        def part_bits(n):
            """Interleaves the bits of a 21-bit integer for Morton ordering."""
            n &= 0x1FFFFF # Ensure n is 21 bits
            n = (n | (n << 32)) & 0x1f00000000ffff
            n = (n | (n << 16)) & 0x1f0000ff0000ff
            n = (n | (n << 8))  & 0x100f00f00f00f00f
            n = (n | (n << 4))  & 0x10c30c30c30c30c3
            n = (n | (n << 2))  & 0x1249249249249249
            return n

        return part_bits(ix) | (part_bits(iy) << 1) | (part_bits(iz) << 2)

    # Generate Morton codes for each point
    print("Calculating Morton codes for golden cloud...")
    golden_morton_codes = np.apply_along_axis(_calculate_morton_code, 1, golden_cloud)
    print("Calculating Morton codes for HW cloud...")
    hw_morton_codes = np.apply_along_axis(_calculate_morton_code, 1, hw_output_cloud)

    print("Sorting clouds based on Morton codes...")
    # Get sort indices from the codes and apply them to the original arrays
    golden_sorted = golden_cloud[np.argsort(golden_morton_codes)]
    hw_sorted = hw_output_cloud[np.argsort(hw_morton_codes)]
    # --- End of sorting logic ---

    # --- NEW SECTION: Save sorted arrays to text files ---
    print("Saving sorted arrays to text files (golden_sorted.txt, hw_sorted.txt)...")
    try:
        # Use np.savetxt to write the full array without truncation
        # You can customize the format (fmt) as needed
        np.savetxt("golden_sorted.txt", golden_sorted, fmt='%.5f', delimiter=', ')
        np.savetxt("hw_sorted.txt", hw_sorted, fmt='%.5f', delimiter=', ')
        print("Successfully saved sorted arrays.")
    except Exception as e:
        print(f"Warning: Could not save sorted arrays to file. Error: {e}")
    # --- END OF NEW SECTION ---


    # Compare the sorted arrays
    if np.allclose(golden_sorted, hw_sorted, atol=tolerance):
        print(f"Verification PASSED for {cloud_name}.")
        return True
    else:
        print(f"Verification FAILED for {cloud_name}.")
        
        # --- MODIFIED SECTION: Advanced Mismatch Analysis ---
        mismatches_to_print = 100
        mismatches_found = 0
        max_lookahead = 10 # How many points to look ahead in golden (n+1, n+2, n+3)

        g_idx = 0 # Golden index
        h_idx = 0 # HW index
        
        print(f"Starting advanced mismatch analysis (checking for {max_lookahead}-point lookahead)...")

        while g_idx < len(golden_sorted) and h_idx < len(hw_sorted) and mismatches_found < mismatches_to_print:
            
            # Check if the current points match
            is_match = np.allclose(golden_sorted[g_idx], hw_sorted[h_idx], atol=tolerance)

            if is_match:
                # Points match, advance both indices
                g_idx += 1
                h_idx += 1
            else:
                # Points do NOT match, increment mismatch count
                mismatches_found += 1
                found_future_match = False

                # Look ahead in the golden array to see if the HW point matches a future point
                for lookahead in range(1, max_lookahead + 1):
                    if g_idx + lookahead >= len(golden_sorted):
                        # Don't look past the end of the golden array
                        break
                    
                    if np.allclose(golden_sorted[g_idx + lookahead], hw_sorted[h_idx], atol=tolerance):
                        # Found a match! The HW point matches a future golden point.
                        # This implies golden points [g_idx]...[g_idx + lookahead - 1] are missing.
                        
                        print(f"\n--- Mismatch {mismatches_found}: HW point at index {h_idx} matches Golden point at index {g_idx + lookahead} ---")
                        print(f"  Golden points from index {g_idx} to {g_idx + lookahead - 1} are MISSING in HW output.")
                        
                        for i in range(g_idx, g_idx + lookahead):
                            print(f"  MISSING Golden Point (index {i}): {golden_sorted[i]}")
                        
                        print(f"  HW Point (index {h_idx}):      {hw_sorted[h_idx]}")
                        print(f"  (This matches Golden index {g_idx + lookahead})")

                        # Resync:
                        # Advance g_idx past all the missing points AND the one that just matched
                        g_idx += (lookahead + 1)
                        # Advance h_idx past the matching point
                        h_idx += 1
                        found_future_match = True
                        break # Exit the inner 'for lookahead' loop
                
                if not found_future_match:
                    # No future match was found within the lookahead window.
                    # This is a "true" mismatch at the current indices.
                    print(f"\n--- Mismatch {mismatches_found}: True mismatch at Golden index {g_idx} / HW index {h_idx} ---")
                    print(f"  Golden Point (index {g_idx}): {golden_sorted[g_idx]}")
                    print(f"  HW Point (index {h_idx}):     {hw_sorted[h_idx]}")
                    
                    # Advance both indices to check the next pair
                    g_idx += 1
                    h_idx += 1

        # --- End of while loop ---

        if mismatches_found >= mismatches_to_print:
            print("\n... (Further mismatch analysis truncated) ...")

        # Check for any remaining points (shouldn't happen if lengths are equal, but good for safety)
        if g_idx < len(golden_sorted) and mismatches_found < mismatches_to_print:
            print(f"\n--- {len(golden_sorted) - g_idx} remaining Golden points not matched by HW output ---")
            for i in range(g_idx, len(golden_sorted)):
                print(f"  Unmatched Golden (index {i}): {golden_sorted[i]}")

        if h_idx < len(hw_sorted) and mismatches_found < mismatches_to_print:
            print(f"\n--- {len(hw_sorted) - h_idx} remaining HW points not matched by Golden output ---")
            for i in range(h_idx, len(hw_sorted)):
                print(f"  Unmatched HW (index {i}): {hw_sorted[i]}")

        # ------------------------

        return False

    
    
def convert_point_type_to_compressed(point_type_array):
    """
    Converts a NumPy array from PointType format (8 floats with padding)
    to PointCompressed format (4 floats: x, y, z, intensity).

    Args:
        point_type_array (np.ndarray): The flat 1D input array where each
                                       point is 8 floats.

    Returns:
        np.ndarray: A 2D array where each row is a point with 4 floats
                    (x, y, z, intensity).
    """
    # Step 1: Reshape the flat 1D array into a 2D array where each row has 8 columns.
    # The '-1' tells NumPy to automatically calculate the number of rows.
    reshaped_array = point_type_array.reshape(-1, 8)

    # Step 2: Select only the desired columns for x, y, z, and intensity.
    # These are at indices 0, 1, 2, and 4.
    compressed_array = reshaped_array[:, [0, 1, 2, 4]]

    return compressed_array

def _get_bits(value, start_bit, width):
    """Helper function to extract a bitfield from an integer."""
    mask = (1 << width) - 1
    return (value >> start_bit) & mask

def process_debug_output(hw_debug_output, output_filename="debug_analysis.txt"):
    """
    Processes the raw float32 debug buffer from the hardware, interprets it as
    128-bit packets, and writes a human-readable analysis to a file.
    """
    
    # Re-interpret the float32 array as uint32 without changing memory
    try:
        int_data = hw_debug_output.view(np.uint32)
    except ValueError as e:
        print(f"Error: Could not view debug buffer as uint32. Is the size a multiple of 4? {e}")
        return

    # Group the 32-bit words into 128-bit packets (4 words per packet)
    # Ensure we don't use a partial packet
    packet_len = 4
    num_packets = len(int_data) // packet_len
    if num_packets == 0:
        print("Error: Debug buffer contains 0 full packets.")
        return
        
    packets = int_data[:num_packets * packet_len].reshape(-1, packet_len)
    
    packet_count = 0
    
    # Define mapping for operation type
    op_map = {
        0: "NONE",
        1: "ACCUM",
        2: "INIT",
        3: "LIST",
        4: "STALL"
    }

    with open(output_filename, 'w') as f:
        # Write a header
        header = (
            f"{'Pkt':<6} | {'Stall':<5} | {'Op':<5} | {'Table':<5} | {'Idx (hex)':<9} | "
            f"{'Free':<4} | {'Match':<5} | {'IdxMap (T0,T1,T2,T3)':<20} | {'sum_x':<10}\n"
        )
        f.write(header)
        f.write("-" * len(header) + "\n")

        for p in packets:
            # Reconstruct the 128-bit integer from four 32-bit words
            # p[0] = bits 31:0
            # p[1] = bits 63:32
            # p[2] = bits 95:64
            # p[3] = bits 127:96
            # Use Python's arbitrary-precision integers
            full_packet_int = int(p[0]) | (int(p[1]) << 32) | (int(p[2]) << 64) | (int(p[3]) << 96)

            # Stop if we hit an all-zero packet (end of valid data)
            if full_packet_int == 0:
                break

            packet_count += 1

            # Dissect the 128-bit packet based on the C++ layout
            need_stall     = _get_bits(full_packet_int, 0, 1)
            selected_table = _get_bits(full_packet_int, 1, 2)
            op_type_val    = _get_bits(full_packet_int, 3, 3)
            idx            = _get_bits(full_packet_int, 6, 36)
            is_free        = _get_bits(full_packet_int, 42, 4)
            is_match       = _get_bits(full_packet_int, 46, 4)
            idx0           = _get_bits(full_packet_int, 50, 10)
            idx1           = _get_bits(full_packet_int, 60, 10)
            idx2           = _get_bits(full_packet_int, 70, 10)
            idx3           = _get_bits(full_packet_int, 80, 10)
            sum_x_bits     = _get_bits(full_packet_int, 90, 32)
            
            # Convert the 32-bit integer bits back to a float
            # 'I' = unsigned int (32-bit), 'f' = float (32-bit)
            sum_x_float = struct.unpack('f', struct.pack('I', sum_x_bits))[0]
            
            # Format for output
            op_type_str = op_map.get(op_type_val, f"UNK({op_type_val})")
            is_free_str = f"{is_free:04b}"  # e.g., "1011"
            is_match_str = f"{is_match:04b}"
            idx_map_str = f"[{idx0}, {idx1}, {idx2}, {idx3}]"

            line = (
                f"{packet_count:<6} | {need_stall:<5} | {op_type_str:<5} | {selected_table:<5} | {idx:09x} | "
                f"{is_free_str:<4} | {is_match_str:<5} | {idx_map_str:<20} | {sum_x_float:<10.4f}\n"
            )
            f.write(line)

        f.write("\n" + "-" * len(header) + "\n")
        f.write(f"Total packets processed: {packet_count}\n")
        
    print(f"Debug analysis complete. {packet_count} packets processed.")
    print(f"Output written to {output_filename}")


def execute_downsample_kernel(lidar_slam_hw, folder_path):
    """
    Executes the downsampling test on the FPGA kernel.
    """
    DOWNSAMPLING_MODE = 55

    POINT_COMPRESSED_MULTIPLIER = 4 # Each point has 4 floats (x, y, z, intensity)
    POINT_TYPE_MULTIPLIER = 8 # Each point has 8 floats (x, y, z, pad1, intensity, pad2, pad3, pad4)

    # 1. Define file paths
    corner_before_file = os.path.join(folder_path, "cornerTreeBucketsArrDSInput.bin") # use converted to pointcompressed, kdtree processed inputs #("CornerCloudBeforeDS780.bin")
    surf_before_file = os.path.join(folder_path, "surfaceTreeBucketsArrDSInput.bin") #("SurfCloudBeforeDS780.bin")
    corner_after_file = os.path.join(folder_path, "CornerCloudAfterDS780.bin")
    surf_after_file = os.path.join(folder_path, "SurfCloudAfterDS780.bin")

    # 2. Read input and golden reference data from binary files
    print("Reading data files...")
    _, cs_before_size, corner_cloud_before = read_array_float(corner_before_file, POINT_TYPE_MULTIPLIER)
    _, ss_before_size, surf_cloud_before = read_array_float(surf_before_file, POINT_TYPE_MULTIPLIER)
    _, cs_after_size, corner_cloud_after_gt_pt = read_array_float(corner_after_file, POINT_TYPE_MULTIPLIER)
    _, ss_after_size, surf_cloud_after_gt_pt = read_array_float(surf_after_file, POINT_TYPE_MULTIPLIER)

    # 3. Convert the arrays to the compressed format
    print("Converting point clouds to compressed format...")
    #corner_cloud_before = convert_point_type_to_compressed(corner_cloud_before_pt)
    #surf_cloud_before = convert_point_type_to_compressed(surf_cloud_before_pt)
    corner_cloud_after_gt = convert_point_type_to_compressed(corner_cloud_after_gt_pt)
    surf_cloud_after_gt = convert_point_type_to_compressed(surf_cloud_after_gt_pt)

    print(f"Corner Cloud IN:  {cs_before_size} points -> OUT: {cs_after_size} points")
    print(f"Surface Cloud IN: {ss_before_size} points -> OUT: {ss_after_size} points")

    #print("surf_cloud_before: ", surf_cloud_before)
    #print("surf_cloud_after_gt: ", surf_cloud_after_gt)
    
    # 3. Create leaf size array and allocate PYNQ buffers
    leaf_sizes = np.array([0.2, 0.2, 0.2, 0.4, 0.4, 0.4], dtype=np.float32)

    # Allocate a single buffer for each cloud (input and output) to mimic the C++ testbench
    corner_cloud_buf = alloc(shape=corner_cloud_before.shape, dtype=np.float32)
    surf_cloud_buf = alloc(shape=surf_cloud_before.shape, dtype=np.float32)
    leaf_sizes_buf = alloc(shape=leaf_sizes.shape, dtype=np.float32)
    output_buf = alloc(shape=leaf_sizes.shape, dtype=np.int32)

    print((4400000,))
    debug_output_buf = alloc(shape=(4400000,), dtype=np.float32)

    # Copy input data to the buffers
    np.copyto(corner_cloud_buf, corner_cloud_before)
    np.copyto(surf_cloud_buf, surf_cloud_before)
    np.copyto(leaf_sizes_buf, leaf_sizes)

    cs_after_size_i = cs_after_size
    cs_after_size_o = 0
    ss_after_size_i = ss_after_size
    ss_after_size_o = 0

    np.set_printoptions(suppress=True)

    print("hw_corner_output beforehand", corner_cloud_buf[0:10])
    
    print("CSsize, CMIsize", cs_before_size)
    print("SSsize, SMIsize", ss_before_size)
    print("CT_Depth, CMOsize", cs_after_size)
    print("ST_Depth, SMOsize", ss_after_size)
    
    print("CornerTreeBuckets, CornerMapInput", corner_cloud_buf[0:24])
    print("SurfaceTreeBuckets, SurfaceMapInput", surf_cloud_buf[0:24])
    print("InputTransform, leaf_sizes", leaf_sizes_buf[0:6])
    print("OutputTransform, ds_output_sizes", output_buf[0:6])
    print("ArrIndexOut, DownsamplingMode", DOWNSAMPLING_MODE)

    execute_surface = 1

    # 4. Configure the hardware kernel registers for downsampling mode
    if execute_surface:
        # original surface points
        lidar_slam_hw.write(ADDR_CSSIZE_DATA, cs_before_size)
        lidar_slam_hw.write(ADDR_SSSIZE_DATA, ss_before_size)
        #lidar_slam_hw.write(ADDR_SURFACETREENODES_DATA, corner_cloud_buf.physical_address) # debug port
        lidar_slam_hw.write(ADDR_SURFACETREENODES_DATA, debug_output_buf.physical_address) # debug port
        lidar_slam_hw.write(ADDR_CORNERTREENODES_DATA, corner_cloud_buf.physical_address)
        lidar_slam_hw.write(ADDR_CORNERTREEBUCKETS_DATA, surf_cloud_buf.physical_address)
        lidar_slam_hw.write(ADDR_SURFACETREEBUCKETS_DATA, surf_cloud_buf.physical_address)
        lidar_slam_hw.write(ADDR_INPUTTRANSFORM_DATA, leaf_sizes_buf.physical_address)
        lidar_slam_hw.write(ADDR_OUTPUTTRANSFORM_DATA, output_buf.physical_address)
        lidar_slam_hw.write(ADDR_ARRINDEXOUT_DATA, DOWNSAMPLING_MODE)
    else:
        # input corner points
        leaf_sizes = np.array([0.4, 0.4, 0.4, 0.2, 0.2, 0.2], dtype=np.float32)
        np.copyto(leaf_sizes_buf, leaf_sizes)
        lidar_slam_hw.write(ADDR_CSSIZE_DATA, ss_before_size)
        lidar_slam_hw.write(ADDR_SSSIZE_DATA, cs_before_size)
        #lidar_slam_hw.write(ADDR_SURFACETREENODES_DATA, surf_cloud_buf.physical_address) # debug port
        lidar_slam_hw.write(ADDR_SURFACETREENODES_DATA, debug_output_buf.physical_address) # debug port
        lidar_slam_hw.write(ADDR_CORNERTREENODES_DATA, surf_cloud_buf.physical_address)
        lidar_slam_hw.write(ADDR_CORNERTREEBUCKETS_DATA, corner_cloud_buf.physical_address)
        lidar_slam_hw.write(ADDR_SURFACETREEBUCKETS_DATA, corner_cloud_buf.physical_address)
        lidar_slam_hw.write(ADDR_INPUTTRANSFORM_DATA, leaf_sizes_buf.physical_address)
        lidar_slam_hw.write(ADDR_OUTPUTTRANSFORM_DATA, output_buf.physical_address)
        lidar_slam_hw.write(ADDR_ARRINDEXOUT_DATA, DOWNSAMPLING_MODE)

    # 5. Execute the kernel and measure time
    print("\nStarting hardware execution...")
    start_time = time.time()
    lidar_slam_hw.write(ADDR_AP_CTRL, 1)  # Start
    while (lidar_slam_hw.read(ADDR_AP_CTRL) & 0x2) == 0:  # Wait for done bit
        pass
    elapsed_time = time.time() - start_time
    print(f"Hardware execution time: {elapsed_time:.6f} seconds")
    
    if execute_surface:
        cs_after_size = output_buf[0]
        ss_after_size = output_buf[1]
    else: 
        cs_after_size = output_buf[1]
        ss_after_size = output_buf[0]

    print("Corner Output Size: ", cs_after_size)
    print("Surface Output Size: ", ss_after_size)

    hw_debug_output = debug_output_buf.copy()

    print("Debug Output Buf: ", hw_debug_output);

    process_debug_output(hw_debug_output, "hardware_debug_analysis.txt")

    # 6. Process and verify the results
    # The hardware has overwritten the input buffers with the output data.
    # We slice the buffers to the expected output size.
    hw_corner_output = corner_cloud_buf[:cs_after_size * POINT_COMPRESSED_MULTIPLIER].reshape(-1, POINT_COMPRESSED_MULTIPLIER)
    hw_surf_output = surf_cloud_buf[:ss_after_size * POINT_COMPRESSED_MULTIPLIER].reshape(-1, POINT_COMPRESSED_MULTIPLIER)

    golden_corner_output = corner_cloud_after_gt.reshape(-1, POINT_COMPRESSED_MULTIPLIER)
    golden_surf_output = surf_cloud_after_gt.reshape(-1, POINT_COMPRESSED_MULTIPLIER)

    print("hw_corner_output", hw_corner_output)
    print("golden_corner_output", golden_corner_output)

    print("hw_surface_output", hw_surf_output)
    print("golden_surface_output", golden_surf_output)

    corner_pass = verify_point_cloud(golden_corner_output, hw_corner_output, "Corner Cloud")
    surface_pass = verify_point_cloud(golden_surf_output, hw_surf_output, "Surface Cloud")
    #corner_pass = True
    #surface_pass = True

    # 7. Deallocate memory
    dealloc(corner_cloud_buf)
    dealloc(surf_cloud_buf)
    dealloc(leaf_sizes_buf)
    
    return elapsed_time, corner_pass, surface_pass

# Main execution block
if __name__ == "__main__":
    
    if len(sys.argv) > 1:
        bit_path_curr = sys.argv[1]
    
    # Initialize the overlay and get a handle to the IP
    lidar_slam_hw = Initialize(bit_path_curr)

    # Define the path to the downsampling input files
    folder_path = "/home/xilinx/jupyter_notebooks/lidar_slam_hls/pynq_testbench/Downsample_Inputs/single_sample_garden_ds780/"
    
    # Execute the test
    elapsed_time, corner_result, surface_result = execute_downsample_kernel(lidar_slam_hw, folder_path)
    
    # Print final summary
    print("\n" + "="*30)
    print("      DOWNSAMPLING TEST SUMMARY")
    print("="*30)
    print(f"Total Execution Time: {elapsed_time:.6f} seconds")
    print(f"Corner Cloud Verification: {'PASSED' if corner_result else 'FAILED'}")
    print(f"Surface Cloud Verification: {'PASSED' if surface_result else 'FAILED'}")
    print("="*30)
