PYNQ_3_0 = 0
PYNQ_2_5 = 1

import numpy as np
import struct
import time
import sys
from datetime import datetime
import os
import subprocess
import re

if PYNQ_3_0:
    from pynq import Overlay, allocate
if PYNQ_2_5:
    from pynq import Overlay, Xlnk

bit_path_curr = "/home/xilinx/jupyter_notebooks/lidar_slam_hls/pynq_testbench/unzipped/2025-04-09_18-10-33_lidar_slam_hls_4096_4_30_1_1_6_8_200_MHz_545b53e.bit/bitstream/lidar_slam_hls_4096_4_30_1_1_6_8_200_MHz_545b53e.bit.bit"


ENABLE_PROFILING = 0

def read_int(file_name):
    try:
        with open(file_name, 'rb') as input_file:
            data = struct.unpack('<i', input_file.read(4))[0]
            return True, data
    except IOError:
        print(f"Error opening file for reading: {file_name}")
        return False, None

# use the multiplier to determine the number of floats to read for each element of that data type
def read_array_float(file_name, multiplier):
    try:
        with open(file_name, 'rb') as input_file:
            # Read the size of the array
            size_bytes = input_file.read(4)
            size = struct.unpack('<i', size_bytes)[0]

            # Skip forward 4 bytes from the current position
            input_file.seek(4, 1)

            # Read the array elements as floats
            floats_to_read = size * multiplier
            #data_format = f'<{floats_to_read}f'
            #data = struct.unpack(data_format, input_file.read(floats_to_read * struct.calcsize('<f')))

            data_bytes = input_file.read(floats_to_read * struct.calcsize('<f'))

            # Directly use np.frombuffer to create a NumPy array from the data_bytes
            data_array = np.frombuffer(data_bytes, dtype=np.float32)

            # Cannot seem to copy in this function, the return will core dump

            # Allocate memory using the alloc function
            #np_array = alloc(shape=(floats_to_read,), dtype=np.float32)

            # Assign the data_array to the allocated memory
            #np.copyto(np_array, data_array)
            #np_array[:] = np.array(data).flatten()

            #print(f"Read data from: {file_name}")
    
            return floats_to_read, size, data_array
    except IOError:
        print(f"Error opening file for reading: {file_name}")
        return None

def read_array_int(file_name, multiplier):
    try:
        with open(file_name, 'rb') as input_file:
            # Read the size of the array
            size_bytes = input_file.read(4)
            size = struct.unpack('<i', size_bytes)[0]

            # Skip forward 4 bytes from the current position
            input_file.seek(4, 1)

            # Read the array elements as ints
            ints_to_read = size * multiplier

            data_bytes = input_file.read(ints_to_read * struct.calcsize('<i'))

            # Directly use np.frombuffer to create a NumPy array from the data_bytes
            data_array = np.frombuffer(data_bytes, dtype=np.int32)

            # Cannot seem to copy in this function, the return will core dump

            # Allocate memory using the alloc function
            #np_array = alloc(shape=(floats_to_read,), dtype=np.float32)

            # Assign the data_array to the allocated memory
            #np.copyto(np_array, data_array)
            #np_array[:] = np.array(data).flatten()

            #print(f"Read data from: {file_name}")
    
            return ints_to_read, size, data_array
    except IOError:
        print(f"Error opening file for reading: {file_name}")
        return None

# Addresses for the lidar_slam_hw bitstream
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


# Initialize
xlnk = None
def Initialize(bit_path=bit_path_curr):
    if PYNQ_3_0:
        print('PYNQ 3_0')
        pass
    if PYNQ_2_5:
        #ZCU102 Only
        print('PYNQ 2_5')
        print('Initialize Xlnk')
        global xlnk
        xlnk = Xlnk()
        xlnk.xlnk_reset()
    print(f'Downloading Bitpath from {bit_path}')
    start_time = time.time()
    ol = Overlay(bit_path)
    ol.download()
    elapsed_time = time.time() - start_time
    print(f"Program Bitstream time {elapsed_time}")

    return ol.lidar_slam_hw_0

def alloc(shape, dtype=np.uint8):
    if PYNQ_3_0:
        return allocate(shape=shape, dtype=dtype)
    if PYNQ_2_5:
        return xlnk.cma_array(shape=shape, cacheable=0, dtype=dtype)

def dealloc(buffer):
    if PYNQ_3_0:
        buffer.freebuffer()
    if PYNQ_2_5:
        buffer.freebuffer()

import numpy as np

def write_array_to_file(array: np.ndarray, file_path: str, max_elements_per_line: int, ScanSize: int, TreeNodeSize: int, TreeDepth: int):
    """
    Writes elements from an array to a file. The first element in the array
    is interpreted as the total number of elements to output (not including itself).
    The rest of the elements are converted to integers and written to the file
    with a space between elements and at most max_elements_per_line per line.
    
    Parameters:
        array (np.ndarray): Input array. The first element is the count.
        file_path (str): Path to the output file.
        max_elements_per_line (int): Maximum number of elements to write per line.
    """
    
    # The first element determines the number of elements to output.
    #total_elements = struct.unpack('<i', array[0])[0]
    total_elements = array[0]
    # Ensure we don't exceed the actual array length.
    #data_to_print = array[0:total_elements+1]
    data_to_print = array[0:total_elements].tolist()

    # Add additional data from the testbench
    data_to_print.append((ScanSize))
    data_to_print.append((TreeNodeSize))
    data_to_print.append((TreeDepth))

    total_elements = total_elements + 3

    #data_to_print[0] = struct.pack('<i', total_elements)
    data_to_print[0] = (total_elements)

    print("Writing to: ", file_path, " Num Elements ", total_elements)
    
    with open(file_path, 'w') as f:
        for i in range(0, len(data_to_print), max_elements_per_line):
            # Convert each element to an integer and join them with a space.
            #line = " ".join(str( struct.unpack('<i', x)[0] ) for x in data_to_print[i:i+max_elements_per_line])
            line = " ".join(str(x) for x in data_to_print[i:i+max_elements_per_line])
            f.write(line + "\n")




def execute_kernel(lidar_slam_hw, folder_name):

    # Read an integer
    success, cornerTreeDepth = read_int(folder_name + 'cornerTreeDepth.bin')
    #if success:
    #    print(f"CornerTreeDepth read: {cornerTreeDepth}")

    # Read an integer
    success, surfaceTreeDepth = read_int(folder_name + 'surfaceTreeDepth.bin')
    #if success:
    #    print(f"SurfaceTreeDepth read: {surfaceTreeDepth}")

    # Read arrays with specified multipliers
    #success, CSsize, CornerScanCompressed = read_array_float(folder_name + "CornerScanCompressed.bin", multiplier=4) # point compressed is 4, 128 / 32 = 4
    #CornerScanCompressed = read_array_float(folder_name + "CornerScanCompressed.bin", multiplier=4) # point compressed is 4, 128 / 32 = 4
    floats_to_read, CSsize, data_array = read_array_float(folder_name + "CornerScanCompressed.bin", multiplier=4) # point compressed is 4, 128 / 32 = 4
    # Allocate memory using the alloc function
    CornerScanCompressed = alloc(shape=(floats_to_read,), dtype=np.float32)
    # Assign the data_array to the allocated memory
    np.copyto(CornerScanCompressed, data_array)
    print_array = CornerScanCompressed
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}, {print_array[1]}, {print_array[2]}, {print_array[3]}")

    floats_to_read, SSsize, data_array = read_array_float(folder_name + "SurfaceScanCompressed.bin", multiplier=4)
    SurfaceScanCompressed = alloc(shape=(floats_to_read,), dtype=np.float32)
    np.copyto(SurfaceScanCompressed, data_array)
    print_array = SurfaceScanCompressed
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}, {print_array[1]}, {print_array[2]}, {print_array[3]}")

    floats_to_read, CTNsize, data_array = read_array_float(folder_name + "cornerTreeNodesArr.bin", multiplier=1)
    cornerTreeNodesArr = alloc(shape=(floats_to_read,), dtype=np.float32)
    #np.copyto(cornerTreeNodesArr, data_array)
    for i in range(floats_to_read):
        cornerTreeNodesArr[i] = data_array[i]
    print_array = cornerTreeNodesArr
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}")

    floats_to_read, _, data_array = read_array_int(folder_name + "cornerTreeBucketsArr.bin", multiplier=4)
    cornerTreeBucketsArr = alloc(shape=(floats_to_read,), dtype=np.int32) # change to int32 for later profiling modifications
    np.copyto(cornerTreeBucketsArr, data_array) # this core dumps for some reason
    print_array = cornerTreeBucketsArr
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}, {print_array[1]}, {print_array[2]}, {print_array[3]}")

    floats_to_read, STNsize, data_array = read_array_float(folder_name + "surfaceTreeNodesArr.bin", multiplier=1)
    surfaceTreeNodesArr = alloc(shape=(floats_to_read,), dtype=np.float32)
    #np.copyto(surfaceTreeNodesArr, data_array)
    for i in range(floats_to_read):
        surfaceTreeNodesArr[i] = data_array[i]
    print_array = surfaceTreeNodesArr
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}")

    floats_to_read, _, data_array = read_array_int(folder_name + "surfaceTreeBucketsArr.bin", multiplier=4)
    surfaceTreeBucketsArr = alloc(shape=(floats_to_read,), dtype=np.int32) # change to int32 for later profiling modifications
    np.copyto(surfaceTreeBucketsArr, data_array)
    print_array = surfaceTreeBucketsArr
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}, {print_array[1]}, {print_array[2]}, {print_array[3]}")

    floats_to_read, _, data_array = read_array_float(folder_name + "RealHWInputTransform.bin", multiplier=1)
    RealHWInputTransform = alloc(shape=(floats_to_read,), dtype=np.float32)
    np.copyto(RealHWInputTransform, data_array)
    print_array = RealHWInputTransform
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}, {print_array[1]}, {print_array[2]}, {print_array[3]}")

    floats_to_read, _, data_array = read_array_float(folder_name + "RealHWOutputTransform.bin", multiplier=1)
    RealHWOutputTransform = alloc(shape=(floats_to_read,), dtype=np.float32)
    np.copyto(RealHWOutputTransform, data_array)
    print_array = RealHWOutputTransform
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}, {print_array[1]}, {print_array[2]}, {print_array[3]}")

    floats_to_read, _, data_array = read_array_float(folder_name + "InputTransform.bin", multiplier=1)
    SoftwareOutputTransform = alloc(shape=(floats_to_read,), dtype=np.float32)
    np.copyto(SoftwareOutputTransform, data_array)
    print_array = SoftwareOutputTransform
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}, {print_array[1]}, {print_array[2]}, {print_array[3]}")

    floats_to_read, _, data_array = read_array_float(folder_name + "OutputTransform.bin", multiplier=1)
    OutputTransform = alloc(shape=(floats_to_read,), dtype=np.float32)
    np.copyto(OutputTransform, data_array)
    print_array = OutputTransform
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}, {print_array[1]}, {print_array[2]}, {print_array[3]}")


    # est ori size
    ori_size = 6220
    laserCloudOriArrOut = alloc(shape=(ori_size*4,), dtype=np.float32)
    coeffSelArrOut = alloc(shape=(ori_size*4,), dtype=np.float32)
    #arrIndexOut # only an integer

    #print(f"Input Transform {RealHWInputTransform}")
    #print(f"Software Output Transform {SoftwareOutputTransform}")
    #print(f"GT Output Transform {OutputTransform}")


    """
    floats_to_read, arrIndex, data_array = read_array_float(folder_name + "SWlaserCloudOriArr.bin", multiplier=8)
    SWlaserCloudOriArr = alloc(shape=(floats_to_read,), dtype=np.float32)
    np.copyto(SWlaserCloudOriArr, data_array)

    floats_to_read, arrIndex, data_array = read_array_float(folder_name + "SWcoeffSelArr.bin", multiplier=8)
    SWcoeffSelArr = alloc(shape=(floats_to_read,), dtype=np.float32)
    np.copyto(SWcoeffSelArr, data_array)
    """
    
    global ENABLE_PROFILING

    arrIndexOut = ENABLE_PROFILING

    # Begin writing the hls kernel

    lidar_slam_hw.write(ADDR_CORNERSCAN_DATA, CornerScanCompressed.physical_address)
    lidar_slam_hw.write(ADDR_CSSIZE_DATA, CSsize)
    lidar_slam_hw.write(ADDR_SURFACESCAN_DATA, SurfaceScanCompressed.physical_address)
    lidar_slam_hw.write(ADDR_SSSIZE_DATA, SSsize)
    lidar_slam_hw.write(ADDR_CORNERTREENODES_DATA, cornerTreeNodesArr.physical_address)
    lidar_slam_hw.write(ADDR_CTNSIZE_DATA, CTNsize)
    lidar_slam_hw.write(ADDR_CT_DEPTH_DATA, cornerTreeDepth)
    lidar_slam_hw.write(ADDR_CORNERTREEBUCKETS_DATA, cornerTreeBucketsArr.physical_address)
    lidar_slam_hw.write(ADDR_SURFACETREENODES_DATA, surfaceTreeNodesArr.physical_address)
    lidar_slam_hw.write(ADDR_STNSIZE_DATA, STNsize)
    lidar_slam_hw.write(ADDR_ST_DEPTH_DATA, surfaceTreeDepth)
    lidar_slam_hw.write(ADDR_SURFACETREEBUCKETS_DATA, surfaceTreeBucketsArr.physical_address)
    lidar_slam_hw.write(ADDR_INPUTTRANSFORM_DATA, RealHWInputTransform.physical_address)
    lidar_slam_hw.write(ADDR_OUTPUTTRANSFORM_DATA, RealHWOutputTransform.physical_address)
    lidar_slam_hw.write(ADDR_LASERCLOUDORIARROUT_DATA, laserCloudOriArrOut.physical_address)
    lidar_slam_hw.write(ADDR_COEFFSELARROUT_DATA, coeffSelArrOut.physical_address)
    lidar_slam_hw.write(ADDR_ARRINDEXOUT_DATA, arrIndexOut)
    
    start_time = time.time()
    lidar_slam_hw.write(ADDR_AP_CTRL, 1) # start
    while lidar_slam_hw.read(ADDR_AP_CTRL)&2 != 2: # wait for computation to finish
        pass
    elapsed_time = time.time() - start_time

    print(f"Real HW Output Transform {RealHWOutputTransform}")
    print(f"Execution time {elapsed_time}")
    print(folder_name)

    software_diff = np.abs(SoftwareOutputTransform - RealHWOutputTransform)
    gt_diff = np.abs(OutputTransform - RealHWOutputTransform)

    # Sum of absolute differences
    sum_software_diff = np.sum(software_diff)
    sum_gt_diff = np.sum(gt_diff)

    #print(f"Sum of absolute differences between Software Output Transform and Real HW Output Transform: {sum_software_diff}")
    #print(f"Sum of absolute differences between GT Output Transform and Real HW Output Transform: {sum_gt_diff}")

    estimated_latency = 0

    percent_difference = None
    SurfaceKNNMeanLatency = None


    if ENABLE_PROFILING:
        date_str = "profile_output_" + datetime.now().strftime("%Y_%m_%d_%H_%M")
        #print(date_str)
        cornerFilePath = date_str + "/" + folder_name + "_cornerProfileOutput.txt"
        surfaceFilePath = date_str + "/" + folder_name + "_surfaceProfileOutput.txt"

        os.makedirs(os.path.dirname(cornerFilePath), exist_ok=True)
        os.makedirs(os.path.dirname(surfaceFilePath), exist_ok=True)

        write_array_to_file(array=cornerTreeBucketsArr, file_path=cornerFilePath, max_elements_per_line=10, ScanSize=CSsize, TreeNodeSize=CTNsize, TreeDepth=cornerTreeDepth)
        write_array_to_file(array=surfaceTreeBucketsArr, file_path=surfaceFilePath, max_elements_per_line=10, ScanSize=SSsize, TreeNodeSize=STNsize, TreeDepth=surfaceTreeDepth)
        #result = subprocess.run(['python3', 'profiling_latency_estimate.py', surfaceFilePath, cornerFilePath], capture_output=True, text=True)
        result = subprocess.run(['python3', 'profiling_latency_estimate.py', surfaceFilePath, cornerFilePath], stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)

        #print(result.stdout)

        #print("Estimate Latency: ", result)
        match = re.search(r'Latency time:\s*([\d\.]+)', result.stdout)
        if match:
            latency_value = match.group(1)
            print(latency_value)
            estimated_latency = float(latency_value)
            percent_difference = abs(elapsed_time - estimated_latency) / elapsed_time
        match = re.search(r'SurfaceKNN Mean:\s*([\d\.]+)', result.stdout)
        if match:
            SurfaceKNNMeanLatency = float(match.group(1))

    # Deallocate all arrays at the end
    dealloc(CornerScanCompressed)
    dealloc(SurfaceScanCompressed)
    dealloc(cornerTreeNodesArr)
    dealloc(cornerTreeBucketsArr)
    dealloc(surfaceTreeNodesArr)
    dealloc(surfaceTreeBucketsArr)
    dealloc(RealHWInputTransform)
    dealloc(RealHWOutputTransform)
    dealloc(SoftwareOutputTransform)
    dealloc(OutputTransform)

    return elapsed_time, sum_gt_diff, sum_software_diff, estimated_latency, percent_difference, SurfaceKNNMeanLatency




# Example usage:
if __name__ == "__main__":
    
    # Check if a command-line argument is provided
    if len(sys.argv) > 1:
        bit_path_curr = sys.argv[1]
    else:
        bit_path_curr = bit_path_curr
    
    
    # Example usage
    lidar_slam_hw = Initialize(bit_path_curr)

    # Example usage
    #folder_name = 'binary_inputs/'
    
    folder_names = [
	"binary_inputs2024_09_25_10_56_49_521_clarge_1233/",
	"binary_inputs2024_09_25_10_56_49_739_clarge_2465/",
	"binary_inputs2024_09_25_10_56_49_902_clarge_3697/",
	"binary_inputs2024_09_25_10_56_50_345_csmall_505/",
	"binary_inputs2024_09_25_10_56_50_594_csmall_1010/",
	"binary_inputs2024_09_25_10_56_50_796_csmall_1514/",
	"binary_inputs2024_09_25_10_56_51_232_garden_447/",
	"binary_inputs2024_09_25_10_56_51_373_garden_894/",
	"binary_inputs2024_09_25_10_56_51_582_garden_1341/",
	"binary_inputs2024_09_25_10_56_51_845_kitti_638/",
	"binary_inputs2024_09_25_10_56_52_161_kitti_1277/",
	"binary_inputs2024_09_25_10_56_52_307_kitti_1915/",
	"binary_inputs2024_09_25_10_56_52_661_park_683/",
	"binary_inputs2024_09_25_10_56_52_798_park_1366/",
	"binary_inputs2024_09_25_10_56_52_936_park_2048/",
	"binary_inputs2024_09_25_10_56_53_069_rotation_73/",
	"binary_inputs2024_09_25_10_56_53_147_rotation_145/",
	"binary_inputs2024_09_25_10_56_53_232_rotation_218/",
	"binary_inputs2024_09_25_10_56_53_619_walking_813/",
	"binary_inputs2024_09_25_10_56_53_853_walking_1625/",
	"binary_inputs2024_09_25_10_56_54_077_walking_2437/"
    ]

    results = []
    stats = []

    for fold_name in folder_names:

        elapsed_time, gt_diff, software_diff, estimated_latency, percent_difference, SurfaceKNNMeanLatency = execute_kernel(lidar_slam_hw, fold_name)
        #print(elapsed_time, gt_diff, software_diff)
        results.append((elapsed_time, float(gt_diff), float(software_diff), estimated_latency, percent_difference))
        stats.append((SurfaceKNNMeanLatency))

    print("Results: ")
    print("(elapsed_time, gt_diff, software_diff, estimated_latency, percent_difference)")
    for result in results:
        print(result)

    print("Average Latency: ", np.average([x[0] for x in results]))

    print("Average GT Diff: ", np.average([x[1] for x in results]))

