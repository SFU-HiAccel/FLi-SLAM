PYNQ_3_0 = 0
PYNQ_2_5 = 1

import numpy as np
import struct
import time
from datetime import datetime
import os
import sys
import signal
import subprocess
import re

if PYNQ_3_0:
    from pynq import Overlay, allocate
if PYNQ_2_5:
    from pynq import Overlay, Xlnk

ENABLE_PROFILING = 0

bit_path_curr = "/home/xilinx/jupyter_notebooks/lidar_slam_hls/pynq_testbench/unzipped/2025-12-04_17-00-45_lidar_slam_hls_4096_4_28_2_1_1_6_8_250_MHz_ef12b68.bit/bitstream/lidar_slam_hls_4096_4_28_2_1_1_6_8_250_MHz_ef12b68.bit.bit" # quantized with downsampling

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
    ol = Overlay(bit_path)
    ol.download()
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

CornerScanCompressed = None 
SurfaceScanCompressed = None 
cornerTreeBucketsArr = None 
surfaceTreeNodesArr = None 
cornerTreeNodesArr = None 
surfaceTreeBucketsArr = None 
RealHWInputTransform = None 
RealHWOutputTransform = None 
SoftwareOutputTransform = None 
OutputTransform = None 
laserCloudOriArrOut = None
coeffSelArrOut = None


input_buf = None
leaf_buf = None
output_count_buf = None 
debug_buf = None

def allocate_all():
    global CornerScanCompressed 
    global SurfaceScanCompressed 
    global cornerTreeBucketsArr 
    global surfaceTreeNodesArr 
    global cornerTreeNodesArr 
    global surfaceTreeBucketsArr 
    global RealHWInputTransform 
    global RealHWOutputTransform 
    global SoftwareOutputTransform 
    global OutputTransform 
    global laserCloudOriArrOut
    global coeffSelArrOut


    global input_buf
    global leaf_buf
    global output_count_buf
    global debug_buf

    #Allocate buffers are the beginning, in case there are issues
    CornerScanCompressedMaxSize = 4000 * 4
    SurfaceScanCompressedMaxSize = 20000 * 4
    cornerTreeBucketsArrMaxSize = 200000 * 4
    surfaceTreeNodesArrMaxSize = 1000
    cornerTreeNodesArrMaxSize = 500
    surfaceTreeBucketsArrMaxSize = 800000 * 4
    RealHWInputTransformMaxSize = 6
    RealHWOutputTransformMaxSize = 6
    SoftwareOutputTransformMaxSize = 6
    OutputTransformMaxSize = 6


    CornerScanCompressed = alloc(shape=(CornerScanCompressedMaxSize,), dtype=np.float32)
    SurfaceScanCompressed = alloc(shape=(SurfaceScanCompressedMaxSize,), dtype=np.float32)
    cornerTreeBucketsArr = alloc(shape=(cornerTreeBucketsArrMaxSize,), dtype=np.int32)
    surfaceTreeNodesArr = alloc(shape=(surfaceTreeNodesArrMaxSize,), dtype=np.float32)
    cornerTreeNodesArr = alloc(shape=(cornerTreeNodesArrMaxSize,), dtype=np.float32)
    surfaceTreeBucketsArr = alloc(shape=(surfaceTreeBucketsArrMaxSize,), dtype=np.int32)
    RealHWInputTransform = alloc(shape=(RealHWInputTransformMaxSize,), dtype=np.float32)
    RealHWOutputTransform = alloc(shape=(RealHWOutputTransformMaxSize,), dtype=np.float32)
    SoftwareOutputTransform = alloc(shape=(SoftwareOutputTransformMaxSize,), dtype=np.float32)
    OutputTransform = alloc(shape=(OutputTransformMaxSize,), dtype=np.float32)
    # est ori size
    ori_size = 6220
    laserCloudOriArrOut = alloc(shape=(ori_size*4,), dtype=np.float32)
    coeffSelArrOut = alloc(shape=(ori_size*4,), dtype=np.float32)

    # for downsampling
    downsample_input_max_size = 800000 * 4
    debug_ds_max_size = 100000

    input_buf = alloc(shape=(downsample_input_max_size,), dtype=np.float32)
    leaf_buf = alloc(shape=(6,), dtype=np.float32)
    output_count_buf = alloc(shape=(6,), dtype=np.int32)
    debug_buf = alloc(shape=(debug_ds_max_size,), dtype=np.float32)


def execute_downsample_function(lidar_slam_hw):
    folder_name = '/dev/shm/binary_inputs/'
    
    # 1. Read Inputs
    floats_to_read, InputSize, input_data = read_array_float(folder_name + "DSInputCompressed.bin", multiplier=4)
    if input_data is None:
        print("Error reading DS inputs")
        return

    floats_to_read, _, leaf_data = read_array_float(folder_name + "DSLeafSizes.bin", multiplier=1)
    if leaf_data is None:
        print("Error reading DS leaf sizes")
        return


    DOWNSAMPLING_MODE_INDEX = 55

    # 2. Allocate Buffers
    np.copyto(input_buf[:len(input_data)], input_data)

    np.copyto(leaf_buf, leaf_data)


    # 3. Configure Registers
    lidar_slam_hw.write(ADDR_CSSIZE_DATA, InputSize)
    lidar_slam_hw.write(ADDR_SSSIZE_DATA, InputSize)
    
    lidar_slam_hw.write(ADDR_CORNERTREEBUCKETS_DATA, input_buf.physical_address)
    lidar_slam_hw.write(ADDR_SURFACETREEBUCKETS_DATA, input_buf.physical_address)
    
    lidar_slam_hw.write(ADDR_CORNERTREENODES_DATA, debug_buf.physical_address)
    lidar_slam_hw.write(ADDR_SURFACETREENODES_DATA, debug_buf.physical_address)
    
    lidar_slam_hw.write(ADDR_INPUTTRANSFORM_DATA, leaf_buf.physical_address)
    lidar_slam_hw.write(ADDR_OUTPUTTRANSFORM_DATA, output_count_buf.physical_address)
    
    lidar_slam_hw.write(ADDR_ARRINDEXOUT_DATA, DOWNSAMPLING_MODE_INDEX)

    attempts = 0

    # 4. Execute with Timing
    start_time = time.time()
    
    lidar_slam_hw.write(ADDR_AP_CTRL, 1)
    while lidar_slam_hw.read(ADDR_AP_CTRL) & 2 != 2:
        attempts += 1
        if attempts % 800000 == 0:
            exec_time = time.time() - start_time
            if exec_time > 10:
                print(f"FPGA hanging, execution time: {exec_time:.6f} s")
                lidar_slam_hw = Initialize(bit_path_curr)
                break

        
    end_time = time.time()
    fpga_exec_time = end_time - start_time
    print(f"Downsample HW Execution Time: {fpga_exec_time:.6f} s")

    # 5. Read Outputs
    out_size_0 = output_count_buf[0]
    out_size_1 = output_count_buf[1]
    final_size = max(out_size_0, out_size_1)

    # Write Output Points
    output_file = folder_name + "DSOutputs.bin"
    final_data = input_buf[:final_size * 4]
    
    with open(output_file, 'wb') as f:
        f.write(struct.pack('<Q', final_size))
        f.write(final_data.tobytes())

    # Write Timing Data (New File)
    time_file = folder_name + "DSTime.bin"
    with open(time_file, 'wb') as f:
        f.write(struct.pack('<f', fpga_exec_time))

    # 6. Cleanup


def execute_function(lidar_slam_hw):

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
    # Assign the data_array to the allocated memory
    np.copyto(CornerScanCompressed[:len(data_array)], data_array)
    print_array = CornerScanCompressed
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}, {print_array[1]}, {print_array[2]}, {print_array[3]}")

    floats_to_read, SSsize, data_array = read_array_float(folder_name + "SurfaceScanCompressed.bin", multiplier=4)
    np.copyto(SurfaceScanCompressed[:len(data_array)], data_array)
    print_array = SurfaceScanCompressed
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}, {print_array[1]}, {print_array[2]}, {print_array[3]}")

    floats_to_read, CTNsize, data_array = read_array_float(folder_name + "cornerTreeNodesArr.bin", multiplier=1)
    #np.copyto(cornerTreeNodesArr, data_array)
    for i in range(floats_to_read):
        cornerTreeNodesArr[i] = data_array[i]
    print_array = cornerTreeNodesArr
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}")

    floats_to_read, _, data_array = read_array_int(folder_name + "cornerTreeBucketsArr.bin", multiplier=4)
    np.copyto(cornerTreeBucketsArr[:len(data_array)], data_array) # this core dumps for some reason
    print_array = cornerTreeBucketsArr
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}, {print_array[1]}, {print_array[2]}, {print_array[3]}")

    floats_to_read, STNsize, data_array = read_array_float(folder_name + "surfaceTreeNodesArr.bin", multiplier=1)
    #np.copyto(surfaceTreeNodesArr, data_array)
    for i in range(floats_to_read):
        surfaceTreeNodesArr[i] = data_array[i]
    print_array = surfaceTreeNodesArr
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}")

    floats_to_read, _, data_array = read_array_int(folder_name + "surfaceTreeBucketsArr.bin", multiplier=4)
    np.copyto(surfaceTreeBucketsArr[:len(data_array)], data_array)
    print_array = surfaceTreeBucketsArr
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}, {print_array[1]}, {print_array[2]}, {print_array[3]}")

    floats_to_read, _, data_array = read_array_float(folder_name + "RealHWInputTransform.bin", multiplier=1)
    np.copyto(RealHWInputTransform, data_array)
    print_array = RealHWInputTransform
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}, {print_array[1]}, {print_array[2]}, {print_array[3]}")

    floats_to_read, _, data_array = read_array_float(folder_name + "RealHWOutputTransform.bin", multiplier=1)
    np.copyto(RealHWOutputTransform[:len(data_array)], data_array)
    print_array = RealHWOutputTransform
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}, {print_array[1]}, {print_array[2]}, {print_array[3]}")

    floats_to_read, _, data_array = read_array_float(folder_name + "InputTransform.bin", multiplier=1)
    np.copyto(SoftwareOutputTransform[:len(data_array)], data_array)
    print_array = SoftwareOutputTransform
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}, {print_array[1]}, {print_array[2]}, {print_array[3]}")

    floats_to_read, _, data_array = read_array_float(folder_name + "OutputTransform.bin", multiplier=1)
    np.copyto(OutputTransform[:len(data_array)], data_array)
    print_array = OutputTransform
    #print(f"Array shape: {print_array.shape}, values: {print_array[0]}, {print_array[1]}, {print_array[2]}, {print_array[3]}")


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
    #lidar_slam_hw.write(ADDR_LASERCLOUDORIARROUT_DATA, laserCloudOriArrOut.physical_address)
    #lidar_slam_hw.write(ADDR_COEFFSELARROUT_DATA, coeffSelArrOut.physical_address)
    lidar_slam_hw.write(ADDR_ARRINDEXOUT_DATA, arrIndexOut)
    
    start_time = time.time()
    lidar_slam_hw.write(ADDR_AP_CTRL, 1) # start
    while lidar_slam_hw.read(ADDR_AP_CTRL)&2 != 2: # wait for computation to finish
        pass
    elapsed_time = time.time() - start_time

    #print(f"Real HW Output Transform {RealHWOutputTransform}")
    #print(f"Execution time {elapsed_time}")

    software_diff = np.abs(SoftwareOutputTransform - RealHWOutputTransform)
    gt_diff = np.abs(OutputTransform - RealHWOutputTransform)

    # Sum of absolute differences
    sum_software_diff = np.sum(software_diff)
    sum_gt_diff = np.sum(gt_diff)

    #print(f"Sum of absolute differences between Software Output Transform and Real HW Output Transform: {sum_software_diff}")
    #print(f"Sum of absolute differences between GT Output Transform and Real HW Output Transform: {sum_gt_diff}")

    estimated_latency = 0
    SurfaceKNNMeanLatency = 0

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

    output_file = "/dev/shm/binary_inputs/outputs.txt"

    with open(output_file, 'w') as file:
        print(f"[{' '.join(map(str, RealHWOutputTransform))}]", file=file)     #line 1
        print(elapsed_time, file=file)              #line 2
        print(sum_gt_diff, file=file)               #line 3 etc
        print(sum_software_diff, file=file)
        print(f"[{' '.join(map(str, RealHWInputTransform))}]", file=file)
        print(f"[{' '.join(map(str, SoftwareOutputTransform))}]", file=file)
        print(f"[{' '.join(map(str, OutputTransform))}]", file=file)
        print(estimated_latency, file=file)
        print(SurfaceKNNMeanLatency, file=file)

def poll_file(default_file, lidar_slam_hw):
    ds_file = "/dev/shm/binary_inputs/signal_ds.txt"
    
    while True:
        # Check for Standard Registration Signal
        if os.path.exists(default_file):
            execute_function(lidar_slam_hw)
            try:
                os.remove(default_file)
            except FileNotFoundError:
                print("File not found", default_file)

        # Check for Downsampling Signal
        if os.path.exists(ds_file):
            execute_downsample_function(lidar_slam_hw)
            try:
                os.remove(ds_file)
            except FileNotFoundError:
                print("File not found", ds_file)

        time.sleep(0.005) 



# Example usage:
if __name__ == "__main__":
    
    # Check if a command-line argument is provided
    if len(sys.argv) > 1:
        bit_path_curr = sys.argv[1]
    else:
        bit_path_curr = bit_path_curr
    
    
    # Example usage
    lidar_slam_hw = Initialize(bit_path_curr)


    # Allocating all arrays
    allocate_all()

    # Example usage
    folder_name = '/dev/shm/binary_inputs/'

    """# Read an integer
    success, CornerTreeDepth = read_int(folder_name + 'cornerTreeDepth.bin' )
    if success:
        print(f"CornerTreeDepth read: {CornerTreeDepth}")


    # Read an integer
    success, SurfaceTreeDepth = read_int(folder_name + 'surfaceTreeDepth.bin' )
    if success:
        print(f"SurfaceTreeDepth read: {SurfaceTreeDepth}")

    # Read an array of floats
    success, CSsize, CornerScanCompressed = read_array_float(folder_name + "CornerScanCompressed.bin", multiplier=4)
    if success:
        # Print the array shape
        print(f"Array shape: {CornerScanCompressed.shape}")
        print(f"Size: {CSsize}") """

    file_to_check = "/dev/shm/binary_inputs/signal.txt"

    # start polling
    poll_file(file_to_check, lidar_slam_hw)

# Define a signal handler function
def signal_handler(signum, frame):
    print(f"Signal {signum} received. Performing cleanup...")
    # Your cleanup code here, e.g., closing files, releasing resources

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

    dealloc(input_buf)
    dealloc(leaf_buf)
    dealloc(output_count_buf)
    dealloc(debug_buf)
    print("Cleanup done. Exiting now.")
    sys.exit(0)

# Register the signal handler for SIGTERM and SIGINT
signal.signal(signal.SIGTERM, signal_handler)
signal.signal(signal.SIGINT, signal_handler)


