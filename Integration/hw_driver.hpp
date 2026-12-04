#pragma once

#include <stdio.h>
#include <iostream>
#include <stdlib.h>
#include <string>
#include <sstream>
//#include <math.h>

#include "binaryFileHandler.h"
#include "points.hpp"
#include "kdtree.hpp"

#include <chrono>
#include <thread>

//using PointType = Point;

const int BUCKET_SIZE = 4096;
// change above parameter if changing the bucket size



// This file can be integrated into LIO-SAM algorithm runs, and execute the FPGA kernel
// It will create the Corner and Surface KdTrees 
// Then it will run on the FPGA kernel


void extractNumbersFromFile(
    const std::string& file_path,
    float RealHWOutputTransform[6],
    float & elapsed_time,
    float & sum_gt_diff,
    float & sum_software_diff

);

inline bool exists_test0 (const std::string& name) {
	std::ifstream f(name.c_str());
	return f.good();
}


void lidar_downsample_hw(
    std::vector<Point>& InputPoints,
    float leaf_x,
    float leaf_y,
    float leaf_z,
    std::vector<Point>& OutputPoints
) {
    const std::string flag_file_ds = "/dev/shm/binary_inputs/signal_ds.txt";
    const std::string input_file_ds = "/dev/shm/binary_inputs/DSInputCompressed.bin";
    const std::string leaf_file_ds = "/dev/shm/binary_inputs/DSLeafSizes.bin";
    const std::string output_file_ds = "/dev/shm/binary_inputs/DSOutputs.bin";

    // 1. Build Stack-Based KDTree
    KDTree tree(InputPoints, BUCKET_SIZE, /*duplicates*/ false, /*respect voxel boundaries*/true, leaf_x, leaf_y, leaf_z);

    // 2. Gather Points
    std::vector<PointCompressed> compressed_input;
    tree.gather_stack_based(compressed_input);

    // 3. Write Data to Shared Memory
    BinaryFileHandler write_input(input_file_ds);
    write_input.writeVector(compressed_input);

    std::vector<float> leaf_sizes = {leaf_x, leaf_y, leaf_z, leaf_x, leaf_y, leaf_z};
    BinaryFileHandler write_leaf(leaf_file_ds);
    write_leaf.writeVector(leaf_sizes);

    std::ofstream file(flag_file_ds);
    if (file.is_open()) {
        file.close();
    } else {
        std::cerr << "Error: Could not create downsample flag file!" << std::endl;
        return;
    }
    

    // 4. Wait for FPGA Execution via Python Script
    
    bool first_wait = true;
    while(exists_test0(flag_file_ds)){
        // if(first_wait) std::cout << "Waiting for Downsample FPGA..." << std::endl;
        first_wait = false;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    // 5. Read Output
    std::vector<PointCompressed> compressed_output;
    BinaryFileHandler read_output(output_file_ds);
    read_output.readVector(compressed_output);

    OutputPoints.clear();
    OutputPoints.reserve(compressed_output.size());
    for(const auto& p : compressed_output) {
		OutputPoints.push_back(Point(p.x, p.y, p.z, p.intensity));
    }
}


int lidar_slam_hw(
	std::vector<Point>& CornerMap,
	std::vector<Point>& CornerScan,
	std::vector<Point>& SurfaceMap,
	std::vector<Point>& SurfaceScan,
	std::vector<float>& InputTransform,
	std::vector<float>& OutputTransform
		)
{

	const std::string flag_file = "/dev/shm/binary_inputs/signal.txt";

	std::vector<float> RealHWInputTransform;
	std::vector<float> RealHWOutputTransform;

#define SMALL_SIZE 0

	RealHWInputTransform = InputTransform;
	RealHWOutputTransform = OutputTransform;

	KDTree KdTreeCorner(CornerMap, BUCKET_SIZE);
	std::vector<float> cornerTreeNodesArr;
	std::vector<PointCompressed> cornerTreeBucketsArr;
	KdTreeCorner.gather_nodes_and_buckets(cornerTreeNodesArr, cornerTreeBucketsArr);

	KDTree KdTreeSurface(SurfaceMap, BUCKET_SIZE);
	std::vector<float> surfaceTreeNodesArr;
	std::vector<PointCompressed> surfaceTreeBucketsArr;
	KdTreeSurface.gather_nodes_and_buckets(surfaceTreeNodesArr, surfaceTreeBucketsArr);

	std::vector<PointCompressed> CornerScanCompressed;
	std::vector<PointCompressed> SurfaceScanCompressed;
	vec_point_to_compressed(CornerScan, CornerScanCompressed);
	vec_point_to_compressed(SurfaceScan, SurfaceScanCompressed);

	int cornerTreeDepth = KdTreeCorner.get_tree_depth();
	int surfaceTreeDepth = KdTreeSurface.get_tree_depth();

	// write inputs to file for starting the execution

#define WRITE_TEST_VECTOR 1

#if WRITE_TEST_VECTOR

 	BinaryFileHandler write_out0("/dev/shm/binary_inputs/CornerScanCompressed.bin");
	write_out0.writeVector(CornerScanCompressed);

 	BinaryFileHandler write_out1("/dev/shm/binary_inputs/SurfaceScanCompressed.bin");
	write_out1.writeVector(SurfaceScanCompressed);

 	BinaryFileHandler write_out2("/dev/shm/binary_inputs/cornerTreeNodesArr.bin");
	write_out2.writeVector(cornerTreeNodesArr);

 	BinaryFileHandler write_outi1("/dev/shm/binary_inputs/cornerTreeDepth.bin");
	write_outi1.writeInt(cornerTreeDepth);

 	BinaryFileHandler write_out3("/dev/shm/binary_inputs/cornerTreeBucketsArr.bin");
	write_out3.writeVector(cornerTreeBucketsArr);

 	BinaryFileHandler write_out4("/dev/shm/binary_inputs/surfaceTreeNodesArr.bin");
	write_out4.writeVector(surfaceTreeNodesArr);

 	BinaryFileHandler write_outi2("/dev/shm/binary_inputs/surfaceTreeDepth.bin");
	write_outi2.writeInt(surfaceTreeDepth);

 	BinaryFileHandler write_out5("/dev/shm/binary_inputs/surfaceTreeBucketsArr.bin");
	write_out5.writeVector(surfaceTreeBucketsArr);

 	BinaryFileHandler write_out6("/dev/shm/binary_inputs/RealHWInputTransform.bin");
	write_out6.writeVector(RealHWInputTransform);

 	BinaryFileHandler write_out7("/dev/shm/binary_inputs/RealHWOutputTransform.bin");
	write_out7.writeVector(RealHWOutputTransform);

 	BinaryFileHandler write_out8("/dev/shm/binary_inputs/InputTransform.bin");
	write_out8.writeVector(InputTransform);

 	BinaryFileHandler write_out9("/dev/shm/binary_inputs/OutputTransform.bin");
	write_out9.writeVector(OutputTransform);

	
	// Create an empty file (or overwrite if it already exists)
    	std::ofstream file(flag_file);
    
    	// Check if the file is successfully created/opened
    	if (file.is_open()) {
        	//std::cout << "Flag file '" << flag_file << "' created successfully!" << std::endl;
        	file.close();  // Close the file after creation
    	} else {
        	std::cerr << "Error: Could not create the flag file!" << std::endl;
    	}

#endif

	bool first = true;	

	while(exists_test0(flag_file)){
		//if(first) std::cout << "Flag file exists, waiting for python to finish processing" << std::endl;
		first = false;
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}

	float real_hw_output[6];
	float hw_elapsed_time;
	float sum_hw_gt_diff;
	float sum_hw_software_diff;
	extractNumbersFromFile("/dev/shm/binary_inputs/outputs.txt", OutputTransform.data(), hw_elapsed_time, sum_hw_gt_diff, sum_hw_software_diff);

	return 0;
}




void extractNumbersFromFile(
    const std::string& file_path,
    float RealHWOutputTransform[6],
    float & elapsed_time,
    float & sum_gt_diff,
    float & sum_software_diff

) {
    // Define arrays and floats to hold the extracted data

    float SoftwareOutputTransform[6];
    float RealHWInputTransform[6];
    float OutputTransform[6];

    // Open the file
    std::ifstream file(file_path);
    if (!file.is_open()) {
        std::cerr << "Error: Could not open file " << file_path << std::endl;
        return;
    }

    std::string line;
    int line_number = 0;
    
    // Process each line
    while (std::getline(file, line)) {
        std::stringstream ss(line);

        if (line[0] == '[') { // Lines containing arrays (vectors)
            float values[6];
            char ch;  // To consume the brackets and spaces
            ss >> ch;  // Skip the opening bracket '['
            for (int i = 0; i < 6; ++i) {
                ss >> values[i];  // Read each number into the array
            }
            
            // Assign the extracted values based on the line number
            if (line_number == 0) {
                for (int i = 0; i < 6; ++i) RealHWOutputTransform[i] = values[i];
            } else if (line_number == 4) {
                for (int i = 0; i < 6; ++i) RealHWInputTransform[i] = values[i];
            } else if (line_number == 5) {
                for (int i = 0; i < 6; ++i) SoftwareOutputTransform[i] = values[i];
            } else if (line_number == 6) {
                for (int i = 0; i < 6; ++i) OutputTransform[i] = values[i];
            }
        } else {  // Lines containing single values
            float value;
            ss >> value;

            // Assign the value based on the line number
            if (line_number == 1) {
                elapsed_time = value;
            } else if (line_number == 2) {
                sum_gt_diff = value;
            } else if (line_number == 3) {
                sum_software_diff = value;
            }
        }

        line_number++;
    }

    // Close the file
    file.close();

    // Output the extracted data to verify
    //std::cout << "RealHWOutputTransform: ";
    //for (int i = 0; i < 6; ++i) std::cout << RealHWOutputTransform[i] << " ";
    //std::cout << "\nelapsed_time: " << elapsed_time
    //          << " sum_gt_diff: " << sum_gt_diff
    //          << " sum_software_diff: " << sum_software_diff;
    //          << " RealHWInputTransform: ";
    //for (int i = 0; i < 6; ++i) std::cout << RealHWInputTransform[i] << " ";
    //std::cout << "\nSoftwareOutputTransform: ";
    //for (int i = 0; i < 6; ++i) std::cout << SoftwareOutputTransform[i] << " ";
    //std::cout << "\nOutputTransform: ";
    //for (int i = 0; i < 6; ++i) std::cout << OutputTransform[i] << " ";
    //std::cout << std::endl;
}

