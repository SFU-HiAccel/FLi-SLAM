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
#include "timer.h"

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
    std::vector<Point>& OutputPoints,
    Timer& timer
) {
    const std::string flag_file_ds = "/dev/shm/binary_inputs/signal_ds.txt";
    const std::string input_file_ds = "/dev/shm/binary_inputs/DSInputCompressed.bin";
    const std::string leaf_file_ds = "/dev/shm/binary_inputs/DSLeafSizes.bin";
    const std::string output_file_ds = "/dev/shm/binary_inputs/DSOutputs.bin";
    const std::string time_file_ds = "/dev/shm/binary_inputs/DSTime.bin";

    // 1. Build Stack-Based KDTree
    timer.start("Downsample", "TreeConstruction");
    
    KDTree tree(InputPoints, BUCKET_SIZE, /*duplicates*/ false, /*respect voxel boundaries*/true, leaf_x, leaf_y, leaf_z);
    
    timer.stop();

    // 2. Gather Points
    timer.start("Downsample", "GatherStack");
    
    std::vector<PointCompressed> compressed_input;
    tree.gather_stack_based(compressed_input);
    
    timer.stop();

    // 3. Write Data to Shared Memory
    timer.start("Downsample", "WriteFiles");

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
    
    timer.stop();

    // 4. Wait for FPGA Execution via Python Script
    // We do not time this in the "Timer" object as it includes Python overhead.
    // We will read the raw FPGA time from the file later.
    
    bool first_wait = true;
    while(exists_test0(flag_file_ds)){
        // if(first_wait) std::cout << "Waiting for Downsample FPGA..." << std::endl;
        first_wait = false;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    // 5. Read Output
    timer.start("Downsample", "ReadOutput");

    std::vector<PointCompressed> compressed_output;
    BinaryFileHandler read_output(output_file_ds);
    read_output.readVector(compressed_output);

    OutputPoints.clear();
    OutputPoints.reserve(compressed_output.size());
    for(const auto& p : compressed_output) {
		OutputPoints.push_back(Point(p.x, p.y, p.z, p.intensity));
    }

    timer.stop();

    // 6. Read and Record FPGA Execution Time
    float fpga_execution_time = 0.0f;
    std::ifstream t_file(time_file_ds, std::ios::binary);
    if(t_file.is_open()){
        t_file.read(reinterpret_cast<char*>(&fpga_execution_time), sizeof(float));
        t_file.close();

        // Print the time so it is recorded in the logs
        //std::cout << "FPGA Downsample Execution Time: " << fpga_execution_time << " s" << std::endl;
        timer.log_info("FPGA Downsample Execution Time: ", double(fpga_execution_time));
    } else {
        std::cout << "Warning: Could not read FPGA timing file." << std::endl;
    }

}


int lidar_slam_hw(
	std::vector<Point>& CornerMap,
	std::vector<Point>& CornerScan,
	std::vector<Point>& SurfaceMap,
	std::vector<Point>& SurfaceScan,
	std::vector<float>& InputTransform,
	std::vector<float>& OutputTransform,
    	Timer& timerScan2MapDetail
		)
{

	const std::string flag_file = "/dev/shm/binary_inputs/signal.txt";

	std::vector<float> RealHWInputTransform;
	std::vector<float> RealHWOutputTransform;

#define SMALL_SIZE 0

	RealHWInputTransform = InputTransform;
	RealHWOutputTransform = OutputTransform;

   	auto start = std::chrono::high_resolution_clock::now();
	auto begin = start; 

	timerScan2MapDetail.start("Scan2MapDetail","ConstructKDTree");


	KDTree KdTreeCorner(CornerMap, BUCKET_SIZE);

	auto end = std::chrono::high_resolution_clock::now();
	// calculate tree building time

	std::chrono::duration<float> elapsed = end - start;
	float tree_building_time = elapsed.count();
	//printf("corner_tree_build_time %f\n", tree_building_time);


	start = std::chrono::high_resolution_clock::now();

	std::vector<float> cornerTreeNodesArr;
	std::vector<PointCompressed> cornerTreeBucketsArr;
	KdTreeCorner.gather_nodes_and_buckets(cornerTreeNodesArr, cornerTreeBucketsArr);

	end = std::chrono::high_resolution_clock::now();

	elapsed = end - start;
	tree_building_time = elapsed.count();
	//printf("corner_gather_notes_and_buckets_time %f\n", tree_building_time);


	start = std::chrono::high_resolution_clock::now();

	KDTree KdTreeSurface(SurfaceMap, BUCKET_SIZE);

	end = std::chrono::high_resolution_clock::now();
	elapsed = end - start;
	tree_building_time = elapsed.count();
	//printf("surface_tree_build_time %f\n", tree_building_time);



	start = std::chrono::high_resolution_clock::now();

	std::vector<float> surfaceTreeNodesArr;
	std::vector<PointCompressed> surfaceTreeBucketsArr;
	KdTreeSurface.gather_nodes_and_buckets(surfaceTreeNodesArr, surfaceTreeBucketsArr);

	end = std::chrono::high_resolution_clock::now();
	elapsed = end - start;
	tree_building_time = elapsed.count();
	//printf("surface_gather_nodes_and_buckets_time %f\n", tree_building_time);



	timerScan2MapDetail.stop();


	timerScan2MapDetail.start("Scan2MapDetail","Call_FPGA_Kernel");

	// convert scanned points into compressed format
	std::vector<PointCompressed> CornerScanCompressed;
	std::vector<PointCompressed> SurfaceScanCompressed;


	//Note to self, make these run in parallel
	start = std::chrono::high_resolution_clock::now();

	vec_point_to_compressed(CornerScan, CornerScanCompressed);
	vec_point_to_compressed(SurfaceScan, SurfaceScanCompressed);


	end = std::chrono::high_resolution_clock::now();
	// calculate vec_to_point time

	elapsed = end - start;
	float vec_to_point_time = elapsed.count();
	//printf("vec_to_point_time %f\n", vec_to_point_time);



	start = std::chrono::high_resolution_clock::now();


	int cornerTreeDepth = KdTreeCorner.get_tree_depth();
	int surfaceTreeDepth = KdTreeSurface.get_tree_depth();

	end = std::chrono::high_resolution_clock::now();
	// calculate vec_to_point time

	elapsed = end - start;
	float tree_depth_time = elapsed.count();
	//printf("tree_depth_time %f\n", tree_depth_time);


	//printf("cornerTreeDepth: %d, surfaceTreeDepth: %d\n", cornerTreeDepth, surfaceTreeDepth);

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

	// calculate time to call FPGA kernel
	timerScan2MapDetail.stop();

	auto end_proc = std::chrono::high_resolution_clock::now();
	// calculate overall execution time
	    
	std::chrono::duration<float> elapsed_all = end_proc - begin;
	float total_compute_time = elapsed_all.count();

	//printf("total execution time %f\n", total_compute_time);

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

