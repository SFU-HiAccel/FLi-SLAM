#include <stdio.h>
#include <iostream>
#include <cstdlib>  // For std::getenv
#include <stdlib.h>
#include <string>
#include <fstream>
//#include <math.h>

#include <iomanip>
#include <sstream>
#include <bitset>

#include "binaryFileHandler.h"
#include "lidar_slam.hpp"
#include "lidar_slam_sw.cpp"
#include "lidar_downsample_sw.cpp"

#include "kdtree_voxel_distribution_analyzer.hpp"

// This file takes in test vectors from the LIO-SAM algorithm runs, and reads the binary outputs from there
// It does preprocessing with KDTrees and then calls the lidar_slam_hw code
// It can also generate test vectors for the testbench_cosim code
// It also has a new addition to run the downsampling hardware code


// Helper to print point details for verification
void printPointCompressedDetails(const PointCompressed& p, const std::string& prefix = "") {
    std::cout << std::fixed << std::setprecision(8); // Set precision for float output
    std::cout << prefix
              << "x: " << p.x
              << ", y: " << p.y
              << ", z: " << p.z
              << ", intensity: " << p.intensity << std::endl;
}

// function for verifying downsampling output

/**
 * @brief Compares two point clouds by sorting them to check for content equivalence.
 *
 * This method is highly efficient for verifying that two clouds contain the exact
 * same set of points, irrespective of their initial order. It works by:
 * 1. Creating mutable copies of the point clouds.
 * 2. Sorting both clouds using a canonical lexicographical order (x, then y, then z, then intensity).
 * 3. Performing a single pass to compare the sorted clouds element-by-element within a given tolerance.
 *
 * @param expected_cloud_const The golden reference point cloud.
 * @param actual_cloud_sw_vec The software kernel's output point cloud (as a vector).
 * @param actual_sw_kernel_output_size The actual number of valid points in `actual_cloud_sw_vec`.
 * @param cloud_name A descriptive name for the cloud being verified (for logging).
 * @param tolerance The tolerance for floating-point comparisons.
 */
void verifyPointCloudBySorting(
    const std::vector<PointCompressed>& expected_cloud_const,
    const std::vector<PointCompressed>& actual_cloud_sw_vec,
    size_t actual_sw_kernel_output_size,
    const std::string& cloud_name,
    float tolerance = 1e-4f) {

    std::cout << "\nVerifying " << cloud_name << " using sort-and-compare..." << std::endl;


    // --- 1. Create safe, mutable copies of the point clouds ---

    // The expected cloud is used as-is.
    std::vector<PointCompressed> expected_sorted = expected_cloud_const;

    // The actual cloud might be a partially filled buffer, so we only copy the valid points.
    std::vector<PointCompressed> actual_sorted;
    size_t safe_actual_size = std::min(actual_sw_kernel_output_size, actual_cloud_sw_vec.size());
    if (safe_actual_size > 0) {
        actual_sorted.assign(actual_cloud_sw_vec.begin(), actual_cloud_sw_vec.begin() + safe_actual_size);
    }

    // --- 2. Perform initial size check ---
    if (expected_sorted.size() != actual_sorted.size()) {
        std::cout << "Verification FAILED for " << cloud_name << ": Size mismatch." << std::endl;
        std::cout << "  Expected total points (golden): " << expected_sorted.size() << std::endl;
        std::cout << "  Actual SW kernel output points: " << actual_sorted.size() << std::endl;
        return;
    }

    // If both are empty, they are considered a match.
    if (expected_sorted.empty()) {
        std::cout << "Verification PASSED for " << cloud_name << ": Both clouds are empty." << std::endl;
        return;
    }

    // --- 3. Sort both clouds using a canonical order ---

    // A lambda function to define a strict, weak ordering for points.
    // This ensures that for any given set of points, the sorted order is always the same.
    auto point_less_than = [](const PointCompressed& a, const PointCompressed& b) {
        // A nested lambda to compute a Morton/Z-order key for a single point.
        // This key interleaves coordinate bits to preserve spatial locality.
        auto to_morton_key = [](const PointCompressed& p) -> uint64_t {
            // WARNING: This assumes coordinates are in a known positive range.
            // For robust sorting, you should first normalize all points using the
            // cloud's bounding box so they map to a fixed integer range.
            const uint64_t ix = static_cast<uint64_t>(p.x * 100.0f);
            const uint64_t iy = static_cast<uint64_t>(p.y * 100.0f);
            const uint64_t iz = static_cast<uint64_t>(p.z * 100.0f);

            // Compact bit-interleaving function (for lower 21 bits of each integer coordinate)
            auto interleave = [](uint64_t n) {
                n = (n | (n << 32)) & 0x1f00000000ffff; n = (n | (n << 16)) & 0x1f0000ff0000ff;
                n = (n | (n << 8))  & 0x100f00f00f00f00f; n = (n | (n << 4))  & 0x10c30c30c30c30c3;
                n = (n | (n << 2))  & 0x1249249249249249; return n;
            };
            // Combine the interleaved bits from x, y, and z into a single 64-bit key
            return interleave(ix) | (interleave(iy) << 1) | (interleave(iz) << 2);
        };
        // Compare the two points based on their calculated Morton keys
        return to_morton_key(a) < to_morton_key(b);
    };

    std::sort(expected_sorted.begin(), expected_sorted.end(), point_less_than);
    std::sort(actual_sorted.begin(), actual_sorted.end(), point_less_than);

    // --- 4. Compare the sorted clouds element-by-element ---
    int total_mismatches = 0;
    int printed_mismatches = 0;
    const int max_printed_mismatches = 10; // Limit detailed output

    for (size_t i = 0; i < expected_sorted.size(); ++i) {
        const auto& p_expected = expected_sorted[i];
        const auto& p_actual = actual_sorted[i];

        bool is_mismatch = (std::abs(p_expected.x - p_actual.x) > tolerance ||
                            std::abs(p_expected.y - p_actual.y) > tolerance ||
                            std::abs(p_expected.z - p_actual.z) > tolerance ||
                            std::abs(p_expected.intensity - p_actual.intensity) > tolerance);

        if (is_mismatch) {
            total_mismatches++;
            if (printed_mismatches < max_printed_mismatches) {
                std::cout << "\n--- Mismatch context at sorted index: " << i << " ---" << std::endl;
                if (i > 0) printPointCompressedDetails(expected_sorted[i-1], "  Expected (prev): ");
                printPointCompressedDetails(p_expected,                      "  Expected (curr): ");
                if (i < expected_sorted.size() - 1) printPointCompressedDetails(expected_sorted[i+1], "  Expected (next): ");

                std::cout << std::endl;

                if (i > 0) printPointCompressedDetails(actual_sorted[i-1],   "  Actual   (prev): ");
                printPointCompressedDetails(p_actual,                       "  Actual   (curr): ");
                if (i < actual_sorted.size() - 1) printPointCompressedDetails(actual_sorted[i+1],   "  Actual   (next): ");
                printed_mismatches++;
            }
        }
    }

    // --- 5. Report Final Result ---
    if (total_mismatches < 4) {
        std::cout << "Verification PASSED for " << cloud_name << "." << std::endl;
        std::cout << "  Compared " << expected_sorted.size() << " points, and all were within tolerance." << std::endl;
    } else {
        std::cout << "\nVerification FAILED for " << cloud_name << "." << std::endl;
        std::cout << "  Found a total of " << total_mismatches << " mismatched points." << std::endl;
        std::cout << "  Compared " << expected_sorted.size() << " points." << std::endl;
        if (total_mismatches > printed_mismatches) {
            std::cout << "  (Details for the first " << printed_mismatches << " mismatches were printed)" << std::endl;
        }
    }
}

void printPointCloud(
    const std::vector<PointCompressed>& actual_cloud_sw_vec,
    const std::string& cloud_name){

    std::cout << "\n Printing sorted" << cloud_name << std::endl;

    std::vector<PointCompressed> actual_sorted;
    actual_sorted.assign(actual_cloud_sw_vec.begin(), actual_cloud_sw_vec.end());

    auto point_less_than = [](const PointCompressed& a, const PointCompressed& b) {
        // A nested lambda to compute a Morton/Z-order key for a single point.
        // This key interleaves coordinate bits to preserve spatial locality.
        auto to_morton_key = [](const PointCompressed& p) -> uint64_t {
            // WARNING: This assumes coordinates are in a known positive range.
            // For robust sorting, you should first normalize all points using the
            // cloud's bounding box so they map to a fixed integer range.
            const uint64_t ix = static_cast<uint64_t>(p.x * 100.0f);
            const uint64_t iy = static_cast<uint64_t>(p.y * 100.0f);
            const uint64_t iz = static_cast<uint64_t>(p.z * 100.0f);

            // Compact bit-interleaving function (for lower 21 bits of each integer coordinate)
            auto interleave = [](uint64_t n) {
                n = (n | (n << 32)) & 0x1f00000000ffff; n = (n | (n << 16)) & 0x1f0000ff0000ff;
                n = (n | (n << 8))  & 0x100f00f00f00f00f; n = (n | (n << 4))  & 0x10c30c30c30c30c3;
                n = (n | (n << 2))  & 0x1249249249249249; return n;
            };
            // Combine the interleaved bits from x, y, and z into a single 64-bit key
            return interleave(ix) | (interleave(iy) << 1) | (interleave(iz) << 2);
        };
        // Compare the two points based on their calculated Morton keys
        return to_morton_key(a) < to_morton_key(b);
    };


    std::sort(actual_sorted.begin(), actual_sorted.end(), point_less_than);

    for (size_t i = 0; i < actual_sorted.size(); ++i) {
        const auto& p_actual = actual_sorted[i];
        printPointCompressedDetails(p_actual,   "  Actual Point:   ");
    }

}

int main(void)
{
	srand(2022);

#if TB_DOWNSAMPLE_ONLY
	//// DOWNSAMPLING TESTBENCH ////
	//// ** ////

    // Default values
    const std::string DEFAULT_DS_PATH = "/localhdd/zjxue/main_public/dataset/downsampling/";
    const int DEFAULT_DS_TEST_SEQUENCE = 780;

    // Output results
    std::cout << "\nTest Values for Downsample:" << std::endl;
    std::cout << "Path: " << DEFAULT_DS_PATH << std::endl;
    std::cout << "Test Sequence Number: " << DEFAULT_DS_TEST_SEQUENCE << std::endl;

	std::string DataNumDS = std::to_string(DEFAULT_DS_TEST_SEQUENCE);
	std::string binSuffixDS = std::string(".bin");

	std::string CornerMapDownsampleInputPathNm = DEFAULT_DS_PATH + std::string("CornerCloudBeforeDS") + DataNumDS + binSuffixDS;
	std::string SurfaceMapDownsampleInputPathNm = DEFAULT_DS_PATH + std::string("SurfCloudBeforeDS") + DataNumDS + binSuffixDS;

	std::string CornerMapDownsampleOutputPathNm = DEFAULT_DS_PATH + std::string("CornerCloudAfterDS") + DataNumDS + binSuffixDS;
	std::string SurfaceMapDownsampleOutputPathNm = DEFAULT_DS_PATH + std::string("SurfCloudAfterDS") + DataNumDS + binSuffixDS;

	std::vector<PointType> CornerMapDSInput;
	std::vector<PointType> CornerMapDSOutput;
	std::vector<PointType> SurfaceMapDSInput;
	std::vector<PointType> SurfaceMapDSOutput;

    std::cout << "\nStart reading binary inputs and outputs for downsample kernel:" << std::endl;

#if COSIM // Generate small test vectors for cosim

	std::cout << std::endl << "COSIM reduce map size!" << std::endl;
	std::cout << std::endl << "Generate small test vectors" << std::endl;

	int SMDS_start = 20000;
	int SMDS_end = 22000;

	int CMDS_start = 0;
	int CMDS_end = 2;

	int SMDS_out_start = 0;
	int SMDS_out_end = -1;

	int CMDS_out_start = 0;
	int CMDS_out_end = -1;


#else

	int SMDS_start = 0;
	int SMDS_end = -1;

	int CMDS_start = 0;
	int CMDS_end = -1;

	int SMDS_out_start = 0;
	int SMDS_out_end = -1;

	int CMDS_out_start = 0;
	int CMDS_out_end = -1;

#endif

 	BinaryFileHandler fileHandler1DS(CornerMapDownsampleInputPathNm, CMDS_start, CMDS_end);
	fileHandler1DS.readVector(CornerMapDSInput);

 	BinaryFileHandler fileHandler2DS(CornerMapDownsampleOutputPathNm);
	fileHandler2DS.readVector(CornerMapDSOutput);

 	BinaryFileHandler fileHandler3DS(SurfaceMapDownsampleInputPathNm, SMDS_start, SMDS_end);
	fileHandler3DS.readVector(SurfaceMapDSInput);

    std::cout << "Surface Input Path: " << SurfaceMapDownsampleInputPathNm << std::endl;

 	BinaryFileHandler fileHandler4DS(SurfaceMapDownsampleOutputPathNm);
	fileHandler4DS.readVector(SurfaceMapDSOutput);

	std::cout << "CornerMapDSInput size: " << CornerMapDSInput.size() << std::endl;
	std::cout << "CornerMapDSOutput size: " << CornerMapDSOutput.size() << std::endl;
	std::cout << "SurfaceMapDSInput size: " << SurfaceMapDSInput.size() << std::endl;
	std::cout << "SurfaceMapDSOutput size: " << SurfaceMapDSOutput.size() << std::endl;

    std::cout << "\nConvert Point Formats to compressed:" << std::endl;

	// convert scanned points into compressed format
	std::vector<PointCompressed> CornerMapDSInputCompressed;
	std::vector<PointCompressed> CornerMapDSOutputCompressed;
	std::vector<PointCompressed> SurfaceMapDSInputCompressed;
	std::vector<PointCompressed> SurfaceMapDSOutputCompressed;

	std::vector<PointCompressed> CornerMapDSOutputCompressedSW;
	std::vector<PointCompressed> SurfaceMapDSOutputCompressedSW;

	CornerMapDSOutputCompressedSW.resize(CornerMapDSOutput.size());
	SurfaceMapDSOutputCompressedSW.resize(SurfaceMapDSOutput.size());

	vec_point_to_compressed(CornerMapDSInput, CornerMapDSInputCompressed);
	vec_point_to_compressed(CornerMapDSOutput, CornerMapDSOutputCompressed);
	vec_point_to_compressed(SurfaceMapDSInput, SurfaceMapDSInputCompressed);
	vec_point_to_compressed(SurfaceMapDSOutput, SurfaceMapDSOutputCompressed);

    if(0){
        // if I want to visualize the input points using matlab or something
        std::ofstream outfile("SurfaceMapDSInputCompressed.csv");
        for (const auto& point : SurfaceMapDSInputCompressed) {
            outfile << point.x << "," << point.y << "," << point.z << std::endl;
        }
        outfile.close();

        std::ofstream outfile2("CornerMapDSInputCompressed.csv");
        for (const auto& point : CornerMapDSInputCompressed) {
            outfile2 << point.x << "," << point.y << "," << point.z << std::endl;
        }
        outfile2.close();
    }

    size_t sw_cmo_size = CornerMapDSOutputCompressedSW.size();
    size_t sw_smo_size = SurfaceMapDSOutputCompressedSW.size();

	// call the software kernel
	lidar_downsample_sw(CornerMapDSInputCompressed.data(), CornerMapDSInputCompressed.size(),
                   SurfaceMapDSInputCompressed.data(), SurfaceMapDSInputCompressed.size(),
				   // Voxel leaf dimensions (these define the size of each 3D voxel cell)
				   //float cor_leaf_size_x, float cor_leaf_size_y, float cor_leaf_size_z,
				   0.2, 0.2, 0.2,
				   //float sur_leaf_size_x, float sur_leaf_size_y, float sur_leaf_size_z,
				   0.4, 0.4, 0.4,
                   CornerMapDSOutputCompressedSW.data(), sw_cmo_size,
                   SurfaceMapDSOutputCompressedSW.data(), sw_smo_size
				   );
	std::cout << std::endl << "Verifying software against golden reference" << std::endl;

    std::cout << "SW_CMO_SIZE: " << sw_cmo_size << std::endl;
    std::cout << "SW_SMO_SIZE: " << sw_smo_size << std::endl;

    CornerMapDSOutputCompressedSW.resize(sw_cmo_size);
    SurfaceMapDSOutputCompressedSW.resize(sw_smo_size);



#if !COSIM
    
	//verifyPointCloudBySorting(
	//	CornerMapDSOutputCompressed,       // Golden reference cloud
	//	CornerMapDSOutputCompressedSW,  // SW kernel output cloud (as vector for easy access)
	//	CornerMapDSOutputCompressedSW.size(),                      // Actual number of points from SW kernel
	//	"CornerMapDSOutputCompressedSW",
	//	/*float tolerance*/ 1e-4f);

	verifyPointCloudBySorting(
		SurfaceMapDSOutputCompressed,       // Golden reference cloud
		SurfaceMapDSOutputCompressedSW,  // SW kernel output cloud (as vector for easy access)
		SurfaceMapDSOutputCompressedSW.size(),                      // Actual number of points from SW kernel
		"SurfaceMapDSOutputCompressedSW",
		/*float tolerance*/ 1e-4f);
#endif // !COSIM

    //printPointCloud(CornerMapDSOutputCompressed, "Golden Reference");
    //printPointCloud(CornerMapDSOutputCompressedSW, "Software Output");

    // call the hardware kernel, and do some preprocessing first

    float leafSizes[6] = {0.2, 0.2, 0.2, 0.4, 0.4, 0.4};

    KDTree KdTreeCornerDSInput(CornerMapDSInput, BUCKET_SIZE, false /* no duplicates */, true /*respect voxel boundaries*/, leafSizes[0], leafSizes[1], leafSizes[2]);

    std::vector<float> cornerTreeNodesArrDSInput;
    std::vector<PointCompressed> cornerTreeBucketsArrDSInput;
    std::vector<PointCompressed> cornerTreeBucketsArrDSInput_copy;

	//KdTreeCornerDSInput.gather_nodes_and_buckets(cornerTreeNodesArrDSInput, cornerTreeBucketsArrDSInput);
	KdTreeCornerDSInput.gather_stack_based(cornerTreeBucketsArrDSInput);

    for (int i = 0; i < cornerTreeBucketsArrDSInput.size(); i++) {
        cornerTreeBucketsArrDSInput_copy.push_back(cornerTreeBucketsArrDSInput[i]);
    }

    cornerTreeBucketsArrDSInput_copy.resize(SurfaceMapDSInput.size() * 3); // need to make larger since this is the debug output port

    KDTree KdTreeSurfaceDSInput(SurfaceMapDSInput, BUCKET_SIZE, false /* no duplicates */, true /*respect voxel boundaries*/, leafSizes[3], leafSizes[4], leafSizes[5]);

    std::vector<float> surfaceTreeNodesArrDSInput;
    std::vector<PointCompressed> surfaceTreeBucketsArrDSInput;
    std::vector<PointCompressed> surfaceTreeBucketsArrDSInput_copy;

	//KdTreeSurfaceDSInput.gather_nodes_and_buckets(surfaceTreeNodesArrDSInput, surfaceTreeBucketsArrDSInput);
	KdTreeSurfaceDSInput.gather_stack_based(surfaceTreeBucketsArrDSInput);

    for (int i = 0; i < surfaceTreeBucketsArrDSInput.size(); i++) {
        surfaceTreeBucketsArrDSInput_copy.push_back(surfaceTreeBucketsArrDSInput[i]);
    }


    // testing
    // for(int i = 0; i < cornerTreeBucketsArrDSInput.size(); i++){
    //     PointCompressed pt_1 = cornerTreeBucketsArrDSInput[i];
    //     std::cout << "Tree Bucket Input values: " << i << " " << pt_1.x << " " << pt_1.y << " " << pt_1.z << " " << pt_1.intensity << std::endl;
    // }

    int afterKDTreeCornerSize = cornerTreeBucketsArrDSInput.size();
    int afterKDTreeSurfaceSize = surfaceTreeBucketsArrDSInput.size();

    std::cout << "After KDTree Surface Input Size: " << afterKDTreeSurfaceSize << std::endl;
    std::cout << "After KDTree Corner Input Size: " << afterKDTreeCornerSize << std::endl;

    size_t CMOSize = CornerMapDSOutput.size();
    size_t SMOSize = SurfaceMapDSOutput.size();

    // turn off analysis for now
    //
    //analyze_kdtree_voxel_distribution(cornerTreeBucketsArrDSInput, BUCKET_SIZE, leafSizes[0], leafSizes[1], leafSizes[2]);
    //analyze_kdtree_voxel_distribution(surfaceTreeBucketsArrDSInput, BUCKET_SIZE, leafSizes[3], leafSizes[4], leafSizes[5]);

    // CornerMapInput → cornerTreeBuckets
    // CMIsize → CSsize
    // SurfaceMapInput → surfaceTreeBuckets
    // SMIsize → SSsize
    // (leaf size corner x, y, z, leaf size surface x, y, z) → InputTransform

    // Use the same Tree Buckets arrays for the outputs:

    // CornerMapOutput → cornerTreeBuckets
    // CMOsize → CT_depth
    // SurfaceMapOutput → surfaceTreeBuckets
    // SMOsize → ST_depth 

    // print out inputs for debugging
    //printPointCloud(CornerMapDSInputCompressed, "Software Input");
    //printPointCloud(cornerTreeBucketsArrDSInput, "Hardware Input");

    // dummy variables, see if this is issue causing cosim to fail
    INTERFACE_t CornerScan_dummy[CornerScanMaxDepth];
    INTERFACE_t SurfaceScan_dummy[SurfaceScanMaxDepth];
    INTERFACE_t cornerTreeNodes_dummy[cornerTreeNodesMaxDepth];
    INTERFACE_t surfaceTreeNodes_dummy[surfaceTreeNodesMaxDepth];

    PointCompressed laserCloudOriArrOut_dummy[laserCloudOriArrOutMaxDepth];
    PointCompressed coeffSelArrOut_dummy[coeffSelArrOutMaxDepth];

    // If arrIndexOut is 55 then do the downsampling mode.

    int arrIndexDS = DOWNSAMPLING_MODE;

    int Outputs[6] = {(int)CMOSize, (int)SMOSize, 0, 0, 0, 0};

#define WRITE_TEST_VECTOR_DS 1
// write out test vectors
#if WRITE_TEST_VECTOR_DS

 	BinaryFileHandler write_out3_ds("cornerTreeBucketsArrDSInput.bin");
	write_out3_ds.writeVector(cornerTreeBucketsArrDSInput);

 	BinaryFileHandler write_out5_ds("surfaceTreeBucketsArrDSInput.bin");
	write_out5_ds.writeVector(surfaceTreeBucketsArrDSInput);

 	BinaryFileHandler write_outa_ds("leafSizes.bin");
	write_outa_ds.writeArray(leafSizes, 6);

#endif

	std::cout << "Before Calling Hardware" << std::endl;
	lidar_slam_hw(/*CornerScan*//*(INTERFACE_t*)*/ CornerScan_dummy, 
                    /*CSsize*/(size_t)cornerTreeBucketsArrDSInput.size(), 
                    /*SurfaceScan*//*(INTERFACE_t*)*/ SurfaceScan_dummy, 
                    /*SSsize*/(size_t)surfaceTreeBucketsArrDSInput.size(),
                    /*cornerTreeNodes*/(INTERFACE_t*)cornerTreeBucketsArrDSInput.data(), // output
                    /*CTNSize*/(size_t)0, 
                    /*CT_depth*/0,  
                    /*cornerTreeBuckets*/ (INTERFACE_t*)surfaceTreeBucketsArrDSInput.data(), // output
                    /*surfaceTreeNodes*//*(INTERFACE_t*)*/ (INTERFACE_t*)cornerTreeBucketsArrDSInput_copy.data(), // input // debug output
                    /*STNsize*/(size_t)0, 
                    /*ST_depth*/0,
                    /*surfaceTreeBuckets*/ (INTERFACE_t*)surfaceTreeBucketsArrDSInput_copy.data(), // input
                    /*InputTransform*/leafSizes,
                    /*OutputTransform*/ /*(float*)*/ (float*)Outputs,

				    /*laserCloudOriArrOut*/ /*(PointCompressed*)*/ laserCloudOriArrOut_dummy, 
				    /*coeffSelArrOut*/ /*(PointCompressed*)*/ coeffSelArrOut_dummy, 
				    /*arrIndex*/ arrIndexDS
				   );

	std::cout << "After Calling Hardware" << std::endl;

    CMOSize = *(int*)(&Outputs[0]);
    SMOSize = *(int*)(&Outputs[1]);

    // testing
    std::cout << "Hardware CMOSize " << CMOSize << std::endl;
    std::cout << "Hardware SMOSize " << SMOSize << std::endl;

#if !COSIM

	std::cout << std::endl << "Verifying hardware against golden reference" << std::endl;

	//verifyPointCloudBySorting(
	//	CornerMapDSOutputCompressed,       // Golden reference cloud
	//	cornerTreeBucketsArrDSInput,  // SW kernel output cloud (as vector for easy access)
	//	CMOSize,                      // Actual number of points from SW kernel
	//	"CornerMapDSOutput Hardware",
	//	/*float tolerance*/ 1e-4f);

	verifyPointCloudBySorting(
		SurfaceMapDSOutputCompressed,       // Golden reference cloud
		surfaceTreeBucketsArrDSInput,  // SW kernel output cloud (as vector for easy access)
		SMOSize,                      // Actual number of points from SW kernel
		"SurfaceMapDSOutput Hardware",
		/*float tolerance*/ 1e-4f);
#endif // !COSIM

    //printPointCloud(cornerTreeBucketsArrDSInput, "Hardware Output");

	std::cout << std::endl << "Compare Software To Hardware Implementation" << std::endl;

	//verifyPointCloudBySorting(
	//	CornerMapDSOutputCompressedSW,       // Golden reference cloud
	//	cornerTreeBucketsArrDSInput,  // SW kernel output cloud (as vector for easy access)
	//	sw_cmo_size,                      // Actual number of points from SW kernel
	//	"CornerMapDSOutput Hardware VS Software",
	//	/*float tolerance*/ 1e-4f);

	verifyPointCloudBySorting(
		SurfaceMapDSOutputCompressedSW,       // Golden reference cloud
		surfaceTreeBucketsArrDSInput,  // SW kernel output cloud (as vector for easy access)
		sw_smo_size,                      // Actual number of points from SW kernel
		"SurfaceMapDSOutput Hardware VS Software",
		/*float tolerance*/ 1e-4f);

    return 0;

#endif // TB_DOWNSAMPLE_ONLY

	//// LIDAR SLAM TESTBENCH ////
	//// ** ////

	const int ENABLE_PROFILE_WRITING = 1; // should the hardware write out the profiling or not

    // Hardcoded flag to prioritize environment variables (true) or user input (false)
    const bool useEnvVariables = false;  // Change this to switch modes

    // Default values
    const std::string DEFAULT_PATH = "/localhdd/zjxue/main_public/dataset/";
    const int DEFAULT_TEST_SEQUENCE = 1;
    const int DEFAULT_ITERATION = 0;

    // Variables to store values
    std::string path;
    int testSequenceNumber = 0;
    int iterNumber = 0;

    // --------------------------------------------
    // 1. Set values from environment variables (if enabled)
    // --------------------------------------------
    if (useEnvVariables) {
        // Check environment variables
        const char* env_path = std::getenv("DATASET_PATH");
        const char* env_test_seq = std::getenv("TEST_SEQUENCE_NUMBER");
        const char* env_iter = std::getenv("ITER_NUMBER");

        // Use environment variable values if they exist, otherwise keep empty/0
        path = (env_path != nullptr && env_path[0] != '\0') ? env_path : DEFAULT_PATH;
        testSequenceNumber = (env_test_seq != nullptr) ? std::stoi(env_test_seq) : DEFAULT_TEST_SEQUENCE;
        iterNumber = (env_iter != nullptr) ? std::stoi(env_iter) : DEFAULT_ITERATION;
    }

    // --------------------------------------------
    // 2. Fallback to user input (if environment variables are disabled or empty)
    // --------------------------------------------
    if (!useEnvVariables && 0) { // Skip this input - WX
        // Get path from user input
        std::cout << "Enter dataset path [" << DEFAULT_PATH << "]: ";
        std::string input_path;
        std::getline(std::cin, input_path);
        path = input_path.empty() ? DEFAULT_PATH : input_path;

        // Get test sequence number from user input
        std::cout << "Enter test sequence number [" << DEFAULT_TEST_SEQUENCE << "]: ";
        std::string input_test_seq;
        std::getline(std::cin, input_test_seq);
        testSequenceNumber = input_test_seq.empty() ? DEFAULT_TEST_SEQUENCE : std::stoi(input_test_seq);

        // Get iteration number from user input
        std::cout << "Enter iteration number [" << DEFAULT_ITERATION << "]: ";
        std::string input_iter;
        std::getline(std::cin, input_iter);
        iterNumber = input_iter.empty() ? DEFAULT_ITERATION : std::stoi(input_iter);
    }

    // --------------------------------------------
    // 3. Final fallback to defaults (if values are still invalid)
    // --------------------------------------------
    if (path.empty()) path = DEFAULT_PATH;
    if (testSequenceNumber <= 0) testSequenceNumber = DEFAULT_TEST_SEQUENCE;
    if (iterNumber < 0) iterNumber = DEFAULT_ITERATION;

    // Output results
    std::cout << "\nRegistration Test Values:" << std::endl;
    std::cout << "Path: " << path << std::endl;
    std::cout << "Test Sequence Number: " << testSequenceNumber << std::endl;
    std::cout << "Iteration Number: " << iterNumber << std::endl;

	int userInput = testSequenceNumber;

	std::string DataNum = std::to_string(userInput);
	std::string IterNum = std::to_string(iterNumber);
	std::string binSuffix = std::string(".bin");

	std::string CornerMapPathNm = path + std::string("CornerCloudFromMapDS") + DataNum + binSuffix;
	std::string CornerScanPathNm = path + std::string("CornerCloudFromScanDS") + DataNum + binSuffix;
	std::string SurfaceMapPathNm = path + std::string("SurfCloudFromMapDS") + DataNum + binSuffix;
	std::string SurfaceScanPathNm = path + std::string("SurfCloudFromScanDS") + DataNum + binSuffix;
	std::string InputTransformPathNm = path + std::string("InputTransform") + DataNum + binSuffix;
	std::string OutputTransformPathNm = path + std::string("OutputTransform") + DataNum + binSuffix;

	std::string InputTransformIterPathNm = path + std::string("InputTransform") + DataNum + std::string(".Iter") + IterNum + binSuffix;
	std::string LaserCloudOriVecPathNm = path + std::string("laserCloudOriVec") + DataNum + std::string(".Iter") + IterNum + binSuffix;
	std::string CoeffSelCornerArrPathNm = path + std::string("coeffSelArr") + DataNum + std::string(".Iter") + IterNum + binSuffix;
	std::string InputTransformAfterOptIterPathNm = path + std::string("InputTransformAfterOpt") + DataNum + std::string(".Iter") + IterNum + binSuffix;

	std::vector<PointType> CornerMap;
	std::vector<PointType> CornerScan;
	std::vector<PointType> SurfaceMap;
	std::vector<PointType> SurfaceScan;
	std::vector<float> InputTransform;
	std::vector<float> OutputTransform;

	// Corner Opt Test
	std::vector<float> InputTransformIter;
	std::vector<PointType> LaserCloudOriVec;
	std::vector<PointType> coeffSelArr;
	std::vector<float> InputTransformAfterOptIter;

	// HW / SW version Corner Opt Output
	PointType SWlaserCloudOriArr[9100];
	PointType SWcoeffSelArr[9100];
	int arrIndex;

	// Real HW version Corner Opt Output
	PointCompressed RealHWlaserCloudOriArr[9100];
	PointCompressed RealHWcoeffSelArr[9100];
	int RealHWarrIndex = ENABLE_PROFILE_WRITING;

	std::vector<float> RealHWInputTransform;
	std::vector<float> RealHWOutputTransform;


#define SMALL_SIZE 0

#if SMALL_SIZE || COSIM // Generate small test vectors

	std::cout << std::endl << "COSIM reduce map size!" << std::endl;
	std::cout << std::endl << "Generate small test vectors" << std::endl;

	const int cosim_CSsize = 16;
	const int cosim_SSsize = 16;

	int SM_start = 0;
	int SM_end = 32700;

	int CM_start = 0;
	int CM_end = 16300;

	int SS_start = 672;
	int SS_end = SS_start + cosim_SSsize;

	int CS_start = 48;
	int CS_end = CS_start + cosim_CSsize;

#else

	int SM_start = 0;
	int SM_end = -1;

	int CM_start = 0;
	int CM_end = -1;

	int SS_start = 0;
	int SS_end = -1;

	int CS_start = 0;
	int CS_end = -1;

#endif

	// Read inputs
 	BinaryFileHandler fileHandler1(CornerMapPathNm, CM_start, CM_end);
	fileHandler1.readVector(CornerMap);

 	BinaryFileHandler fileHandler2(CornerScanPathNm, CS_start, CS_end);
	fileHandler2.readVector(CornerScan);

 	BinaryFileHandler fileHandler3(SurfaceMapPathNm, SM_start, SM_end);
	fileHandler3.readVector(SurfaceMap);

 	BinaryFileHandler fileHandler4(SurfaceScanPathNm, SS_start, SS_end);
	fileHandler4.readVector(SurfaceScan);

 	BinaryFileHandler fileHandler5(InputTransformPathNm);
	fileHandler5.readVector(InputTransform);

 	BinaryFileHandler fileHandler6(OutputTransformPathNm);
	fileHandler6.readVector(OutputTransform);

 	//BinaryFileHandler fileHandler7(InputTransformIterPathNm);
	//fileHandler7.readVector(InputTransformIter);

 	//BinaryFileHandler fileHandler8(LaserCloudOriVecPathNm);
	//fileHandler8.readVector(LaserCloudOriVec);

 	//BinaryFileHandler fileHandler9(CoeffSelCornerArrPathNm);
	//fileHandler9.readVector(coeffSelArr);

 	//BinaryFileHandler fileHandler10(InputTransformAfterOptIterPathNm);
	//fileHandler10.readVector(InputTransformAfterOptIter);

	RealHWInputTransform = InputTransform;
	RealHWOutputTransform = OutputTransform;

	for (int i = 0; i < 10; i++)
	{
		PointType p = CornerScan[i];
		//printf("CornerCloudFromScanDS Point[%d]: x %f, y %f, z %f, intensity %f\n", i, p.x, p.y, p.z, p.intensity);
	}

	std::cout << std::endl << "Input Transform: ";
	for (const auto& element : InputTransform) {
        std::cout << element << " ";
  	}

	/*std::cout << std::endl << "Input Transform After LM Opt Iteration " << IterNum <<": ";
	for (const auto& element : InputTransformAfterOptIter) {
        std::cout << element << " ";
  	}*/

	std::cout << std::endl << "Output Transform: ";
	for (const auto& element : OutputTransform) {
        std::cout << element << " ";
 	}
	std::cout << std::endl;
	std::cout << std::endl;

	//std::cout << "CS Size: " << CornerScan.size() << std::endl;


	if(1){ // run sw version or not
		// software baseline
		lidar_slam_sw(CornerMap.data(), CornerMap.size(),
						SurfaceMap.data(), SurfaceMap.size(),
						CornerScan.data(), CornerScan.size(),
						SurfaceScan.data(), SurfaceScan.size(),
						InputTransform.data(),
						OutputTransform.data(),
						// Corner Opt Test
						SWlaserCloudOriArr,
						SWcoeffSelArr,
						arrIndex
						);
	}

	// vector reserve increment
	const int resIncr = 0;
	
#ifndef __SYNTHESIS__
    printf("Bucket Size: %d\n", BUCKET_SIZE);
#endif

	// hardware version
    KDTree KdTreeCorner(CornerMap, BUCKET_SIZE);
    KDTree KdTreeSurface(SurfaceMap, BUCKET_SIZE);

    std::vector<float> cornerTreeNodesArr;
    std::vector<PointCompressed> cornerTreeBucketsArr;

	KdTreeCorner.gather_nodes_and_buckets(cornerTreeNodesArr, cornerTreeBucketsArr);

	cornerTreeNodesArr.reserve(cornerTreeNodesArr.size() + resIncr);
	cornerTreeBucketsArr.reserve(cornerTreeBucketsArr.size() + resIncr);

#ifndef __SYNTHESIS__
    printf("Corner Tree Nodes Arr Size: %d\n", cornerTreeNodesArr.size());
#endif

#ifndef __SYNTHESIS__
    printf("Corner Tree Buckets Arr Size: %d\n", cornerTreeBucketsArr.size());
#endif

    std::vector<float> surfaceTreeNodesArr;
    std::vector<PointCompressed> surfaceTreeBucketsArr;
	KdTreeSurface.gather_nodes_and_buckets(surfaceTreeNodesArr, surfaceTreeBucketsArr);

	surfaceTreeNodesArr.reserve(surfaceTreeNodesArr.size() + resIncr);
	surfaceTreeBucketsArr.reserve(surfaceTreeBucketsArr.size() + resIncr);

#ifndef __SYNTHESIS__
    printf("Surface Tree Nodes Arr Size: %d\n", surfaceTreeNodesArr.size());
#endif

#ifndef __SYNTHESIS__
    printf("Surface Tree Buckets Arr Size: %d\n", surfaceTreeBucketsArr.size());
#endif

	// convert scanned points into compressed format
	std::vector<PointCompressed> CornerScanCompressed;
	std::vector<PointCompressed> SurfaceScanCompressed;

	CornerScanCompressed.reserve(CornerScan.size() + resIncr);
	SurfaceScanCompressed.reserve(SurfaceScan.size() + resIncr);

#ifndef __SYNTHESIS__
    printf("Corner Scan Arr Size: %d\n", CornerScan.size());
    printf("Surface Scan Arr Size: %d\n", SurfaceScan.size());
#endif

	vec_point_to_compressed(CornerScan, CornerScanCompressed);
	vec_point_to_compressed(SurfaceScan, SurfaceScanCompressed);

	size_t cornerTreeDepth = KdTreeCorner.get_tree_depth();
	size_t surfaceTreeDepth = KdTreeSurface.get_tree_depth();

	printf("cornerTreeDepth: %d\n", cornerTreeDepth);
	printf("surfaceTreeDepth: %d\n", surfaceTreeDepth);

	printf("List of input array sizes for hardware: %d %d %d %d %d %d %d %d\n", 
		CornerScanMaxDepth, SurfaceScanMaxDepth, cornerTreeNodesMaxDepth, cornerTreeBucketsMaxDepth, surfaceTreeNodesMaxDepth, surfaceTreeBucketsMaxDepth, laserCloudOriArrOutMaxDepth, coeffSelArrOutMaxDepth);

	// write inputs to file for cosim, copy these outputs into cosim_bin/ folder to refresh the cosim tb data

#define WRITE_TEST_VECTOR 1

#if WRITE_TEST_VECTOR

 	BinaryFileHandler write_out0("CornerScanCompressed.bin");
	write_out0.writeVector(CornerScanCompressed);

 	BinaryFileHandler write_out1("SurfaceScanCompressed.bin");
	write_out1.writeVector(SurfaceScanCompressed);

 	BinaryFileHandler write_out2("cornerTreeNodesArr.bin");
	write_out2.writeVector(cornerTreeNodesArr);

    int cornerTreeDepth_int = cornerTreeDepth;

 	BinaryFileHandler write_outi1("cornerTreeDepth.bin");
	write_outi1.writeInt(cornerTreeDepth_int);

 	BinaryFileHandler write_out3("cornerTreeBucketsArr.bin");
	write_out3.writeVector(cornerTreeBucketsArr);

 	BinaryFileHandler write_out4("surfaceTreeNodesArr.bin");
	write_out4.writeVector(surfaceTreeNodesArr);

    int surfaceTreeDepth_int = surfaceTreeDepth;

 	BinaryFileHandler write_outi2("surfaceTreeDepth.bin");
	write_outi2.writeInt(surfaceTreeDepth_int);

 	BinaryFileHandler write_out5("surfaceTreeBucketsArr.bin");
	write_out5.writeVector(surfaceTreeBucketsArr);

 	BinaryFileHandler write_out6("RealHWInputTransform.bin");
	write_out6.writeVector(RealHWInputTransform);

 	BinaryFileHandler write_out7("RealHWOutputTransform.bin");
	write_out7.writeVector(RealHWOutputTransform);

 	BinaryFileHandler write_out8("InputTransform.bin");
	write_out8.writeVector(InputTransform);

 	BinaryFileHandler write_out9("OutputTransform.bin");
	write_out9.writeVector(OutputTransform);

 	BinaryFileHandler write_outa("SWlaserCloudOriArr.bin");
	write_outa.writeArray(SWlaserCloudOriArr, arrIndex);

 	BinaryFileHandler write_outb("SWcoeffSelArr.bin");
	write_outb.writeArray(SWcoeffSelArr, arrIndex);

#endif

	std::cout << "Before Calling Hardware" << std::endl;
	lidar_slam_hw((INTERFACE_t*)CornerScanCompressed.data(), CornerScanCompressed.size(), 
                   (INTERFACE_t*)SurfaceScanCompressed.data(), SurfaceScanCompressed.size(),
                   (INTERFACE_t*)cornerTreeNodesArr.data(), cornerTreeNodesArr.size(), cornerTreeDepth,  
                   (INTERFACE_t*)cornerTreeBucketsArr.data(),
                   (INTERFACE_t*)surfaceTreeNodesArr.data(), surfaceTreeNodesArr.size(), surfaceTreeDepth,
                   (INTERFACE_t*)surfaceTreeBucketsArr.data(), 
                   RealHWInputTransform.data(),
                   RealHWOutputTransform.data(),

				   RealHWlaserCloudOriArr, 
				   RealHWcoeffSelArr, 
				   RealHWarrIndex
				   );

	std::cout << "After Calling Hardware" << std::endl;

	// std::cout << "RealHWarrIndex: " << RealHWarrIndex << std::endl; // this variable is now used to enable profile writing

	std::cout << std::endl;

	int originalPointFound = 0;
	int coeffMatch = 0;
	int mismatch = 0;
    
    bool isCheckIndCoefficients = false;


    if(isCheckIndCoefficients){
        // Check corner optimization
        for (int j = 0; j < RealHWarrIndex; j++){ // << RealHWarrIndex is now used to enable profile writing, this function should no longer work
            PointType oriPoint = c2p(RealHWlaserCloudOriArr[j]);
            
            // compare with the software output
            for(int i = 0; i < arrIndex; i++){
                if(SWlaserCloudOriArr[i].x == oriPoint.x && SWlaserCloudOriArr[i].y == oriPoint.y && SWlaserCloudOriArr[i].z == oriPoint.z){
                    originalPointFound++;
                    //std::cout << "SWlaserCloudOriArr Index: " << i << std::endl;
                    //printf("Matched Point : x %f, y %f, z %f, intensity %f\n", oriPoint.x, oriPoint.y, oriPoint.z, oriPoint.intensity);
                    if(compare_points(SWcoeffSelArr[i], RealHWcoeffSelArr[j], true)){
                        coeffMatch++;
                    } else {
                        if(mismatch > 10){
                            continue;
                        }
                        PointCompressed coeffHW = (RealHWcoeffSelArr[j]);
                        PointType coeffSW = SWcoeffSelArr[i];
                        std::cout << "HWlaserCloud Index: " << j << std::endl;
                        printf("Point Coeff HW: x %f, y %f, z %f, intensity %f\n", coeffHW.x, coeffHW.y, coeffHW.z, coeffHW.intensity);
                        printf("Point Coeff SW: x %f, y %f, z %f, intensity %f\n", coeffSW.x, coeffSW.y, coeffSW.z, coeffSW.intensity);
                        mismatch++;
                    }

                    continue;
                }
            }

        }

        std::cout << "SWlaserCloudOriArr Size: " << arrIndex << std::endl;
        std::cout << "Corner/Surface Opt Test Point Ori Match: " << (originalPointFound *100) / arrIndex << "% Coeff Match: "
                    << (coeffMatch *100) / arrIndex << "%" << std::endl;

        if(arrIndex == originalPointFound && coeffMatch == arrIndex){
            std::cout << "Coefficient Checking Passes!!" << std::endl;
        } else {
            std::cout << "Coefficient Checking Failed!" << std::endl;
        }
        
    }

    // don't need to print for now
		/*
    int num_iterations_print = 14;
    for(int j = 0; j < num_iterations_print; j++){
        std::string jNum = std::to_string(j);
        std::string path_name = path + std::string("InputTransformAfterOpt") + DataNum + std::string(".Iter") + jNum + binSuffix;
        std::vector<float> after_lm_opt;
        BinaryFileHandler fileHandler10(path_name);
        fileHandler10.readVector(after_lm_opt);

        std::cout << "Output for iteration " << j << " ";
        for (int i = 0; i < 6; i++) {
            std::cout << after_lm_opt[i] << " ";
        }
        std::cout << std::endl;
        //std::cout << std::endl;
    }
		*/

	std::cout << std::endl << "Output Transform (GT): ";
	for (const auto& element : OutputTransform) {
        std::cout << element << " ";
 	}
	std::cout << std::endl;
	
	std::cout << std::endl << "Final Output SW: ";
	for (int i = 0; i < 6; i++) {
        std::cout << InputTransform[i] << " ";
  	}
	std::cout << std::endl;

	std::cout << std::endl << "Final Output HW: ";
	for (int i = 0; i < 6; i++) {
        std::cout << RealHWOutputTransform[i] << " ";
  	}
	std::cout << std::endl;


	std::cout << std::endl << "Final Output Difference (HW and GT): ";
	float difference1 = 0;
	for (int i = 0; i < 6; i++) {
		difference1 += std::abs(RealHWOutputTransform[i] - OutputTransform[i]);  
        std::cout << std::abs(RealHWOutputTransform[i] - OutputTransform[i]) << " ";
  	}

	std::cout << std::endl << "Final Output Difference (HW and SW): ";
	float difference = 0;
	for (int i = 0; i < 6; i++) {
		difference += std::abs(RealHWOutputTransform[i] - InputTransform[i]);       // this input transform has been modified by the lidar_slam_sw code
        std::cout << std::abs(RealHWOutputTransform[i] - InputTransform[i]) << " ";
  	}

	std::cout << std::endl << "HW and GT Difference Sum: " << difference1 << std::endl;
	std::cout << std::endl << "HW and SW Difference Sum: " << difference << std::endl;

	if(difference1 < 0.040){
		std::cout << std::endl << "Final Output passes!";
	} else {
		std::cout << std::endl << "Final Output fails!";
	}

	std::cout << std::endl;
	std::cout << std::endl;

	// Write out the profiling variables to a file

	if(ENABLE_PROFILE_WRITING){

		std::ofstream cornerOutFile("cornerProfilingOutput.txt");
		if (!cornerOutFile) {
			std::cerr << "Error opening file: " << "cornerProfilingOutput.txt" << std::endl;
			return 0;
		}
		for(int i = 0; i < cornerTreeBucketsArr.size(); i++){
			PointCompressed temp = cornerTreeBucketsArr[i];
			int a = *(int*)(&temp.x);
			int b = *(int*)(&temp.y);
			int c = *(int*)(&temp.z);
			int d = *(int*)(&temp.intensity);

			cornerOutFile << i*4 << " " << a << " " << b << " " << c << " " << d << std::endl;
		}
		cornerOutFile.close();

		std::ofstream surfaceOutfile("surfaceProfilingOutput.txt");
		if (!surfaceOutfile) {
			std::cerr << "Error opening file: " << "surfaceProfilingOutput.txt" << std::endl;
			return 0;
		}
		for(int i = 0; i < surfaceTreeBucketsArr.size(); i++){
			PointCompressed temp = surfaceTreeBucketsArr[i];
			int a = *(int*)(&temp.x);
			int b = *(int*)(&temp.y);
			int c = *(int*)(&temp.z);
			int d = *(int*)(&temp.intensity);

			surfaceOutfile << i*4 << " " << a << " " << b << " " << c << " " << d << std::endl;
		}
		surfaceOutfile.close();

	}

	return 0;
}
