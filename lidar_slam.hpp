#ifndef _LIDAR_SLAM_HPP_
#define _LIDAR_SLAM_HPP_

#define __gmp_const const // system installed gmp has higher priority than Vitis gmp lib

//#include "hls_half.h"
#include "hls_math.h"
#include "hls_stream.h"
//#include <cmath>
//#include "kdtree.hpp"
#include "ap_int.h"
#include "ap_fixed.h"
#include <ap_float.h>


#define LOGGING 0 // csim logging for quantization debugging
		  
#define ENABLE_PRINTING 0 // for said logging to console, just disable


#ifndef __SYNTHESIS__
	#include <fstream>
	#include <iostream>
	#include <bitset>
	template<typename T>
	void log_variable(const char* varName, int line, T value) {
		#ifdef GLOBAL_ITERCOUNT
		if(iterCount != 0) return; // only log on the first iteration
		#endif
		static std::ofstream logFile("log.csv", std::ios::app);
		logFile << varName << "," << line << "," << value << std::endl;
		#if ENABLE_PRINTING
		std::cout << varName << ": " << value << std::endl;
		#endif
	}
#endif

#include "hls_code/fast_inv_sqrt.hpp"
#include "points.hpp"
#include "linear_least_squares/lls_algo.hpp"
#include "Eigen_Decomp_algo/eigen_decomp_algo.hpp"
#include "LM_Opt_MM/lm_opt_mm.hpp"

#define NO_URAM 1

using namespace std;

#define TB_DOWNSAMPLE_ONLY 0

// Start Design Parameters

//#define COSIM 1 // reduce computation for cosim, simulation time takes way too long, also change LM_Opt_MM/lm_opt_mm.hpp
#include "cosim_en.hpp"

const int BUCKET_SIZE = 4096;

#define Log2BucketSize 12


// parallel KNN query point comparison

const int CorKNNqPointSize = 4;

const int SurKNNqPointSize = 28;

const int SP_SEP = 2; // make sure SurKNNqPointSize is divisible by this number, surface pruning separation

const int CorKNN_II = 1;

const int SurKNN_II = 1;

// need Bucket Size % Prune Par Factor == 0

const int CORNER_PRUNE_PAR_FACTOR = 6;

const int SURFACE_PRUNE_PAR_FACTOR = 8;

constexpr int CORNER_PRUNE_STREAM_SIZE = (BUCKET_SIZE / CORNER_PRUNE_PAR_FACTOR ) / 2; // at max, assume only 33% of search space points remain after pruning

constexpr int SURFACE_PRUNE_STREAM_SIZE = (BUCKET_SIZE / SURFACE_PRUNE_PAR_FACTOR ) / 2;

constexpr int SP_GSIZE = (SurKNNqPointSize / SP_SEP);

// KNN Distance Calculation Precision

typedef half knn_dist_t; // Change comparison bitwidth in fetch bucket and knn if this is changed
typedef ap_int<16> KNN_INT_COMPARE_t; // needs to match bitwidth of knn dist type

// Corner / Surface Opt Precision
typedef float corner_opt_t;

typedef float surface_opt_t;

// End Design Parameters

// Start Downsampling Design Parameters

#define INCLUDE_DOWNSAMPLING 1

#define DS_HW_DEBUG_OUTPUT 0

const int DS_random_seeds[4] = {64324, 129834, 234153, 93567}; // populate same amount or greater as num tables

#if COSIM
	const int NUM_TABLES = 4; // in cosim want to test voxel list capability
#else
	const int NUM_TABLES = 4; // number of hash tables to use for cuckoo hashing
#endif

const int BIT_SPLICE_BITWIDTH = 12; // number of bits to use from x, y, and z to create the hash input

const int MAX_VOXELS_PER_BUCKET = 1024; // adjust if overflow etc

const int VOXEL_CAM_SIZE = 16; 

const int VOXEL_LIST_SIZE = 512; 

// End Downsampling Design Parameters

#define TOP 5

const int MAX_ITERATIONS = 30;

// for profiling

const int MAX_PROFILE_SIZE = 8'000; // size of surface and corner buffers to hold profiling information, increase if necessary
const int MAX_HIT_BUCKETS = 64; // for profiling only, for 4k bucket size, 64 buckets hit should be safe, need to increase if more buckets could be hit
const int MAX_CORNER_SEARCH_SPACE_STATS = 512; // estimated max pruning instances per iteration. 1000 qpts / 4 = 256, double it to be safe. Can increase both if not capturing all data
const int MAX_SURFACE_SEARCH_SPACE_STATS = 720; // -- for surface points. 10,000 qpts / 28 = 357, double it

// profiling markers
const int NUM_HIT_BUCKETS_MARKER = 2059057850; // 0x7abababa 
const int NUM_SEARCH_SPACE_PTS_MARKER = 2079259357; // 0x7beefadd
const int LM_COEFF_PTS_MARKER = 2112801534; // 0x7deecafe

#if COSIM
	#if TB_DOWNSAMPLE_ONLY
        // Code for when BOTH COSIM and TB_DOWNSAMPLE_ONLY are true
		const int CSsize_Max = 24;
		const int SSsize_Max = 48;
		#define OriArrMaxSize 400

		const int CornerTreeBucketsMaxSize = 3000;
		const int SurfaceTreeBucketsMaxSize = 9000;

		// for downsampling
		const int DownsamplingInputMaxSize = 10000;

    #else
        // Code for when COSIM is true, but TB_DOWNSAMPLE_ONLY is false
		const int CSsize_Max = 128;
		const int SSsize_Max = 256;
		#define OriArrMaxSize 400
		// const int CornerTreeBucketsMaxSize = 20000;
		// const int SurfaceTreeBucketsMaxSize = 40000;

		// // for downsampling
		// const int DownsamplingInputMaxSize = 40000;

		const int CornerTreeBucketsMaxSize = 5000;
		const int SurfaceTreeBucketsMaxSize = 10000;

		// for downsampling
		const int DownsamplingInputMaxSize = 10000;
    #endif

#else
	const int CSsize_Max = 1200;		// note to self: increase CS and SS size if accuracy issues, kitti dataset sees 1.1K corner and 6-7K surface points. More than the original LIO-SAM maps
	const int SSsize_Max = 10000;
	#define OriArrMaxSize 11200 // CSsize_Max + SSsize_Max
	const int CornerTreeBucketsMaxSize = 80000;
	const int SurfaceTreeBucketsMaxSize = 260000;

	// for downsampling
	const int DownsamplingInputMaxSize = 400000;
#endif


// Corner Tree Nodes
constexpr int CTN_Max_Size = 1 << (18 - Log2BucketSize);
constexpr int CT_Max_Depth = (18 - Log2BucketSize);

// Surface Tree Nodes
constexpr int STN_Max_Size = 1 << (18 - Log2BucketSize);
constexpr int ST_Max_Depth = (18 - Log2BucketSize);

constexpr int T_Max_Depth = (ST_Max_Depth > CT_Max_Depth) ? ST_Max_Depth : CT_Max_Depth;
constexpr int BucketMaxSize = (STN_Max_Size > CTN_Max_Size) ? STN_Max_Size : CTN_Max_Size;  // CTN/STN_Max_Size is same as num leafs / num buckets

const float maxF = 99999999.0f;

// size of the buffers for the maximum number of query points per buffer, change to accomodate SSsize_Max later, try to determine using empirical data instead of div by 2
#define CSQueryBufferSize CSsize_Max/2
#define SSQueryBufferSize SSsize_Max/2


constexpr int MaxTreeBucketsMaxSize = (SurfaceTreeBucketsMaxSize > CornerTreeBucketsMaxSize) ? SurfaceTreeBucketsMaxSize : CornerTreeBucketsMaxSize;

#define DOWNSAMPLING_MODE 55


/* struct PointType{ // Default PCL XYZI representation
	float x;
	float y;
	float z;
	float pad1;

	float intensity;
	float pad2;
	float pad3;
	float pad4;
}; */

using PointType = Point;

typedef ap_uint<20> count_t;

// 128 bit-width for Zynq UltraScale+ MPSoC Device
const int DWIDTH = 128;
typedef ap_uint<DWIDTH> INTERFACE_t; 

const int FLOAT_WIDTH = 32;


// amount to increase interface array depths and stream depths since cosim is giving weird error
const int Test_Buffer_Depth = 0;

constexpr int CornerScanMaxDepth = CSsize_Max + Test_Buffer_Depth;
constexpr int SurfaceScanMaxDepth = SSsize_Max + Test_Buffer_Depth;
constexpr int cornerTreeNodesMaxDepth = (CTN_Max_Size*FLOAT_WIDTH - 1) / DWIDTH + 1 + Test_Buffer_Depth;
constexpr int cornerTreeBucketsMaxDepth = CornerTreeBucketsMaxSize + Test_Buffer_Depth;
constexpr int surfaceTreeNodesMaxDepth = (STN_Max_Size*FLOAT_WIDTH - 1) / DWIDTH + 1 + Test_Buffer_Depth;
constexpr int surfaceTreeBucketsMaxDepth = SurfaceTreeBucketsMaxSize + Test_Buffer_Depth;
constexpr int laserCloudOriArrOutMaxDepth = OriArrMaxSize + Test_Buffer_Depth;
constexpr int coeffSelArrOutMaxDepth = OriArrMaxSize + Test_Buffer_Depth;


void lidar_slam_hw(INTERFACE_t CornerScan[CornerScanMaxDepth], size_t CSsize,
                   INTERFACE_t SurfaceScan[SurfaceScanMaxDepth], size_t SSsize,
                   INTERFACE_t cornerTreeNodes[cornerTreeNodesMaxDepth], size_t CTNsize, size_t CT_depth,
                   INTERFACE_t cornerTreeBuckets[cornerTreeBucketsMaxDepth],
                   INTERFACE_t surfaceTreeNodes[surfaceTreeNodesMaxDepth], size_t STNsize, size_t ST_depth,
                   INTERFACE_t surfaceTreeBuckets[surfaceTreeBucketsMaxDepth], 
                   float InputTransform[6],
                   float OutputTransform[6],

				   PointCompressed laserCloudOriArrOut[laserCloudOriArrOutMaxDepth], 
				   PointCompressed coeffSelArrOut[coeffSelArrOutMaxDepth], 
				   int& arrIndexOut
				   );


/*void lidar_slam_hw(INTERFACE_t CornerScan[4], size_t CSsize,
                   INTERFACE_t SurfaceScan[4], size_t SSsize,
                   INTERFACE_t cornerTreeNodes[4], size_t CTNsize, size_t CT_depth,
                   INTERFACE_t cornerTreeBuckets[4],
                   INTERFACE_t surfaceTreeNodes[4], size_t STNsize, size_t ST_depth,
                   INTERFACE_t surfaceTreeBuckets[4], 
                   float InputTransform[6],
                   float OutputTransform[6],

				   PointCompressed laserCloudOriArrOut[4], 
				   PointCompressed coeffSelArrOut[4], 
				   int& arrIndexOut
				   );*/

inline float rad2deg (float alpha)
{
	return (alpha * 57.29578f);
}

#endif // _LIDAR_SLAM_HPP_
