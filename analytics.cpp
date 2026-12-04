#include <stdio.h>
#include <iostream>
#include <stdlib.h>
#include <string>
//#include <math.h>

#include "binaryFileHandler.h"
#include "kdtree.hpp"

using PointType = Point;

int main(void)
{
	srand(2022);

	std::string path = "dataset/";

	int userInput = 1;
	// Prompt the user to enter a number
	//std::cout << "Enter the test sequence number: ";
	// Read the user's input
	//std::cin >> userInput;

	std::string DataNum = std::to_string(userInput);
	std::string binSuffix = std::string(".bin");

	std::string CornerMapPathNm = path + std::string("CornerCloudFromMapDS") + DataNum + binSuffix;
	std::string CornerScanPathNm = path + std::string("CornerCloudFromScanDS") + DataNum + binSuffix;
	std::string SurfaceMapPathNm = path + std::string("SurfCloudFromMapDS") + DataNum + binSuffix;
	std::string SurfaceScanPathNm = path + std::string("SurfCloudFromScanDS") + DataNum + binSuffix;
	std::string InputTransformPathNm = path + std::string("InputTransform") + DataNum + binSuffix;
	std::string OutputTransformPathNm = path + std::string("OutputTransform") + DataNum + binSuffix;

	std::vector<PointType> CornerMap;
	std::vector<PointType> CornerScan;
	std::vector<PointType> SurfaceMap;
	std::vector<PointType> SurfaceScan;
	std::vector<float> InputTransform;
	std::vector<float> OutputTransform;

	// Read inputs
 	BinaryFileHandler fileHandler1(CornerMapPathNm);
	fileHandler1.readVector(CornerMap);

 	BinaryFileHandler fileHandler2(CornerScanPathNm);
	fileHandler2.readVector(CornerScan);

 	BinaryFileHandler fileHandler3(SurfaceMapPathNm);
	fileHandler3.readVector(SurfaceMap);

 	BinaryFileHandler fileHandler4(SurfaceScanPathNm);
	fileHandler4.readVector(SurfaceScan);

 	BinaryFileHandler fileHandler5(InputTransformPathNm);
	fileHandler5.readVector(InputTransform);

 	BinaryFileHandler fileHandler6(OutputTransformPathNm);
	fileHandler6.readVector(OutputTransform);


	std::vector<int> bucketSizes = {/*2, 4, 8, 16,*/ 32, 64, 128, 256, 512, 1024, 2048, 4096, 8192, 16384, 32768, 65536};
	std::vector<float> cornerHitProb;
	std::vector<float> surfaceHitProb;
	for(const int& bucketSize : bucketSizes){


		KDTree CornerMapTree(CornerMap, bucketSize);
		int cornerHitCount = 0;
		int cornerInvalidCount = 0;

		int num_buckets = CornerMapTree.get_num_buckets();
		int* cornerScanBucketHitCount = new int[num_buckets];
		std::fill(cornerScanBucketHitCount, cornerScanBucketHitCount+num_buckets, 0);

		for(const auto& point: CornerScan){
			std::pair<bool, bool> elePresAndSqDis = CornerMapTree.check5NeighboursInSameBucket(point);
			if (elePresAndSqDis.first){
				cornerHitCount++;
			} else if(elePresAndSqDis.second){
				cornerInvalidCount++;
			}

			// check array tree structure is correct
			std::vector<std::pair<Point, float>> treeResult = CornerMapTree.findTop5NearestNeighborsApprox(point);
			std::vector<std::pair<Point, float>> arrResult = CornerMapTree.findTop5NearestNeighborsApproxArr(point);

			//printf("target: (%f, %f, %f)\n", point.x, point.y, point.z);

			for(int i = 0; i < 5; i++){
				//printf("treeResult[i]: (%f, %f, %f) Dis: %f, arrResult[i]: (%f, %f, %f) Dis: %f\n", treeResult[i].first.x, treeResult[i].first.y, treeResult[i].first.z, treeResult[i].second, arrResult[i].first.x, arrResult[i].first.y, arrResult[i].first.z, arrResult[i].second);
				if(! (treeResult[i] == arrResult[i])){
					std::cout << "Check Failed!" << std::endl;
					//return 0;
				}
			}

			// increment cornerScanBucketHitCount
			cornerScanBucketHitCount[CornerMapTree.traverseTreeWithArray(point)]++;
		}

		printf("Corner Scan Size: %ld Corner Map Size: %ld Corner Map Hit Num: %d cornerInvalidCount: %d Map Hit Percentage: %f\n", CornerScan.size(), CornerMap.size(), cornerHitCount, cornerInvalidCount, cornerHitCount/float(CornerScan.size() - cornerInvalidCount) );
		cornerHitProb.push_back(cornerHitCount/float(CornerScan.size() - cornerInvalidCount));

		printf("Corner Map Bucket Size: %d, Number of Buckets %d\n", bucketSize, num_buckets);
		printf("Corner Scan Bucket Hit Count: \n");
		for(int b_i = 0; b_i < num_buckets; b_i++){
			std::cout << cornerScanBucketHitCount[b_i] << " ";
		}
		std::cout << std::endl;

		delete[] cornerScanBucketHitCount;


		KDTree SurfaceMapTree(SurfaceMap, bucketSize);
		int surfaceHitCount = 0;
		int surfaceInvalidCount = 0;

		num_buckets = SurfaceMapTree.get_num_buckets();
		int* surfaceScanBucketHitCount = new int[num_buckets];
		std::fill(surfaceScanBucketHitCount, surfaceScanBucketHitCount+num_buckets, 0);

		for(const auto& point: SurfaceScan){
			std::pair<bool, bool> elePresAndSqDis = SurfaceMapTree.check5NeighboursInSameBucket(point);
			if (elePresAndSqDis.first){
				surfaceHitCount++;
			} else if(elePresAndSqDis.second){
				surfaceInvalidCount++;
			}

			// check array tree structure is correct
			std::vector<std::pair<Point, float>> treeResult = SurfaceMapTree.findTop5NearestNeighborsApprox(point);
			std::vector<std::pair<Point, float>> arrResult = SurfaceMapTree.findTop5NearestNeighborsApproxArr(point);

			//printf("target: (%f, %f, %f)\n", point.x, point.y, point.z);

			//printf("treeResult Size: %ld", treeResult.size());
			//printf("ArrResult Size: %ld", arrResult.size());
			for(int i = 0; i < 5; i++){
				//printf("treeResult[i]: (%f, %f, %f) Dis: %f, arrResult[i]: (%f, %f, %f) Dis: %f\n", treeResult[i].first.x, treeResult[i].first.y, treeResult[i].first.z, treeResult[i].second, arrResult[i].first.x, arrResult[i].first.y, arrResult[i].first.z, arrResult[i].second);
				if(! (treeResult[i] == arrResult[i])){
					std::cout << "Check Failed!" << std::endl;
					//return 0;
				}
			}

			// increment surfaceScanBucketHitCount
			surfaceScanBucketHitCount[SurfaceMapTree.traverseTreeWithArray(point)]++;
		}

		printf("Surface Scan Size: %ld Surface Map Size: %ld Surface Map Hit Num: %d surfaceInvalidCount: %d Map Hit Percentage: %f\n", SurfaceScan.size(), SurfaceMap.size(), surfaceHitCount, surfaceInvalidCount, surfaceHitCount/float(SurfaceScan.size() - surfaceInvalidCount) );
		surfaceHitProb.push_back(surfaceHitCount/float(SurfaceScan.size() - surfaceInvalidCount));

		printf("Surface Map Bucket Size: %d, Number of Buckets %d\n", bucketSize, num_buckets);
		printf("Surface Scan Bucket Hit Count: \n");
		for(int b_i = 0; b_i < num_buckets; b_i++){
			std::cout << surfaceScanBucketHitCount[b_i] << " ";
		}
		std::cout << std::endl;

		delete[] surfaceScanBucketHitCount;

	}
	for(int i = 0; i < bucketSizes.size(); i++){
		printf("%d, %f, %f,\n", bucketSizes[i], cornerHitProb[i], surfaceHitProb[i]);
	}
	return 0;
}
