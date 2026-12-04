#include <stdio.h>
#include <iostream>
#include <stdlib.h>
#include <string>
//#include <math.h>

#include "binaryFileHandler.h"
#include "lidar_slam.hpp"

// This file simply reads the binary inputs and outputs generated from testbench.cpp
// then calls the lidar_slam_hw program and compares the outputs
// can be used for cosim / csim / pynq runs (WIP), 
// the test vectors depend on what is generated from testbench.cpp 

int main(void)
{
	std::string path = "/localhdd/zjxue/lidar_slam_hls/cosim_bin_small_size/";
	//std::string path = "/localhdd/zjxue/lidar_slam_hls/cosim_bin/";

	PointCompressed* CornerScanCompressed;
	int CSsize;
	PointCompressed* SurfaceScanCompressed;
	int SSsize;
	float* cornerTreeNodesArr;
	int CTNsize;
	int cornerTreeDepth;
	PointCompressed* cornerTreeBucketsArr;
	float* surfaceTreeNodesArr;
	int STNsize;
	int surfaceTreeDepth;
	PointCompressed* surfaceTreeBucketsArr;
	float* RealHWInputTransform;
	float* RealHWOutputTransform;

	PointType* SWlaserCloudOriArr;
	PointType* SWcoeffSelArr;
	int arrIndex;

	float* SoftwareOutputTransform;
	float* OutputTransform;

	PointCompressed RealHWlaserCloudOriArr[9100];
	PointCompressed RealHWcoeffSelArr[9100];
	int RealHWarrIndex;


 	BinaryFileHandler read_in0(path + std::string("CornerScanCompressed.bin"));
	read_in0.readArray(CornerScanCompressed, CSsize);

 	BinaryFileHandler read_in1(path + std::string("SurfaceScanCompressed.bin"));
	read_in1.readArray(SurfaceScanCompressed, SSsize);

 	BinaryFileHandler read_in2(path + std::string("cornerTreeNodesArr.bin"));
	read_in2.readArray(cornerTreeNodesArr, CTNsize);

 	BinaryFileHandler read_ini1(path + std::string("cornerTreeDepth.bin"));
	read_ini1.readInt(cornerTreeDepth);

 	BinaryFileHandler read_in3(path + std::string("cornerTreeBucketsArr.bin"));
	read_in3.readArray(cornerTreeBucketsArr);

 	BinaryFileHandler read_in4(path + std::string("surfaceTreeNodesArr.bin"));
	read_in4.readArray(surfaceTreeNodesArr, STNsize);

 	BinaryFileHandler read_ini2(path + std::string("surfaceTreeDepth.bin"));
	read_ini2.readInt(surfaceTreeDepth);

 	BinaryFileHandler read_in5(path + std::string("surfaceTreeBucketsArr.bin"));
	read_in5.readArray(surfaceTreeBucketsArr);

 	BinaryFileHandler read_in6(path + std::string("RealHWInputTransform.bin"));
	read_in6.readArray(RealHWInputTransform);

 	BinaryFileHandler read_in7(path + std::string("RealHWOutputTransform.bin"));
	read_in7.readArray(RealHWOutputTransform);

 	BinaryFileHandler read_in8(path + std::string("InputTransform.bin"));
	read_in8.readArray(SoftwareOutputTransform);

 	BinaryFileHandler read_in9(path + std::string("OutputTransform.bin"));
	read_in9.readArray(OutputTransform);

 	BinaryFileHandler read_ina(path + std::string("SWlaserCloudOriArr.bin"));
	read_ina.readArray(SWlaserCloudOriArr, arrIndex);

 	BinaryFileHandler read_inb(path + std::string("SWcoeffSelArr.bin"));
	read_inb.readArray(SWcoeffSelArr, arrIndex);

	printf("CSsize: %d, SSsize: %d, CTNsize: %d, cornerTreeDepth: %d, STNsize: %d, surfaceTreeDepth: %d, arrIndex: %d \n", CSsize, SSsize, CTNsize, cornerTreeDepth, STNsize, surfaceTreeDepth, arrIndex);
	fflush(stdout);

	std::cout << std::endl << "Input Transform: ";
	for (int i = 0; i < 6; i++) {
        std::cout << RealHWInputTransform[i] << " ";
  	}
	std::cout << std::endl;

	std::cout << std::endl << "Corner Scan Compressed: ";
	for (int i = 0; i < 6; i++) {
        printf("Element %d: x = %f, y = %f, z = %f, intensity = %f\n",
               i, CornerScanCompressed[i].x, CornerScanCompressed[i].y, CornerScanCompressed[i].z, 
			   CornerScanCompressed[i].intensity);
    }

	std::cout << "Before Calling Hardware" << std::endl;
	lidar_slam_hw((INTERFACE_t*)CornerScanCompressed, CSsize, 
                   (INTERFACE_t*)SurfaceScanCompressed, SSsize,
                   (INTERFACE_t*)cornerTreeNodesArr, CTNsize, cornerTreeDepth,  
                   (INTERFACE_t*)cornerTreeBucketsArr,
                   (INTERFACE_t*)surfaceTreeNodesArr, STNsize, surfaceTreeDepth,
                   (INTERFACE_t*)surfaceTreeBucketsArr, 
                   RealHWInputTransform,
                   RealHWOutputTransform,

				   RealHWlaserCloudOriArr, 
				   RealHWcoeffSelArr, 
				   RealHWarrIndex
				   );

	std::cout << "After Calling Hardware" << std::endl;

	std::cout << "RealHWarrIndex: " << RealHWarrIndex << std::endl;

	int originalPointFound = 0;
	int coeffMatch = 0;
	int mismatch = 0;

    bool isCheckIndCoefficients = false;

	if(isCheckIndCoefficients){
		// Check corner optimization
		for (int j = 0; j < RealHWarrIndex; j++){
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
	
    /*int num_iterations_print = 14;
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
    }*/

	std::cout << std::endl << "Output Transform (GT): ";
	for (int i = 0; i < 6; i++) {
        std::cout << OutputTransform[i] << " ";
 	}
	std::cout << std::endl;

	std::cout << std::endl << "Final Output SW: ";
	for (int i = 0; i < 6; i++) {
        std::cout << SoftwareOutputTransform[i] << " ";
  	}
	std::cout << std::endl;

	std::cout << std::endl << "Final Output HW: ";
	for (int i = 0; i < 6; i++) {
        std::cout << RealHWOutputTransform[i] << " ";
  	}
	std::cout << std::endl;


	std::cout << std::endl << "Final Output Difference (HW and GT): ";
	float difference = 0;
	for (int i = 0; i < 6; i++) {
		difference += std::abs(RealHWOutputTransform[i] - OutputTransform[i]);  
        std::cout << std::abs(RealHWOutputTransform[i] - OutputTransform[i]) << " ";
  	}

	std::cout << std::endl << "HW and GT Difference Sum: " << difference << std::endl;


	std::cout << std::endl << "Final Output Difference (HW and SW): ";
	difference = 0;
	for (int i = 0; i < 6; i++) {
		difference += std::abs(RealHWOutputTransform[i] - SoftwareOutputTransform[i]);  
        std::cout << std::abs(RealHWOutputTransform[i] - SoftwareOutputTransform[i]) << " ";
  	}

	std::cout << std::endl << "HW and SW Difference Sum: " << difference << std::endl;

	if(difference < 0.004){
		std::cout << std::endl << "Final Output passes!";
	} else {
		std::cout << std::endl << "Final Output fails!";
	}
	std::cout << std::endl;

	delete[] CornerScanCompressed;
	delete[] SurfaceScanCompressed;
	delete[] cornerTreeNodesArr;
	delete[] cornerTreeBucketsArr;
	delete[] surfaceTreeNodesArr;
	delete[] surfaceTreeBucketsArr;
	delete[] RealHWInputTransform;
	delete[] RealHWOutputTransform;

	delete[] SWlaserCloudOriArr;
	delete[] SWcoeffSelArr;
	delete[] SoftwareOutputTransform;
	delete[] OutputTransform;

	return 0;
}
