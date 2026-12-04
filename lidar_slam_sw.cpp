#include "hls_stream.h"

#include <cassert>
#include "lidar_slam.hpp"
#include "kdtree.hpp"

#ifndef __SYNTHESIS__
#include <string>
#include <sstream>

#include "VitisLibraryFiles/gesvdj.hpp"
#include "VitisLibraryFiles/syevj.hpp"
#include "VitisLibraryFiles/qrf.hpp"
#include "VitisLibraryFiles/trtrs.hpp"
#include "VitisLibraryFiles/gelinearsolver.hpp"
#include "VitisLibraryFiles/qr_inverse.hpp"

/*static std::string p2s(const PointType& p) {
    std::stringstream ss;
    ss << "(" << p.x << ", " << p.y << ", " << p.z << ", " << p.intensity << ")";
    return ss.str();
} */
#endif

#define KDTreeSize BUCKET_SIZE
#define KDTreeUseApproxSearch 1

// Function prototype
void lidar_slam_sw(PointType CornerMap[], size_t CMsize,
                   PointType SurfaceMap[], size_t SMsize,
                   PointType CornerScan[], size_t CSsize,
                   PointType SurfaceScan[], size_t SSsize,
                   float InputTransform[],
                   float OutputTransform[],
				   // Corner opt test
					PointType laserCloudOriArr[9100], 
					PointType coeffSelArr[9100], 
					int& arrIndex
				   );

void cornerOptimization(PointType CornerMap[], size_t CMsize,
						PointType CornerScan[], size_t CSsize, 
						float transformIn[6], KDTree& KdTreeCorner, 
        				PointType laserCloudOriArr[9100], 
						PointType coeffSelArr[9100], 
						int& arrIndex);

void surfOptimization(PointType SurfaceMap[], size_t SMsize,
						PointType SurfaceScan[], size_t SSsize, 
						float transformIn[6], KDTree& KdTreeSurface, 
        				PointType laserCloudOriArr[9100], 
						PointType coeffSelArr[9100], 
						int& arrIndex);

bool LMOptimization(int iterCount, float transformIn[6], PointType laserCloudOriArr[9100], PointType coeffSelArr[9100], int& arrIndex);


// Function prototype
void lidar_slam_sw(PointType CornerMap[], size_t CMsize,
                   PointType SurfaceMap[], size_t SMsize,
                   PointType CornerScan[], size_t CSsize,
                   PointType SurfaceScan[], size_t SSsize,
                   float InputTransform[6],
                   float OutputTransform[6],
                   // Corner Opt Test
                   PointType laserCloudOriArr[9100],
                   PointType coeffSelArr[9100],
                   int& arrIndex
                   )
{
    //laserCloudOri->clear();
    //coeffSel->clear();

    std::vector<PointType> CornerMapVec(CornerMap, CornerMap+CMsize);
    std::vector<PointType> SurfaceMapVec(SurfaceMap, SurfaceMap+SMsize);
    KDTree KdTreeCorner(CornerMapVec, KDTreeSize);
    KDTree KdTreeSurface(SurfaceMapVec, KDTreeSize);

    KdTreeCorner.initBuckets();
    KdTreeSurface.initBuckets();

#ifndef __SYNTHESIS__
		//std::cout << "Corner Map Size: " << CMsize << " Surface Map Size: " << SMsize << std::endl;
		//std::cout << "Corner KD Tree " << KdTreeCorner.print_stats();
		//std::cout << "Surface KD Tree " << KdTreeSurface.print_stats();
#endif

#if COSIM
    for (int iterCount = 0; iterCount < 1; iterCount++)
#else
	for (int iterCount = 0; iterCount < 30; iterCount++)
#endif
    {
        //PointType laserCloudOriArr[9100]; // est max is 819 + 8294 = 9113 elements
        //PointType coeffSelArr[9100];
#ifndef __SYNTHESIS__
        //assert(CSsize + SSsize < 9100); // in Kitti dataset, sometimes input points are larger than 9k
				if(CSsize + SSsize >= 9100){
					printf("Error: CSSize + SSSize = %d\n", CSsize + SSsize);
				}
#endif
        arrIndex = 0;
#ifndef __SYNTHESIS__
        //printf("arrIndex: %d\n", arrIndex);
#endif
        cornerOptimization(CornerMap, CMsize, CornerScan, CSsize, InputTransform, KdTreeCorner, laserCloudOriArr, coeffSelArr, arrIndex);

        surfOptimization(SurfaceMap, SMsize, SurfaceScan, SSsize, InputTransform, KdTreeSurface, laserCloudOriArr, coeffSelArr, arrIndex);


		bool LMbool = LMOptimization(iterCount, InputTransform, laserCloudOriArr, coeffSelArr, arrIndex);
#ifndef __SYNTHESIS__
    	printf("SW Iter %d LMOpt: converged %d, transform(%f %f %f %f %f %f)\n", iterCount, LMbool, InputTransform[0], InputTransform[1], InputTransform[2], InputTransform[3], InputTransform[4], InputTransform[5]);
#endif
		//if(iterCount == 0) {
		//	printf("SW lidar slam returning on iteration 0 after LM Opt for testing purposes!\n");
		//	return;
		//}
        if (LMbool)
            break;              

    }

#ifndef __SYNTHESIS__
        //printf("arrIndex: %d\n", arrIndex);
#endif
    
} 

template <typename Scalar> void
getTransformation (Scalar x, Scalar y, Scalar z,
                   Scalar roll, Scalar pitch, Scalar yaw,
                   Scalar t[4][4])
{
  Scalar A = std::cos (yaw),  B = sin (yaw),  C  = std::cos (pitch), D  = sin (pitch),
         E = std::cos (roll), F = sin (roll), DE = D*E,         DF = D*F;

  t [0][0] = A*C;  t [0][1] = A*DF - B*E;  t [0][2] = B*F + A*DE;  t [0][3] = x;
  t [1][0] = B*C;  t [1][1] = A*E + B*DF;  t [1][2] = B*DE - A*F;  t [1][3] = y;
  t [2][0] = -D;   t [2][1] = C*F;         t [2][2] = C*E;         t [2][3] = z;
  t [3][0] = 0;    t [3][1] = 0;           t [3][2] = 0;           t [3][3] = 1;
}

static void pointAssociateToMap(PointType const * const pi, PointType * const po, const float t[4][4])
{
    po->x = t[0][0] * pi->x + t[0][1] * pi->y + t[0][2] * pi->z + t[0][3];
    po->y = t[1][0] * pi->x + t[1][1] * pi->y + t[1][2] * pi->z + t[1][3];
    po->z = t[2][0] * pi->x + t[2][1] * pi->y + t[2][2] * pi->z + t[2][3];
    po->intensity = pi->intensity;
}

static void trans2Affine3f(float transformIn[6], float t[4][4])
{
    getTransformation<float>(transformIn[3], transformIn[4], transformIn[5], transformIn[0], transformIn[1], transformIn[2], t);
}

void cornerOptimization(PointType CornerMap[], size_t CMsize, PointType CornerScan[], size_t CSsize, float transformIn[6], KDTree& KdTreeCorner, 
        PointType laserCloudOriArr[9100], PointType coeffSelArr[9100], int &arrIndex)
{
    float t[4][4]; 
    trans2Affine3f(transformIn, t);

    for (int i = 0; i < CSsize; i++)
    {
        PointType pointOri, pointSel, coeff;

        pointOri = CornerScan[i];

        pointAssociateToMap(&pointOri, &pointSel, t);
        
#if KDTreeUseApproxSearch
        std::vector<std::pair<Point, float>> top5Neighbours = KdTreeCorner.findTop5NearestNeighborsApproxArr(pointSel);
#else
        std::vector<std::pair<Point, float>> top5Neighbours = KdTreeCorner.findTop5NearestNeighbors(pointSel);
#endif


#ifndef __SYNTHESIS__ 
		//printf("Software Corner Opt ori_point: %s translated_point: %s\n", p2s(pointOri).c_str(), p2s(pointSel).c_str());
		//printf("Nearest Neighbours %s, %s, %s, %s, %s\n", p2s(top5Neighbours[0].first).c_str(), p2s(top5Neighbours[1].first).c_str(), p2s(top5Neighbours[2].first).c_str(), p2s(top5Neighbours[3].first).c_str(), p2s(top5Neighbours[4].first).c_str());
		//printf("Nearest Neighbours Dist %f, %f, %f, %f, %f\n", top5Neighbours[0].second, top5Neighbours[1].second, top5Neighbours[2].second, top5Neighbours[3].second, top5Neighbours[4].second);
		//fflush(stdout);
#endif

        PointType neighbourPoints[5];
        float pointSearchSqDis[5];
        for(int j = 0; j < 5; j++){
            neighbourPoints[j] = top5Neighbours[j].first;
            pointSearchSqDis[j] = top5Neighbours[j].second;
#ifndef __SYNTHESIS__
        //printf("Top %d Neighbour, %s, Sq Distance %f\n", j, p2s(neighbourPoints[j]).c_str(), pointSearchSqDis[j] );
#endif
        }


        float matA1 [3][3];
        float matD1 [3][3];
        float matV1 [3][3];
                
        if (pointSearchSqDis[4] < 1.0) {

            float cx = 0, cy = 0, cz = 0;
            for (int j = 0; j < 5; j++) {
                cx += neighbourPoints[j].x;
                cy += neighbourPoints[j].y;
                cz += neighbourPoints[j].z;
            }
            cx /= 5; cy /= 5;  cz /= 5;

            float a11 = 0, a12 = 0, a13 = 0, a22 = 0, a23 = 0, a33 = 0;
            for (int j = 0; j < 5; j++) {
                float ax = neighbourPoints[j].x - cx;
                float ay = neighbourPoints[j].y - cy;
                float az = neighbourPoints[j].z - cz;

                a11 += ax * ax; a12 += ax * ay; a13 += ax * az;
                a22 += ay * ay; a23 += ay * az;
                a33 += az * az;
            }
            a11 /= 5; a12 /= 5; a13 /= 5; a22 /= 5; a23 /= 5; a33 /= 5;

            matA1[0][0]= a11; matA1[0][1]= a12; matA1[0][2]= a13;
            matA1[1][0]= a12; matA1[1][1]= a22; matA1[1][2]= a23;
            matA1[2][0]= a13; matA1[2][1]= a23; matA1[2][2]= a33;

#ifndef __SYNTHESIS__
        //printf("Matrix A Row 1 (%f, %f, %f)\n", matA1[0][0], matA1[0][1], matA1[0][2]);
        //printf("Matrix A Row 2 (%f, %f, %f)\n", matA1[1][0], matA1[1][1], matA1[1][2]);
        //printf("Matrix A Row 3 (%f, %f, %f)\n", matA1[2][0], matA1[2][1], matA1[2][2]);
#endif

            //cv::eigen(matA1, matD1, matV1);
            int unused;
            xf::solver::syevj<float, /* Max Size */ 3, /*Compute Unit*/ 3> (/*A size*/ 3, (float*)(&matA1), /* leading dimension of a*/ 3, (float*)(&matD1), (float*)(&matV1), /* leading dimension of u*/ 3, /*unused*/ unused);

#ifndef __SYNTHESIS__
        //printf("Eigen Values (%f, %f, %f)\n", matD1[0][0], matD1[1][1], matD1[2][2]);
#endif

#ifndef __SYNTHESIS__
        //printf("Matrix D Row 1 (%f, %f, %f)\n", matD1[0][0], matD1[0][1], matD1[0][2]);
        //printf("Matrix D Row 2 (%f, %f, %f)\n", matD1[1][0], matD1[1][1], matD1[1][2]);
        //printf("Matrix D Row 3 (%f, %f, %f)\n", matD1[2][0], matD1[2][1], matD1[2][2]);
#endif
            float smallest = std::min({matD1[0][0], matD1[0][1], matD1[0][2]});
            float largest = std::max({matD1[0][0], matD1[0][1], matD1[0][2]});
            float middle = matD1[0][0] + matD1[0][1] + matD1[0][2] - smallest - largest;
            int largestIndex = 0;
            for(int z = 0; z < 3; z++){
                if(largest == matD1[0][z]){
                    largestIndex = z;
                }
            }

#ifndef __SYNTHESIS__
		    //printf("Eigenvalues %f %f %f \n", matD1[0][0], matD1[0][1], matD1[0][2]);
            //fflush(stdout);
#endif


            if (largest > 3 * middle) {

                float x0 = pointSel.x; // Xilinx eigensolver gives eigenvectors as columns, instead of the cv::eigen rows
                float y0 = pointSel.y;
                float z0 = pointSel.z;
                float x1 = cx + 0.1 * matV1[0][largestIndex];
                float y1 = cy + 0.1 * matV1[1][largestIndex];
                float z1 = cz + 0.1 * matV1[2][largestIndex];
                float x2 = cx - 0.1 * matV1[0][largestIndex];
                float y2 = cy - 0.1 * matV1[1][largestIndex];
                float z2 = cz - 0.1 * matV1[2][largestIndex];

                float a012 = sqrt(((x0 - x1)*(y0 - y2) - (x0 - x2)*(y0 - y1)) * ((x0 - x1)*(y0 - y2) - (x0 - x2)*(y0 - y1)) 
                                + ((x0 - x1)*(z0 - z2) - (x0 - x2)*(z0 - z1)) * ((x0 - x1)*(z0 - z2) - (x0 - x2)*(z0 - z1)) 
                                + ((y0 - y1)*(z0 - z2) - (y0 - y2)*(z0 - z1)) * ((y0 - y1)*(z0 - z2) - (y0 - y2)*(z0 - z1)));

                float l12 = sqrt((x1 - x2)*(x1 - x2) + (y1 - y2)*(y1 - y2) + (z1 - z2)*(z1 - z2));

                float la = ((y1 - y2)*((x0 - x1)*(y0 - y2) - (x0 - x2)*(y0 - y1)) 
                            + (z1 - z2)*((x0 - x1)*(z0 - z2) - (x0 - x2)*(z0 - z1))) / a012 / l12;

                float lb = -((x1 - x2)*((x0 - x1)*(y0 - y2) - (x0 - x2)*(y0 - y1)) 
                            - (z1 - z2)*((y0 - y1)*(z0 - z2) - (y0 - y2)*(z0 - z1))) / a012 / l12;

                float lc = -((x1 - x2)*((x0 - x1)*(z0 - z2) - (x0 - x2)*(z0 - z1)) 
                            + (y1 - y2)*((y0 - y1)*(z0 - z2) - (y0 - y2)*(z0 - z1))) / a012 / l12;

                float ld2 = a012 / l12;

                float s = 1 - 0.9 * fabs(ld2);

                coeff.x = s * la;
                coeff.y = s * lb;
                coeff.z = s * lc;
                coeff.intensity = s * ld2;

#ifndef __SYNTHESIS__
                //printf("S value: %f, coeff: %s\n", s, p2s(coeff).c_str());
                //fflush(stdout);
#endif

                if (s > 0.1) {
                    laserCloudOriArr[arrIndex] = pointOri;
                    coeffSelArr[arrIndex] = coeff;
                    arrIndex++;
                }
            }
        }
    }
}


void surfOptimization(PointType SurfaceMap[], size_t SMsize, PointType SurfaceScan[], size_t SSsize, float transformIn[6], KDTree& KdTreeSurface, 
        PointType laserCloudOriArr[9100], PointType coeffSelArr[9100], int& arrIndex){

    float t[4][4]; 
    trans2Affine3f(transformIn, t);

	for (int i = 0; i < SSsize; i++)
	{
		PointType pointOri, pointSel, coeff;

		pointOri = SurfaceScan[i];

		pointAssociateToMap(&pointOri, &pointSel, t);

#if KDTreeUseApproxSearch
		std::vector<std::pair<Point, float>> top5Neighbours = KdTreeSurface.findTop5NearestNeighborsApproxArr(pointSel);
#else
		std::vector<std::pair<Point, float>> top5Neighbours = KdTreeSurface.findTop5NearestNeighbors(pointSel);
#endif


		const int RowsA = 5;
		const int ColsA = 3;
		float matA0[RowsA][ColsA] = {};
		float matB0[RowsA];
		float matX0[3] = {};

		for(int j = 0; j < 5; j++){
			matB0[j] = -1;
		}

        PointType neighbourPoints[5];
        float pointSearchSqDis[5];
        for(int j = 0; j < 5; j++){
            neighbourPoints[j] = top5Neighbours[j].first;
            pointSearchSqDis[j] = top5Neighbours[j].second;
        }

		if (pointSearchSqDis[4] < 1.0) {
			for (int j = 0; j < 5; j++) {
				matA0[j][0] = neighbourPoints[j].x;
				matA0[j][1] = neighbourPoints[j].y;
				matA0[j][2] = neighbourPoints[j].z;
			}

			// QR Decomposition
			float matQ[RowsA][RowsA];
			float matR[RowsA][ColsA];
			hls::stream<float, RowsA*ColsA> matrixAStrm;
			hls::stream<float, ColsA*RowsA> matrixQStrm;
			hls::stream<float, RowsA*ColsA> matrixRStrm;
		
#ifndef __SYNTHESIS__
        //printf("Matrix A0 Row 1 (%f, %f, %f)\n", matA0[0][0], matA0[0][1], matA0[0][2]);
        //printf("Matrix A0 Row 2 (%f, %f, %f)\n", matA0[1][0], matA0[1][1], matA0[1][2]);
        //printf("Matrix A0 Row 3 (%f, %f, %f)\n", matA0[2][0], matA0[2][1], matA0[2][2]);
        //printf("Matrix A0 Row 4 (%f, %f, %f)\n", matA0[3][0], matA0[3][1], matA0[3][2]);
        //printf("Matrix A0 Row 5 (%f, %f, %f)\n", matA0[4][0], matA0[4][1], matA0[4][2]);
#endif


			for (int r = 0; r < RowsA; r++){
				for(int c = 0; c < ColsA; c++){
					matrixAStrm.write(matA0[r][c]);
				}
			}

			xf::solver::qrf < true /*TransposedQ*/,
					RowsA /*RowsA*/,
					ColsA /*ColsA*/,
					float /*InputType*/,
					float /*OutputType*/,//>
					xf::solver::qrfTraits>
			(matrixAStrm, matrixQStrm, matrixRStrm);

			// Only need Q values ColsA x RowsA, do not need extra eows
			for (int r = 0; r < RowsA; r++){
				for(int c = 0; c < RowsA; c++){
					matQ[r][c] = matrixQStrm.read();
				}
			}

			for (int r = 0; r < RowsA; r++){
				for(int c = 0; c < ColsA; c++){
					matR[r][c] = matrixRStrm.read();
				}
			}

#ifndef __SYNTHESIS__
        //printf("Matrix Q Row 1 (%f, %f, %f, %f, %f)\n", matQ[0][0], matQ[0][1], matQ[0][2], matQ[0][3], matQ[0][4]);
        //printf("Matrix Q Row 2 (%f, %f, %f, %f, %f)\n", matQ[1][0], matQ[1][1], matQ[1][2], matQ[1][3], matQ[1][4]);
        //printf("Matrix Q Row 3 (%f, %f, %f, %f, %f)\n", matQ[2][0], matQ[2][1], matQ[2][2], matQ[2][3], matQ[2][4]);
#endif

#ifndef __SYNTHESIS__
        //printf("Matrix R Row 1 (%f, %f, %f)\n", matR[0][0], matR[0][1], matR[0][2]);
        //printf("Matrix R Row 2 (%f, %f, %f)\n", matR[1][0], matR[1][1], matR[1][2]);
        //printf("Matrix R Row 3 (%f, %f, %f)\n", matR[2][0], matR[2][1], matR[2][2]);
        //printf("Matrix R Row 4 (%f, %f, %f)\n", matR[3][0], matR[3][1], matR[3][2]);
        //printf("Matrix R Row 5 (%f, %f, %f)\n", matR[4][0], matR[4][1], matR[4][2]);
#endif

			// (Q^T) * b, Q is already transposed
			float matY[ColsA] = {};
			for (int r = 0; r < ColsA; r++){
				for(int c = 0; c < RowsA; c++){
					matY[r] += matQ[r][c] * matB0[c];
				}
			}
#ifndef __SYNTHESIS__
        //printf("Matmul matY (%f, %f, %f)\n", matY[0], matY[1], matY[2]);
#endif

			// Solve system of linear equations with triangular coefficient matrix
			// Rx = y
			int unused;
			xf::solver::trtrs<float, 3 /*NMAX*/, 1 /*NCU*/>( 'U' /*uplo*/, 3 /*m*/, (float*)(&matR), 1 /*b*/, (float*)(&matY), 3 /*lda*/,  1/*ldb*/, unused);
#ifndef __SYNTHESIS__
        //printf("Output matX0 (%f, %f, %f)\n", matY[0], matY[1], matY[2]);
#endif

			//matX0 = matA0.colPivHouseholderQr().solve(matB0);

			float pa = matY[0];
			float pb = matY[1];
			float pc = matY[2];
			float pd = 1;

			float ps = sqrt(pa * pa + pb * pb + pc * pc);
			pa /= ps; pb /= ps; pc /= ps; pd /= ps;

			bool planeValid = true;
			for (int j = 0; j < 5; j++) {
				if (fabs(pa * neighbourPoints[j].x +
							pb * neighbourPoints[j].y +
							pc * neighbourPoints[j].z + pd) > 0.2) {
					planeValid = false;
					break;
				}
			}

			if (planeValid) {
				float pd2 = pa * pointSel.x + pb * pointSel.y + pc * pointSel.z + pd;

				float s = 1 - 0.9 * fabs(pd2) / sqrt(sqrt(pointOri.x * pointOri.x
						+ pointOri.y * pointOri.y + pointOri.z * pointOri.z));

				coeff.x = s * pa;
				coeff.y = s * pb;
				coeff.z = s * pc;
				coeff.intensity = s * pd2;

				if (s > 0.1) {
					laserCloudOriArr[arrIndex] = pointOri;
					coeffSelArr[arrIndex] = coeff;
					arrIndex++;
				}
			}
		}
	}
}

bool LMOptimization(int iterCount, float transformIn[6], PointType laserCloudOriArr[9100], PointType coeffSelArr[9100], int& arrIndex)
{
	// This optimization is from the original loam_velodyne by Ji Zhang, need to cope with coordinate transformation
	// lidar <- camera      ---     camera <- lidar
	// x = z                ---     x = y
	// y = x                ---     y = z
	// z = y                ---     z = x
	// roll = yaw           ---     roll = pitch
	// pitch = roll         ---     pitch = yaw
	// yaw = pitch          ---     yaw = roll

	// lidar -> camera
	float srx = sin(transformIn[1]); // can maybe do this in trans2affine
	float crx = cos(transformIn[1]);
	float sry = sin(transformIn[2]);
	float cry = cos(transformIn[2]);
	float srz = sin(transformIn[0]);
	float crz = cos(transformIn[0]);

#if COSIM
#else
	if (arrIndex < 50) {
		return false;
	}
#endif

	/*
	cv::Mat matA(laserCloudSelNum, 6, CV_32F, cv::Scalar::all(0));
	cv::Mat matAt(6, laserCloudSelNum, CV_32F, cv::Scalar::all(0));
	cv::Mat matAtA(6, 6, CV_32F, cv::Scalar::all(0));
	cv::Mat matB(laserCloudSelNum, 1, CV_32F, cv::Scalar::all(0));
	cv::Mat matAtB(6, 1, CV_32F, cv::Scalar::all(0));
	cv::Mat matX(6, 1, CV_32F, cv::Scalar::all(0));
	*/

	const int ARR_INDEX_MAX = 30000;

	float matA[ARR_INDEX_MAX][6] = {};
	float matAt[6][ARR_INDEX_MAX];
	float matAtA[6][6] = {};
	float matB[ARR_INDEX_MAX] = {};
	float matAtB[6] = {};
	float matX[6] = {};

	PointType pointOri, coeff;

	for (int i = 0; i < arrIndex; i++) {    // can maybe have this by adding both the cor and sur coefficients together, pipeline this
		// lidar -> camera
		pointOri.x = laserCloudOriArr[i].y;   // if corner than read corner, else read the surface arrays etc
		pointOri.y = laserCloudOriArr[i].z;
		pointOri.z = laserCloudOriArr[i].x;
		// lidar -> camera
		coeff.x = coeffSelArr[i].y;
		coeff.y = coeffSelArr[i].z;
		coeff.z = coeffSelArr[i].x;
		coeff.intensity = coeffSelArr[i].intensity;
		// in camera
		float arx = (crx*sry*srz*pointOri.x + crx*crz*sry*pointOri.y - srx*sry*pointOri.z) * coeff.x
					+ (-srx*srz*pointOri.x - crz*srx*pointOri.y - crx*pointOri.z) * coeff.y
					+ (crx*cry*srz*pointOri.x + crx*cry*crz*pointOri.y - cry*srx*pointOri.z) * coeff.z;

		float ary = ((cry*srx*srz - crz*sry)*pointOri.x 
					+ (sry*srz + cry*crz*srx)*pointOri.y + crx*cry*pointOri.z) * coeff.x
					+ ((-cry*crz - srx*sry*srz)*pointOri.x 
					+ (cry*srz - crz*srx*sry)*pointOri.y - crx*sry*pointOri.z) * coeff.z;

		float arz = ((crz*srx*sry - cry*srz)*pointOri.x + (-cry*crz-srx*sry*srz)*pointOri.y)*coeff.x
					+ (crx*crz*pointOri.x - crx*srz*pointOri.y) * coeff.y
					+ ((sry*srz + cry*crz*srx)*pointOri.x + (crz*sry-cry*srx*srz)*pointOri.y)*coeff.z;

		// camera -> lidar  // fully partition A second dim, for the pipelined access
		matA[i][0] = arz;
		matA[i][1] = arx;
		matA[i][2] = ary;
		matA[i][3] = coeff.z;
		matA[i][4] = coeff.x;
		matA[i][5] = coeff.y;
		matB[i] = -coeff.intensity;
	}

	//cv::transpose(matA, matAt); // get rid of this loop, can write matAt when writing into A above, might be able to get rid of matAt 
	for(int i = 0; i < arrIndex; i++){
		for(int j = 0; j < 6; j++){
			matAt[j][i] = matA[i][j];
		}
	}

	//matAtA = matAt * matA;
	//matAtB = matAt * matB;
	for(int i = 0; i < 6; i++){
		for(int j = 0; j < 6; j++){
			for(int k = 0; k < arrIndex; k++){
				matAtA[i][j] += matAt[i][k] * matA[k][j];
				if(j == 0){
					matAtB[i] += matAt[i][k] * matB[k];
				}
			}
		}
	}

	//cv::solve(matAtA, matAtB, matX, cv::DECOMP_QR);
  //
  // use my QR linear least squares solver instead, should have same effect
  //
	int unused;
	xf::solver::gelinearsolver<float, 6/*NMAX*/, 2 /*NCU*/>(6 /*n*/, (float*)(&matAtA), 1 /*b*/, (float*)(&matAtB), 6 /*lda*/, 1 /*ldb*/, unused); 

	for(int i = 0; i < 6; i++){
		matX[i] = matAtB[i];
	}

	bool isDegenerate = false;
	float matP[6][6] = {};
	float matE[6][6] = {};
	float matV[6][6] = {};
	float matV2[6][6] = {};

	if (iterCount == 0) {

		//cv::eigen(matAtA, matE, matV);
		xf::solver::syevj<float, /* Max Size */ 6, /*Compute Unit*/ 3> (/*A size*/ 6, (float*)(&matAtA), /* leading dimension of a*/ 6, (float*)(&matE), (float*)(&matV), /* leading dimension of u*/ 6, /*unused*/ unused);

		//matV.copyTo(matV2);
		for (int i = 0; i < 6; i++){
			for(int j = 0; j < 6; j++){
				matV2[i][j] = matV[i][j];
			}
		}

		isDegenerate = false;
		float eignThre[6] = {100, 100, 100, 100, 100, 100};

		for (int i = 5; i >= 0; i--) {
			if (matE[0][i] < eignThre[i]) {
				for (int j = 0; j < 6; j++) {
					matV2[i][j] = 0;
				}
				isDegenerate = true;
			} else {
				break;
			}
		}
	}

	if (isDegenerate)
	{
#ifndef __SYNTHESIS__
        printf("LMOptimization isDegenerate = True, Take note of this to determine whether to implement inverse");
#endif

		// calculate matrix inverse
		hls::stream<float, 6*6> matrixAStrm;
		hls::stream<float, 6*6> matrixInvAStrm;

		int A_singular;
		for(int i = 0; i < 6; i++){
			for(int j = 0; j < 6; j++){
				matrixAStrm.write(matV[i][j]);
			}
		}
		xf::solver::qrInverse <6 /*RowsColsA*/, float /*InputType*/, float /*OutputType*/, xf::solver::qrInverseTraits<6, float, float> >
					(matrixAStrm, matrixInvAStrm, A_singular);

		for(int i = 0; i < 6; i++){
			for(int j = 0; j < 6; j++){
				matV[i][j] = matrixInvAStrm.read();
			}
		}

		//matP = matV.inv() * matV2;
		for(int i = 0; i < 6; i++){
			for(int j = 0; j < 6; j++){
				for(int k = 0; k < 6; k++){
					matP[i][j] += matV[i][k] * matV2[k][j];
				}
			}
		}

		float matX2[6];
		//matX.copyTo(matX2);
		for(int i = 0; i < 6; i++){
			matX2[i] = matX[i];
			matX[i] = 0;
		}

		//matX = matP * matX2;
		for(int i = 0; i < 6; i++){
			for(int j = 0; j < 6; j++){
				matX[i] += matP[i][j] * matX2[j];
			}
		}
	}

	transformIn[0] += matX[0];
	transformIn[1] += matX[1];
	transformIn[2] += matX[2];
	transformIn[3] += matX[3];
	transformIn[4] += matX[4];
	transformIn[5] += matX[5];

	float val1 = rad2deg(matX[0]);
	float val2 = rad2deg(matX[1]);
	float val3 = rad2deg(matX[2]);

	float deltaR = sqrt(val1*val1 + val2*val2 + val3*val3);

	val1 = matX[3] * 100;
	val2 = matX[4] * 100;
	val3 = matX[5] * 100; 
	float deltaT = sqrt(val1*val1 + val2*val2 + val3*val3);

	if (deltaR < 0.05 && deltaT < 0.05) {
		return true; // converged
	}
	return false; // keep optimizing
}
