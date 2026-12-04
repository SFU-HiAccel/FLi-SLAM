#pragma once


void LMOptimization(float transformIn[6], float itsc[6], bool& isConverge, 
            PointXYZ surfaceLaserCloudOriArr[SSsize_Max], PointCompressed surfaceCoeffSelArr[SSsize_Max], int& surfaceArrIndex,
            PointXYZ cornerLaserCloudOriArr[CSsize_Max], PointCompressed cornerCoeffSelArr[CSsize_Max], int& cornerArrIndex)
{
    #pragma HLS inline off

	float srx = itsc[0]; // calc done in trans2affine
	float crx = itsc[1];
	float sry = itsc[2];
	float cry = itsc[3];
	float srz = itsc[4];
	float crz = itsc[5];

    int arrIndex = surfaceArrIndex + cornerArrIndex;

#ifndef __SYNTHESIS__
    //std::cout << "surfaceArrIndex = " << surfaceArrIndex << std::endl;
    //std::cout << "cornerArrIndex = " << cornerArrIndex << std::endl;
#endif

#if COSIM
#else
    if(arrIndex < 50){
        isConverge = false;
        return;
    }
#endif


	float matA[OriArrMaxSize][6];
    #pragma HLS array_partition variable=matA complete dim=2
	float matAt[6][OriArrMaxSize];
    #pragma HLS array_partition variable=matAt complete dim=1
	float matAtA[6][6];
    #pragma HLS array_partition variable=matAtA complete dim=2 // for some reason complete partitioning cause the MM below to have poor II
    //#pragma HLS bind_storage variable=matAtA type=ram_s2p impl=auto
	float matB[OriArrMaxSize];
	float matAtB[6];
    //#pragma HLS array_partition variable=matAtB complete dim=0
    //#pragma HLS bind_storage variable=matAtB type=ram_s2p impl=auto
	float matX[6];

    LM_set_zero: for(int i = 0; i < 6; i++){
        for(int j = 0; j < 6; j++){
        #pragma HLS pipeline II=1
            matAtB[j] = 0.0f;
            matAtA[i][j] = 0.0f;
        }
    }
    
    

	PointCompressed pointOri, coeff;

    LM_opt_convert_loop: for (int i = 0; i < arrIndex; i++) { //add both the cor and sur coefficients together, pipeline this
        #pragma HLS pipeline II = 1
        #pragma HLS loop_tripcount min=OriArrMaxSize max=OriArrMaxSize

        if ( i < cornerArrIndex){ // if corner then read corner, else read the surface arrays etc

            // lidar -> camera
            pointOri.x = cornerLaserCloudOriArr[i].y;   
            pointOri.y = cornerLaserCloudOriArr[i].z;
            pointOri.z = cornerLaserCloudOriArr[i].x;
            // lidar -> camera
            coeff.x = cornerCoeffSelArr[i].y;
            coeff.y = cornerCoeffSelArr[i].z;
            coeff.z = cornerCoeffSelArr[i].x;
            coeff.intensity = cornerCoeffSelArr[i].intensity;

#ifndef __SYNTHESIS__
            // Print the values on one line
            if (0) printf("Corner pointOri: (%.3f, %.3f, %.3f), coeff: (%.3f, %.3f, %.3f, %.3f)\n",
                   pointOri.x, pointOri.y, pointOri.z,
                   coeff.x, coeff.y, coeff.z, coeff.intensity);
#endif
        } else { // read surface coefficients

            int j = i - cornerArrIndex; // translated index

            // lidar -> camera
            pointOri.x = surfaceLaserCloudOriArr[j].y;   
            pointOri.y = surfaceLaserCloudOriArr[j].z;
            pointOri.z = surfaceLaserCloudOriArr[j].x;
            // lidar -> camera
            coeff.x = surfaceCoeffSelArr[j].y;
            coeff.y = surfaceCoeffSelArr[j].z;
            coeff.z = surfaceCoeffSelArr[j].x;
            coeff.intensity = surfaceCoeffSelArr[j].intensity;
#ifndef __SYNTHESIS__
            // Print the values on one line
            if (0) printf("Surface pointOri: (%.3f, %.3f, %.3f), coeff: (%.3f, %.3f, %.3f, %.3f)\n",
                   pointOri.x, pointOri.y, pointOri.z,
                   coeff.x, coeff.y, coeff.z, coeff.intensity);
#endif
        
        }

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

#ifndef __SYNTHESIS__
            // Print the rest of the values on one line
            if (0) printf("Other values (arz, arx, ary): (%.3f, %.3f, %.3f)\n",
                   arx, ary, arz);
#endif

		// camera -> lidar  // fully partition A second dim, for the pipelined access
		matA[i][0] = arz;
		matA[i][1] = arx;
		matA[i][2] = ary;
		matA[i][3] = coeff.z;
		matA[i][4] = coeff.x;
		matA[i][5] = coeff.y;
		matB[i] = -coeff.intensity;

        // add the write into matAtA here as well
		matAt[0][i] = arz;
		matAt[1][i] = arx;
		matAt[2][i] = ary;
		matAt[3][i] = coeff.z;
		matAt[4][i] = coeff.x;
		matAt[5][i] = coeff.y;
	}

    LMOpt_MM(arrIndex, matA, matAt, matB, matAtA, matAtB);

    
#ifndef __SYNTHESIS__
    if(0){
   // Print matAtA array
    printf("matAtA:\n");
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            printf("%f ", matAtA[i][j]);
        }
        printf("\n");
    }

    // Print matAtB array
    printf("matAtB:\n");
    for (int i = 0; i < 6; i++) {
        printf("%f ", matAtB[i]);
    }
    printf("\n"); 
    }
#endif

	//int unused;
	//xf::solver::gelinearsolver<float, 6/*NMAX*/, 1 /*NCU*/>(6 /*n*/, (float*)(&matAtA), 1 /*b*/, (float*)(&matAtB), 6 /*lda*/, 1 /*ldb*/, unused); 

    //float matA0[6][6];
    //float matB0[6];
    //float matX0[6];
    float matQ[6][6];
    #pragma HLS array_partition variable=matQ complete dim=0
    float matR[6][6];
    #pragma HLS array_partition variable=matR complete dim=0
    float Rii_inv[6];
    #pragma HLS array_partition variable=Rii_inv complete dim=0

    linear_least_squares</*ROWS*/6, /*COLS*/6>(matAtA /*matA0[ROWS][COLS]*/, matAtB/*matB0[ROWS]*/, matX/*matX0[COLS]*/, 
           matQ/*matQ[COLS][ROWS]*/, matR/*matR[COLS][COLS]*/, Rii_inv/*Rii_inv[COLS]*/);


#ifndef __SYNTHESIS__
    if(0){
    // Print matX array
    printf("matX:\n");
    for (int i = 0; i < 6; i++) {
        printf("%f ", matX[i]);
    }
    printf("\n"); 
    }
#endif

	transformIn[0] += matX[0];
	transformIn[1] += matX[1];
	transformIn[2] += matX[2];
	transformIn[3] += matX[3];
	transformIn[4] += matX[4];
	transformIn[5] += matX[5];

	float val1 = rad2deg(matX[0]);
	float val2 = rad2deg(matX[1]);
	float val3 = rad2deg(matX[2]);

	float deltaR = hls::sqrtf(val1*val1 + val2*val2 + val3*val3);

	val1 = matX[3] * 100.0f;
	val2 = matX[4] * 100.0f;
	val3 = matX[5] * 100.0f; 
	float deltaT = hls::sqrtf(val1*val1 + val2*val2 + val3*val3);

    isConverge = (deltaR < 0.05f && deltaT < 0.05f);
	return;
    
}
