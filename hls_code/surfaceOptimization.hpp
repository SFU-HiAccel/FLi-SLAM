#pragma once

static const int RowsA = 5;
static const int ColsA = 3;


// Functions below is for debug


#ifndef __SYNTHESIS__
// Function to print PointXYZ

static void printPointXYZ(const PointXYZ& point) {
    std::cout << "PointXYZ: (" 
              << point.x << ", " 
              << point.y << ", " 
              << point.z << ")\n";
}

// Function to print KnnToOptData
static void printKnnToOptData(const KnnToOptData& data) {
    std::cout << "farNeighbourDis: " << data.farNeighbourDis << "\n";
    
    std::cout << "neighbourPoints:\n";
    for (int i = 0; i < TOP; ++i) {
        std::cout << "  neighbourPoints[" << i << "]: ";
        printPointXYZ(data.neighbourPoints[i]);
    }
    
    std::cout << "translatedPoint: ";
    printPointXYZ(data.translatedPoint);
    
    std::cout << "oriPoint: ";
    printPointXYZ(data.oriPoint);
    
    std::cout << "streamValid: " << (data.streamValid ? "true" : "false") << "\n\n";
}
#endif



template <typename qt = surface_opt_t, typename full = float>
void surfaceOptimization(int numQPoints, hls::stream<KnnToOptData>& Knn_Results_Stream, 
        PointXYZ surfaceLaserCloudOriArr[SSsize_Max], PointCompressed surfaceCoeffSelArr[SSsize_Max], int& surfaceArrIndex){

    #pragma HLS inline off

    for(int iter = 0; iter < SurKNNqPointSize; iter++){

        #pragma HLS pipeline II = 6

        KnnToOptData KnnResults = Knn_Results_Stream.read();

        full matA0[RowsA][ColsA];
        full matB0[RowsA];
        full matX0[ColsA];

        #pragma HLS array_partition variable=matA0 complete dim=0
        #pragma HLS array_partition variable=matB0 complete dim=0
        #pragma HLS array_partition variable=matX0 complete dim=0

        for (int j = 0; j < 5; j++) {
            #pragma HLS unroll
            matA0[j][0] = full(KnnResults.neighbourPoints[j].x);
            matA0[j][1] = full(KnnResults.neighbourPoints[j].y);
            matA0[j][2] = full(KnnResults.neighbourPoints[j].z);
        }

        for(int j = 0; j < RowsA; j++){
            #pragma HLS unroll
            matB0[j] = full(-1.0);
        }
        for(int j = 0; j < ColsA; j++){
            #pragma HLS unroll
            matX0[j] = full(0.0);
        }

        // QR Decomposition
        full matQ[ColsA][RowsA];
        #pragma HLS array_partition variable=matQ complete dim=0
        full matR[ColsA][ColsA];
        #pragma HLS array_partition variable=matR complete dim=0
        full Rii_inv[ColsA];
        #pragma HLS array_partition variable=Rii_inv complete dim=0

        KnnResults.streamValid = KnnResults.streamValid && (KnnResults.farNeighbourDis < 1.0);
        
#ifndef __SYNTHESIS__
        if(0){ printf("Matrix A0 Row 1 (%f, %f, %f)\n", matA0[0][0], matA0[0][1], matA0[0][2]); printf("Matrix A0 Row 2 (%f, %f, %f)\n", matA0[1][0], matA0[1][1], matA0[1][2]); printf("Matrix A0 Row 3 (%f, %f, %f)\n", matA0[2][0], matA0[2][1], matA0[2][2]); printf("Matrix A0 Row 4 (%f, %f, %f)\n", matA0[3][0], matA0[3][1], matA0[3][2]); printf("Matrix A0 Row 5 (%f, %f, %f)\n", matA0[4][0], matA0[4][1], matA0[4][2]); }
#endif

        //if(KnnResults.streamValid){ // if it's fully unrolled and pipelined, don't need to have a conditional execution here
        //    linear_least_squares<RowsA, ColsA>(matA0, matB0, matX0, matQ, matR, Rii_inv);
        //}

        linear_least_squares<RowsA, ColsA, full>(matA0, matB0, matX0, matQ, matR, Rii_inv);


#ifndef __SYNTHESIS__
        //printf("Output matX0 (%f, %f, %f)\n", matX0[0], matX0[1], matX0[2]);
#endif


        //OptResults tempResults;

        /*package_X0: for(int i = 0; i < ColsA; i++){
            #pragma HLS unroll
            tempResults.matX0[i] = matX0[i];
        }

        package_neighbours: for(int i = 0; i < TOP; i++){
            #pragma HLS unroll
            tempResults.neighbourPoints[i] = KnnResults.neighbourPoints[i];
        }
        tempResults.translatedPoint = KnnResults.translatedPoint;
        tempResults.oriPoint = KnnResults.oriPoint;
        tempResults.streamValid = KnnResults.streamValid;*/

        qt pa = matX0[0];
        qt pb = matX0[1];
        qt pc = matX0[2];
        qt pd = qt(1.0);

        // Perform all multiplications
        qt pa_sqr = pa * pa; // pa * pa (32-bit result)
        qt pb_sqr = pb * pb; // pb * pb (32-bit result)
        qt pc_sqr = pc * pc; // pc * pc (32-bit result)

        // Perform all additions
        qt pa_pb_sum = pa_sqr + pb_sqr; // pa_sqr + pb_sqr (32-bit result)
        qt pa_pb_pc_sum = pa_pb_sum + pc_sqr; // pa_sqr + pb_sqr + pc_sqr (32-bit result)

        // Compute the inverse square root
        qt inv_ps = quantized_fast_inv_sqrt<qt>(pa_pb_pc_sum); // inv_ps

        pa *= inv_ps; 
        pb *= inv_ps; 
        pc *= inv_ps; 
        pd *= inv_ps;

        bool planeValid = true;
        check_plane_valid: for (int j = 0; j < 5; j++) {
            #pragma HLS pipeline II=1
            // Perform all multiplications
            qt pa_times_matA0_j0 = pa * matA0[j][0]; // pa * matA0[j][0] (32-bit result)
            qt pb_times_matA0_j1 = pb * matA0[j][1]; // pb * matA0[j][1] (32-bit result)
            qt pc_times_matA0_j2 = pc * matA0[j][2]; // pc * matA0[j][2] (32-bit result)

            // Perform all additions
            qt sum_pa_pb = pa_times_matA0_j0 + pb_times_matA0_j1; // pa * matA0[j][0] + pb * matA0[j][1] (32-bit result)
            qt sum_pa_pb_pc = sum_pa_pb + pc_times_matA0_j2; // pa * matA0[j][0] + pb * matA0[j][1] + pc * matA0[j][2] (32-bit result)
            qt sum_final = sum_pa_pb_pc + pd; // sum_pa_pb_pc + pd (32-bit result)

            // Compute the absolute value and check the condition
            if (hls::abs(sum_final) > qt(0.2)) {
                planeValid = false;
            }
        }

        KnnResults.streamValid = KnnResults.streamValid && (planeValid);

        // qt pd2 = pa * qt(KnnResults.translatedPoint.x) + pb * qt(KnnResults.translatedPoint.y) + pc * qt(KnnResults.translatedPoint.z) + pd;
        // Perform dynamic casting to qt type
        qt translatedPoint_x = qt(KnnResults.translatedPoint.x); // Cast to qt type
        qt translatedPoint_y = qt(KnnResults.translatedPoint.y); // Cast to qt type
        qt translatedPoint_z = qt(KnnResults.translatedPoint.z); // Cast to qt type

        // Perform all multiplications
        qt pa_times_x = pa * translatedPoint_x; // pa * translatedPoint_x (32-bit result)
        qt pb_times_y = pb * translatedPoint_y; // pb * translatedPoint_y (32-bit result)
        qt pc_times_z = pc * translatedPoint_z; // pc * translatedPoint_z (32-bit result)

        // Perform all additions
        qt sum_pa_pb = pa_times_x + pb_times_y; // pa_times_x + pb_times_y (32-bit result)
        qt sum_pa_pb_pc = sum_pa_pb + pc_times_z; // sum_pa_pb + pc_times_z (32-bit result)
        qt pd2 = sum_pa_pb_pc + pd; // sum_pa_pb_pc + pd (32-bit result)

        // qt s = qt(1.0) - qt(0.9) * hls::abs(pd2) * quantized_fast_inv_sqrt<qt>(hls::sqrt(qt(KnnResults.oriPoint.x) * qt(KnnResults.oriPoint.x)
        //        + qt(KnnResults.oriPoint.y) * qt(KnnResults.oriPoint.y) + qt(KnnResults.oriPoint.z) * qt(KnnResults.oriPoint.z)));

        // Perform dynamic casting to qt type
        qt oriPoint_x = qt(KnnResults.oriPoint.x); // Cast to qt type
        qt oriPoint_y = qt(KnnResults.oriPoint.y); // Cast to qt type
        qt oriPoint_z = qt(KnnResults.oriPoint.z); // Cast to qt type

        // Compute squares of oriPoint components
        qt oriPoint_x_sqr = oriPoint_x * oriPoint_x; // oriPoint_x^2 (32-bit result)
        qt oriPoint_y_sqr = oriPoint_y * oriPoint_y; // oriPoint_y^2 (32-bit result)
        qt oriPoint_z_sqr = oriPoint_z * oriPoint_z; // oriPoint_z^2 (32-bit result)

        // Compute sum of squares
        qt sum_ori_sqr = oriPoint_x_sqr + oriPoint_y_sqr; // oriPoint_x^2 + oriPoint_y^2 (32-bit result)
        qt sum_ori_sqr_final = sum_ori_sqr + oriPoint_z_sqr; // sum_ori_sqr + oriPoint_z^2 (32-bit result)

        // Compute square root of sum of squares
        qt sqrt_sum_ori = hls::sqrt(sum_ori_sqr_final); // sqrt(sum_ori_sqr_final) (32-bit result)

        // Compute inverse square root
        qt inv_sqrt_sum_ori = quantized_fast_inv_sqrt<qt>(sqrt_sum_ori); // 1 / sqrt(sum_ori_sqr_final) (32-bit result)

        // Compute absolute value of pd2
        qt abs_pd2 = hls::abs(pd2); // abs(pd2) (32-bit result)

        // Break down the multiplications
        qt zero_nine_times_abs_pd2 = qt(0.9) * abs_pd2; // 0.9 * abs_pd2 (32-bit result)
        qt final_mult_term = zero_nine_times_abs_pd2 * inv_sqrt_sum_ori; // 0.9 * abs_pd2 * inv_sqrt_sum_ori (32-bit result)

        // Compute the final expression
        qt s = qt(1.0) - final_mult_term; // 1.0 - final_mult_term (32-bit result)

        PointCompressed coeff;

        coeff.x = float(s * pa);
        coeff.y = float(s * pb);
        coeff.z = float(s * pc);
        coeff.intensity = float(s * pd2);

        if (s > qt(0.1) && surfaceArrIndex < SSsize_Max && KnnResults.streamValid) {
            surfaceLaserCloudOriArr[surfaceArrIndex] = KnnResults.oriPoint;
            surfaceCoeffSelArr[surfaceArrIndex] = coeff;
            surfaceArrIndex++;
        }


    }

}
