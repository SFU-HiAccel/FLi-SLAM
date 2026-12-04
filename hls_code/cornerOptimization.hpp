#pragma once

template <typename qt>
void cornerOptimization(int numQPoints, hls::stream<KnnToOptData>& Knn_Results_Stream, 
        PointXYZ laserCloudOriArr[CSsize_Max], PointCompressed coeffSelArr[CSsize_Max], int& arrIndex){

    #pragma HLS inline off

    corner_opt__loop: for(int qp = 0; qp < CorKNNqPointSize; qp++){

        #pragma HLS pipeline II=50 // set high II to enable resource sharing, okay since not the bottleneck

        // read data
        KnnToOptData KnnResults = Knn_Results_Stream.read();

#ifndef __SYNTHESIS__
        if(0){
            printf("Corner Opt Receive: qp %d ori_point: %s translated_point: %s farDistance: %f, streamValid %x\n", qp, p2s(KnnResults.oriPoint).c_str(), p2s(KnnResults.translatedPoint).c_str(), KnnResults.farNeighbourDis, KnnResults.streamValid);
            printf("Nearest Neighbours %s, %s, %s, %s, %s\n", p2s(KnnResults.neighbourPoints[0]).c_str(), p2s(KnnResults.neighbourPoints[1]).c_str(), p2s(KnnResults.neighbourPoints[2]).c_str(), p2s(KnnResults.neighbourPoints[3]).c_str(), p2s(KnnResults.neighbourPoints[4]).c_str());
            fflush(stdout);
        }

        // breakpoint
        if( 0 && fabs( KnnResults.oriPoint.y - (-21.287)) < 0.0001 ){
            printf("Breakpoint condition reached \n");
        } 
#endif
        const qt one_fifth = qt(0.2); 

        qt neighbourPoints[5][3];
        convert_loop: for(int j = 0; j < 5; j++){
            #pragma HLS unroll
            neighbourPoints[j][0] = qt(KnnResults.neighbourPoints[j].x);
            neighbourPoints[j][1] = qt(KnnResults.neighbourPoints[j].y);
            neighbourPoints[j][2] = qt(KnnResults.neighbourPoints[j].z);
        }

        qt cx = 0.0f, cy = 0.0f, cz = 0.0f;
        co_unroll_j: for (int j = 0; j < 5; j++) {
            #pragma HLS unroll
            cx += neighbourPoints[j][0];
            cy += neighbourPoints[j][1];
            cz += neighbourPoints[j][2];
        }
        cx *= one_fifth; cy *= one_fifth;  cz *= one_fifth;

        qt a11 = 0, a12 = 0, a13 = 0, a22 = 0, a23 = 0, a33 = 0;
        co_unroll_j2: for (int j = 0; j < 5; j++) {
            #pragma HLS unroll
            qt ax = neighbourPoints[j][0] - cx;
            qt ay = neighbourPoints[j][1] - cy;
            qt az = neighbourPoints[j][2] - cz;

            // Perform all multiplications
            qt ax_sqr = ax * ax; // ax * ax (32-bit result)
            qt ax_ay = ax * ay; // ax * ay (32-bit result)
            qt ax_az = ax * az; // ax * az (32-bit result)
            qt ay_sqr = ay * ay; // ay * ay (32-bit result)
            qt ay_az = ay * az; // ay * az (32-bit result)
            qt az_sqr = az * az; // az * az (32-bit result)

            // Perform all accumulations
            a11 += ax_sqr; // Accumulate into a11 (32-bit result)
            a12 += ax_ay; // Accumulate into a12 (32-bit result)
            a13 += ax_az; // Accumulate into a13 (32-bit result)
            a22 += ay_sqr; // Accumulate into a22 (32-bit result)
            a23 += ay_az; // Accumulate into a23 (32-bit result)
            a33 += az_sqr; // Accumulate into a33 (32-bit result)

        }
        a11 *= one_fifth; a12 *= one_fifth; a13 *= one_fifth; a22 *= one_fifth; a23 *= one_fifth; a33 *= one_fifth;

        KnnResults.streamValid = KnnResults.streamValid && (KnnResults.farNeighbourDis < 1.0f);


        qt matA1 [3][3];
        qt eigenvalues [3];
        qt eigenvectors [3][3];

        matA1[0][0] = a11; matA1[0][1] = a12; matA1[0][2] = a13;
        matA1[1][0] = a12; matA1[1][1] = a22; matA1[1][2] = a23;
        matA1[2][0] = a13; matA1[2][1] = a23; matA1[2][2] = a33;


#ifndef __SYNTHESIS__
        if(0){
            printf("Corner Opt Before Eigen Decomp: qp %d ori_point: %s translated_point: %s farDistance: %f, streamValid %x\n", qp, p2s(KnnResults.oriPoint).c_str(), p2s(KnnResults.translatedPoint).c_str(), KnnResults.farNeighbourDis, KnnResults.streamValid);
            fflush(stdout);
        }
#endif

        eigen_decomp<qt>( matA1 /*input matrix[3][3]*/, eigenvalues /*eigenvalues[3]*/, eigenvectors /*eigenvectors[3][3]*/);

        qt matD1[3];
        #pragma HLS array_partition variable=matD1 complete dim=0
        qt matV1[3][3];
        #pragma HLS array_partition variable=matV1 complete dim=0

        matD1[0] = eigenvalues[0]; matD1[1] = eigenvalues[1]; matD1[2] = eigenvalues[2];

        matV1[0][0] = eigenvectors[0][0]; matV1[0][1] = eigenvectors[0][1]; matV1[0][2] = eigenvectors[0][2];
        matV1[1][0] = eigenvectors[1][0]; matV1[1][1] = eigenvectors[1][1]; matV1[1][2] = eigenvectors[1][2];
        matV1[2][0] = eigenvectors[2][0]; matV1[2][1] = eigenvectors[2][1]; matV1[2][2] = eigenvectors[2][2];

#ifndef __SYNTHESIS__
        //printf("Eigenvalues qp: %d, %f %f %f \n", qp, matD1[0], matD1[1], matD1[2]);
        //fflush(stdout);
#endif


        qt smallest = myMin(matD1[0], matD1[1], matD1[2]);
        qt largest = myMax(matD1[0], matD1[1], matD1[2]);
        qt sum_matD1 = matD1[0] + matD1[1]; // matD1[0] + matD1[1]
        qt sum_all = sum_matD1 + matD1[2]; // matD1[0] + matD1[1] + matD1[2]
        qt sum_minus_smallest = sum_all - smallest; // sum_all - smallest
        qt middle = sum_minus_smallest - largest; // sum_all - smallest - largest
        int largestIndex = 0;
        co_p3_z_unroll: for(int z = 0; z < 3; z++){
            #pragma HLS unroll
            if(largest == matD1[z]){
                largestIndex = z;
            }
        }

        if (largest > 3 * middle) {

#ifndef __SYNTHESIS__
        if(0){
            printf("Corner Opt After if condition: qp %d ori_point: %s translated_point: %s farDistance: %f, streamValid %x\n", qp, p2s(KnnResults.oriPoint).c_str(), p2s(KnnResults.translatedPoint).c_str(), KnnResults.farNeighbourDis, KnnResults.streamValid);
            fflush(stdout);
        }
#endif

            qt x0 = qt(KnnResults.translatedPoint.x); // Xilinx eigensolver gives eigenvectors as columns, instead of the cv::eigen rows
            qt y0 = qt(KnnResults.translatedPoint.y);
            qt z0 = qt(KnnResults.translatedPoint.z);

            qt term1 = qt(0.1) * matV1[0][largestIndex]; // 0.1 * matV1[0][largestIndex]
            qt term2 = qt(0.1) * matV1[1][largestIndex]; // 0.1 * matV1[1][largestIndex]
            qt term3 = qt(0.1) * matV1[2][largestIndex]; // 0.1 * matV1[2][largestIndex]

            qt x1 = cx + term1; // cx + term1
            qt y1 = cy + term2; // cy + term2
            qt z1 = cz + term3; // cz + term3

            qt x2 = cx - term1; // cx - term1
            qt y2 = cy - term2; // cy - term2
            qt z2 = cz - term3; // cz - term3

            // qt inv_a012 = quantized_fast_inv_sqrt<qt>(((x0 - x1)*(y0 - y2) - (x0 - x2)*(y0 - y1)) * ((x0 - x1)*(y0 - y2) - (x0 - x2)*(y0 - y1)) 
            //                 + ((x0 - x1)*(z0 - z2) - (x0 - x2)*(z0 - z1)) * ((x0 - x1)*(z0 - z2) - (x0 - x2)*(z0 - z1)) 
            //                 + ((y0 - y1)*(z0 - z2) - (y0 - y2)*(z0 - z1)) * ((y0 - y1)*(z0 - z2) - (y0 - y2)*(z0 - z1)));

            // qt inv_l12 = quantized_fast_inv_sqrt<qt>((x1 - x2)*(x1 - x2) + (y1 - y2)*(y1 - y2) + (z1 - z2)*(z1 - z2));

            // qt la = (((y1 - y2)*((x0 - x1)*(y0 - y2) - (x0 - x2)*(y0 - y1)) 
            //             + (z1 - z2)*((x0 - x1)*(z0 - z2) - (x0 - x2)*(z0 - z1))) * inv_a012 ) * inv_l12;

            // qt lb = (-((x1 - x2)*((x0 - x1)*(y0 - y2) - (x0 - x2)*(y0 - y1)) 
            //             - (z1 - z2)*((y0 - y1)*(z0 - z2) - (y0 - y2)*(z0 - z1))) * inv_a012) * inv_l12;

            // qt lc = (-((x1 - x2)*((x0 - x1)*(z0 - z2) - (x0 - x2)*(z0 - z1)) 
            //             + (y1 - y2)*((y0 - y1)*(z0 - z2) - (y0 - y2)*(z0 - z1))) * inv_a012) * inv_l12;

            // Extract all subtractions and additions
            qt x0_minus_x1 = x0 - x1;
            qt x0_minus_x2 = x0 - x2;
            qt y0_minus_y1 = y0 - y1;
            qt y0_minus_y2 = y0 - y2;
            qt z0_minus_z1 = z0 - z1;
            qt z0_minus_z2 = z0 - z2;

            qt x1_minus_x2 = x1 - x2;
            qt y1_minus_y2 = y1 - y2;
            qt z1_minus_z2 = z1 - z2;

            // // Compute terms for inv_a012
            // qt cross_xy = (x0_minus_x1 * y0_minus_y2) - (x0_minus_x2 * y0_minus_y1);
            // qt cross_xz = (x0_minus_x1 * z0_minus_z2) - (x0_minus_x2 * z0_minus_z1);
            // qt cross_yz = (y0_minus_y1 * z0_minus_z2) - (y0_minus_y2 * z0_minus_z1);

            // Compute cross_xy
            qt x0_minus_x1_times_y0_minus_y2 = x0_minus_x1 * y0_minus_y2; // (x0 - x1) * (y0 - y2)
            qt x0_minus_x2_times_y0_minus_y1 = x0_minus_x2 * y0_minus_y1; // (x0 - x2) * (y0 - y1)
            qt cross_xy = x0_minus_x1_times_y0_minus_y2 - x0_minus_x2_times_y0_minus_y1; // cross_xy

            // Compute cross_xz
            qt x0_minus_x1_times_z0_minus_z2 = x0_minus_x1 * z0_minus_z2; // (x0 - x1) * (z0 - z2)
            qt x0_minus_x2_times_z0_minus_z1 = x0_minus_x2 * z0_minus_z1; // (x0 - x2) * (z0 - z1)
            qt cross_xz = x0_minus_x1_times_z0_minus_z2 - x0_minus_x2_times_z0_minus_z1; // cross_xz

            // Compute cross_yz
            qt y0_minus_y1_times_z0_minus_z2 = y0_minus_y1 * z0_minus_z2; // (y0 - y1) * (z0 - z2)
            qt y0_minus_y2_times_z0_minus_z1 = y0_minus_y2 * z0_minus_z1; // (y0 - y2) * (z0 - z1)
            qt cross_yz = y0_minus_y1_times_z0_minus_z2 - y0_minus_y2_times_z0_minus_z1; // cross_yz

            qt cross_xy_sqr = cross_xy * cross_xy;
            qt cross_xz_sqr = cross_xz * cross_xz;
            qt cross_yz_sqr = cross_yz * cross_yz;

            qt sum_cross_xy_xz = cross_xy_sqr + cross_xz_sqr; // cross_xy_sqr + cross_xz_sqr
            qt sum_a012 = sum_cross_xy_xz + cross_yz_sqr; // cross_xy_sqr + cross_xz_sqr + cross_yz_sqr
            // qt sum_a012 = cross_xy_sqr + cross_xz_sqr + cross_yz_sqr;
            qt inv_a012 = quantized_fast_inv_sqrt<qt>(sum_a012);

           // if sum_a012 is zero, than inf / nan will propagate throughout the system causing the whole thing to crash 
            KnnResults.streamValid = KnnResults.streamValid && (sum_a012 > 0.0);

            // Compute terms for inv_l12
            qt x1_minus_x2_sqr = x1_minus_x2 * x1_minus_x2;
            qt y1_minus_y2_sqr = y1_minus_y2 * y1_minus_y2;
            qt z1_minus_z2_sqr = z1_minus_z2 * z1_minus_z2;

            //qt sum_l12 = x1_minus_x2_sqr + y1_minus_y2_sqr + z1_minus_z2_sqr;
            qt sum_x1_y1 = x1_minus_x2_sqr + y1_minus_y2_sqr; // x1_minus_x2_sqr + y1_minus_y2_sqr
            qt sum_l12 = sum_x1_y1 + z1_minus_z2_sqr; // x1_minus_x2_sqr + y1_minus_y2_sqr + z1_minus_z2_sqr
            qt inv_l12 = quantized_fast_inv_sqrt<qt>(sum_l12);

            // Compute terms for la, lb, lc
            // qt la_numerator = (y1_minus_y2 * cross_xy) + (z1_minus_z2 * cross_xz);
            // qt la = (la_numerator * inv_a012) * inv_l12;

            // Compute la_numerator and la
            qt y1_minus_y2_times_cross_xy = y1_minus_y2 * cross_xy; // y1_minus_y2 * cross_xy
            qt z1_minus_z2_times_cross_xz = z1_minus_z2 * cross_xz; // z1_minus_z2 * cross_xz
            qt la_numerator = y1_minus_y2_times_cross_xy + z1_minus_z2_times_cross_xz; // la_numerator
            qt la_intermediate = la_numerator * inv_a012; // la_numerator * inv_a012
            qt la = la_intermediate * inv_l12; // la

            // qt lb_numerator = -((x1_minus_x2 * cross_xy) - (z1_minus_z2 * cross_yz));
            // qt lb = (lb_numerator * inv_a012) * inv_l12;

            // Compute lb_numerator and lb
            qt x1_minus_x2_times_cross_xy = x1_minus_x2 * cross_xy; // x1_minus_x2 * cross_xy
            qt z1_minus_z2_times_cross_yz = z1_minus_z2 * cross_yz; // z1_minus_z2 * cross_yz
            qt lb_numerator_intermediate = x1_minus_x2_times_cross_xy - z1_minus_z2_times_cross_yz; // x1_minus_x2 * cross_xy - z1_minus_z2 * cross_yz
            qt lb_numerator = -lb_numerator_intermediate; // -(x1_minus_x2 * cross_xy - z1_minus_z2 * cross_yz)
            qt lb_intermediate = lb_numerator * inv_a012; // lb_numerator * inv_a012
            qt lb = lb_intermediate * inv_l12; // lb

            // qt lc_numerator = -((x1_minus_x2 * cross_xz) + (y1_minus_y2 * cross_yz));
            // qt lc = (lc_numerator * inv_a012) * inv_l12;

            // Compute lc_numerator and lc
            qt x1_minus_x2_times_cross_xz = x1_minus_x2 * cross_xz; // x1_minus_x2 * cross_xz
            qt y1_minus_y2_times_cross_yz = y1_minus_y2 * cross_yz; // y1_minus_y2 * cross_yz
            qt lc_numerator_intermediate = x1_minus_x2_times_cross_xz + y1_minus_y2_times_cross_yz; // x1_minus_x2 * cross_xz + y1_minus_y2 * cross_yz
            qt lc_numerator = -lc_numerator_intermediate; // -(x1_minus_x2 * cross_xz + y1_minus_y2 * cross_yz)
            qt lc_intermediate = lc_numerator * inv_a012; // lc_numerator * inv_a012
            qt lc = lc_intermediate * inv_l12; // lc

            //float ld2 = (1/inv_a012) / (1/inv_l12) ;

#ifndef __SYNTHESIS__
            //printf("cornerOpt values inv_a012: %f, inv_l12: %f\n", inv_a012.to_float(), inv_l12.to_float());
            //std:fflush(stdout);
#endif
            //if(inv_a012 > qt(0.0001) ){ // inv_a012 can't be negative due to sqrt

                qt ld2 = inv_l12 / inv_a012;

                //qt s = qt(1.0) - qt(0.9) * absoluteValue<qt>(ld2);
                // qt s = qt(1.0) - qt(0.9) * hls::abs(ld2);
                qt abs_ld2 = hls::abs(ld2); // hls::abs(ld2)
                qt term_times_p9 = qt(0.9) * abs_ld2; // 0.9 * abs_ld2
                qt s = qt(1.0) - term_times_p9; // 1.0 - term

                PointCompressed coeff;

                // coeff.x = float(s * la);
                // coeff.y = float(s * lb);
                // coeff.z = float(s * lc);
                // coeff.intensity = float(s * ld2);

                // Perform all multiplications
                qt s_times_la = s * la; // s * la (32-bit result)
                qt s_times_lb = s * lb; // s * lb (32-bit result)
                qt s_times_lc = s * lc; // s * lc (32-bit result)
                qt s_times_ld2 = s * ld2; // s * ld2 (32-bit result)

                // Perform all float conversions
                coeff.x = float(s_times_la); // Convert to float
                coeff.y = float(s_times_lb); // Convert to float
                coeff.z = float(s_times_lc); // Convert to float
                coeff.intensity = float(s_times_ld2); // Convert to float

#ifndef __SYNTHESIS__
        if(0){
            printf("Corner Opt After computations: qp %d ori_point: %s translated_point: %s farDistance: %f, streamValid %x\n", qp, p2s(KnnResults.oriPoint).c_str(), p2s(KnnResults.translatedPoint).c_str(), KnnResults.farNeighbourDis, KnnResults.streamValid);
            fflush(stdout);
        }
#endif


                if (s > qt(0.1) && arrIndex < CSsize_Max && KnnResults.streamValid) {
#ifndef __SYNTHESIS__
                        if(0){
                            printf("Corner Opt inside final write: qp %d ori_point: %s translated_point: %s coeff: %s farDistance: %f, streamValid %x\n", qp, p2s(KnnResults.oriPoint).c_str(), p2s(KnnResults.translatedPoint).c_str(), p2s(coeff).c_str(), KnnResults.farNeighbourDis, KnnResults.streamValid);
                            fflush(stdout);
                        }
#endif

#ifndef __SYNTHESIS__
                    // Print the values on one line
                    // for some reason half precision causes the code below to segfault, not sure why
                    // if (1) printf("Corner Opt s: (%.3f) pointOri: %s, coeff: (%.3f, %.3f, %.3f, %.3f)\n",
                    //     s, 
                    //     p2s(KnnResults.oriPoint).c_str(),
                    //     // KnnResults.oriPoint.x, KnnResults.oriPoint.y, KnnResults.oriPoint.z,
                    //     coeff.x, coeff.y, coeff.z, coeff.intensity);
#endif
                    laserCloudOriArr[arrIndex] = KnnResults.oriPoint;
                    coeffSelArr[arrIndex] = coeff;
                    arrIndex++;
                }

            //}
        }

    }

}

