#pragma once

#ifndef __gmp_const
    #define __gmp_const const // system installed gmp has higher priority than Vitis gmp lib
#endif

#include "hls_math.h"
#include "definitions.h"

#include "mgs_algo.hpp"
#include "backSub.hpp"

void lls_algo_hw(float A[M_SIZE][N_SIZE], float B[M_SIZE], float X[N_SIZE]);

template<int ROWS, int COLS, typename qt = float>
void linear_least_squares(const qt matA0[ROWS][COLS], qt matB0[ROWS], qt matX0[COLS], qt matQ[COLS][ROWS], qt matR[COLS][COLS], qt Rii_inv[COLS]){

    // QR Decomposition with the MGS algorithm
    modifiedGramSchmidt<ROWS, COLS>(matA0, matQ, matR, Rii_inv);

#ifndef __SYNTHESIS__
    #define LMOptPrint 0

    if(LMOptPrint){
        if (0) {
            printf("Matrix Q Row 1 (%f, %f, %f, %f, %f, %f)\n", matQ[0][0], matQ[0][1], matQ[0][2], matQ[0][3], matQ[0][4], matQ[0][5]);
            printf("Matrix Q Row 2 (%f, %f, %f, %f, %f, %f)\n", matQ[1][0], matQ[1][1], matQ[1][2], matQ[1][3], matQ[1][4], matQ[1][5]);
            printf("Matrix Q Row 3 (%f, %f, %f, %f, %f, %f)\n", matQ[2][0], matQ[2][1], matQ[2][2], matQ[2][3], matQ[2][4], matQ[2][5]);
            printf("Matrix Q Row 4 (%f, %f, %f, %f, %f, %f)\n", matQ[3][0], matQ[3][1], matQ[3][2], matQ[3][3], matQ[3][4], matQ[3][5]);
            printf("Matrix Q Row 5 (%f, %f, %f, %f, %f, %f)\n", matQ[4][0], matQ[4][1], matQ[4][2], matQ[4][3], matQ[4][4], matQ[4][5]);
            printf("Matrix Q Row 6 (%f, %f, %f, %f, %f, %f)\n", matQ[5][0], matQ[5][1], matQ[5][2], matQ[5][3], matQ[5][4], matQ[5][5]);
        }
    }


    if(0){ printf("Matrix Q Row 1 (%f, %f, %f, %f, %f)\n", matQ[0][0], matQ[0][1], matQ[0][2], matQ[0][3], matQ[0][4]); printf("Matrix Q Row 2 (%f, %f, %f, %f, %f)\n", matQ[1][0], matQ[1][1], matQ[1][2], matQ[1][3], matQ[1][4]); printf("Matrix Q Row 3 (%f, %f, %f, %f, %f)\n", matQ[2][0], matQ[2][1], matQ[2][2], matQ[2][3], matQ[2][4]);}
#endif
#ifndef __SYNTHESIS__
    if(LMOptPrint){
        if (0) {
            printf("Matrix R Row 1 (%f, %f, %f, %f, %f, %f)\n", matR[0][0], matR[0][1], matR[0][2], matR[0][3], matR[0][4], matR[0][5]);
            printf("Matrix R Row 2 (%f, %f, %f, %f, %f, %f)\n", matR[1][0], matR[1][1], matR[1][2], matR[1][3], matR[1][4], matR[1][5]);
            printf("Matrix R Row 3 (%f, %f, %f, %f, %f, %f)\n", matR[2][0], matR[2][1], matR[2][2], matR[2][3], matR[2][4], matR[2][5]);
            printf("Matrix R Row 4 (%f, %f, %f, %f, %f, %f)\n", matR[3][0], matR[3][1], matR[3][2], matR[3][3], matR[3][4], matR[3][5]);
            printf("Matrix R Row 5 (%f, %f, %f, %f, %f, %f)\n", matR[4][0], matR[4][1], matR[4][2], matR[4][3], matR[4][4], matR[4][5]);
            printf("Matrix R Row 6 (%f, %f, %f, %f, %f, %f)\n", matR[5][0], matR[5][1], matR[5][2], matR[5][3], matR[5][4], matR[5][5]);
        }
    }

    if(0){ printf("Matrix R Row 1 (%f, %f, %f)\n", matR[0][0], matR[0][1], matR[0][2]); printf("Matrix R Row 2 (%f, %f, %f)\n", matR[1][0], matR[1][1], matR[1][2]); printf("Matrix R Row 3 (%f, %f, %f)\n", matR[2][0], matR[2][1], matR[2][2]); }
#endif

    // (Q^T) * b, Q is already transposed
    qt matY_[ROWS][COLS] = {};
    qt matY[COLS] = {};
    #pragma HLS array_partition variable=matY_ complete dim=0
    QR_mm_c: for(int r = 0; r < ROWS; r++){
    #pragma HLS unroll factor = ROWS
    #pragma HLS pipeline II = 1
        QR_mm_r: for (int c = 0; c < COLS; c++){
            #pragma HLS unroll
            //#pragma HLS dependence variable=matY inter false
            matY_[r][c] = matQ[c][r] * matB0[r];
        }
    }

    QR_mm_accumulate: for (int c = 0; c < COLS; c++){
    #pragma HLS unroll factor = COLS
    #pragma HLS pipeline II = 1
        QR_mm_acc_inner: for(int r = 0; r < ROWS; r++){
        //#pragma HLS pipeline II = 1 
        #pragma HLS unroll 
            matY[c] += matY_[r][c];
        }
    }

#ifndef __SYNTHESIS__
    if(0){printf("Matmul matY (%f, %f, %f)\n", matY[0], matY[1], matY[2]);}
    if ( LMOptPrint && 0) { printf("Matmul matY (%f, %f, %f, %f, %f, %f)\n", matY[0], matY[1], matY[2], matY[3], matY[4], matY[5]); }

#endif

    // Solve system of linear equations with triangular coefficient matrix
    // Rx = y
    //int unused;
    //xf::solver::trtrs<float, 3 /*NMAX*/, 1 /*NCU*/>( 'U' /*uplo*/, 3 /*m*/, (float*)(&matR), 1 /*b*/, (float*)(&matY), 3 /*lda*/,  1/*ldb*/, unused);
    
    backSubstitution<qt, COLS>(matR, matY, matX0, Rii_inv);

#ifndef __SYNTHESIS__
    if ( LMOptPrint && 0) { printf("Matmul matX0 (%f, %f, %f, %f, %f, %f)\n", matX0[0], matX0[1], matX0[2], matX0[3], matX0[4], matX0[5]); }
#endif
}
