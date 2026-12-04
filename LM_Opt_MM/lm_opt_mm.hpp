#pragma once

#ifndef __gmp_const
    #define __gmp_const const // system installed gmp has higher priority than Vitis gmp lib
#endif

#include "hls_math.h"
#include "definitions.h"

#include "../cosim_en.hpp"
//#define COSIM 1

#if COSIM
    const int OriArrMaxSize = 400; // change for cosim
#else
    const int OriArrMaxSize = 11200;
#endif


void lm_opt_mm_hw(const int arrIndex, float matA[OriArrMaxSize][6], float matAt[6][OriArrMaxSize], float matB[OriArrMaxSize], float matAtA[6][6], float matAtB[6]);

static void LMOpt_MM(const int arrIndex, float matA[OriArrMaxSize][6], float matAt[6][OriArrMaxSize], float matB[OriArrMaxSize], float matAtA[6][6], float matAtB[6])
{
    #pragma HLS inline off

    const int PAR_FACTOR = 16; // keep this a power of 2 for modulus resource savings etc., WX: may not be necessary, can change to 10 for very minor resource savings

    float matAtA_expand[PAR_FACTOR][6][6] = {};
    #pragma HLS array_partition variable=matAtA_expand complete dim=2
    #pragma HLS array_partition variable=matAtA_expand complete dim=3


    float matAtB_expand[PAR_FACTOR][6] = {};
    #pragma HLS array_partition variable=matAtB_expand complete dim=2

	//matAtA = matAt * matA;
	//matAtB = matAt * matB;
    LM_opt_MM_loop: 
    for(int k = 0; k < arrIndex; k++){  // Only calculate the upper right triangle
    #pragma HLS loop_tripcount min=OriArrMaxSize max=OriArrMaxSize
    #pragma HLS pipeline II = 1
        MM_i_loop: for(int i = 0; i < 6; i++){
        #pragma HLS unroll
            MM_j_loop: for(int j = 0; j <= i; j++){
            #pragma HLS unroll

                matAtA_expand[k % PAR_FACTOR][i][j] += matAt[i][k] * matA[k][j];
                
            }

            matAtB_expand[k % PAR_FACTOR][i] += matAt[i][k] * matB[k];
                
        }
	}

    accumulate: for(int p = 0; p < PAR_FACTOR; p++){
        #pragma HLS pipeline II = 8
        for(int i = 0; i < 6; i++){
            #pragma HLS unroll
            for(int j = 0; j <=i; j++){
                #pragma HLS unroll
                #pragma HLS bind_op variable=matAtA op=fadd impl=fulldsp latency=8
                matAtA[i][j] += matAtA_expand[p][i][j];
            }
            matAtB[i] += matAtB_expand[p][i];
        }
    }

    LM_opt_mirrorAtA_i_loop: for(int i = 0; i < 6; i++){ 
    #pragma HLS unroll
        mirrorAtA_j_loop: for(int j = 0; j < i; j++){
        #pragma HLS unroll
            matAtA[j][i] = matAtA[i][j];
        }
	}

}
