#pragma once

#ifndef __gmp_const
    #define __gmp_const const // system installed gmp has higher priority than Vitis gmp lib
#endif

#include "hls_math.h"
#include "definitions.h"


void qr_algo_hw(float A[M_SIZE][N_SIZE], float Q[N_SIZE][M_SIZE], float R[N_SIZE][N_SIZE], float Rii_inv[N_SIZE]);

// Function for adder trees with a len <= 6, this function should be edited if the len parameter is changed
template<std::size_t LEN>
float AdderTree5(float result[LEN]){

#define HARDCODE_LEN 6 // do not change without changing the adder tree

#ifndef __SYNTHESIS__
    assert(LEN <= HARDCODE_LEN);
#endif

    float partials[HARDCODE_LEN] = {0};
    #pragma HLS array_partition variable=partials complete dim=0

    AddTreeLoad: for(int i = 0; i < LEN; i++){ // load values up to LEN
        #pragma HLS unroll
        partials[i] = result[i];
    }

    float partials3[HARDCODE_LEN / 2];
    #pragma HLS array_partition variable=partials3 complete dim=0

    AddTreeLoop: for(int i = 0; i < HARDCODE_LEN/2; i++){
        #pragma HLS unroll
        partials3[i] = partials[i*2] + partials[i*2+1];
    }

    float output = partials3[0] + partials3[1] + partials3[2];

    return output; 
} 

// Function to compute dot product of two vectors
template<std::size_t LEN>
float dotProduct(float v1[LEN], float v2[LEN]) {
    float result[LEN];
    #pragma HLS array_partition variable=result complete dim=0

    dotProductLoop: for (std::size_t i = 0; i < LEN; ++i) {
        #pragma HLS pipeline II = 1
        result[i] = v1[i] * v2[i];
    }
    return AdderTree5<LEN>(result);
}

// Get L2 norm
template<std::size_t LEN>
float L2_norm(float v[LEN]) {
    float norm = hls::sqrtf(dotProduct<LEN>(v, v));
    return norm;
}

// Function to normalize a vector
template<std::size_t LEN>
void normalize(float v[LEN]) {
    float norm = L2_norm<LEN>(v);
    normalize_loop: for (std::size_t i = 0; i < LEN; ++i) {
        #pragma HLS pipeline II = 1
        v[i] /= norm;
    }
}

// Function to imp scalar division
template<std::size_t LEN>
void scal_div_wrapper(float input[LEN], float output[LEN], float divisor) {

    #pragma HLS inline off

    float temp_output[LEN];

    scal_div_div_loop: for (std::size_t i = 0; i < LEN; ++i) {
        #pragma HLS pipeline II = 1
        temp_output[i] = input[i] / divisor; // need to do this first, otherwise II is not one ...
    }

    scal_div_store_loop: for (std::size_t i = 0; i < LEN; ++i) {
        #pragma HLS pipeline II = 1
        output[i] = temp_output[i];
    }
}

static void calc_inverse(float divisor, float& Rii_inv){
    #pragma HLS inline off
    Rii_inv = 1.0f / divisor;
}

// Function to imp scalar division
template<std::size_t LEN>
void scal_div(float input[LEN], float output[LEN], const float divisor, float& Rii_inv) {

    #pragma HLS inline off

    // calculate these two in parallel
    scal_div_wrapper<LEN>( input, output, divisor);
    calc_inverse(divisor, Rii_inv);

}

// Function to imp vector subtraction
template<std::size_t LEN>
void scal_sub(float input[LEN], float output[LEN], float mult) {

    float temp_output[LEN];
    float temp_result[LEN];

    scal_sub_calc_loop: for (std::size_t i = 0; i < LEN; ++i) {
        #pragma HLS pipeline II = 1
        temp_output[i] = output[i];
        temp_result[i] = input[i] * mult;  // this also needs to be first otherwise II is not 1
    }

    scal_sub_store_loop: for (std::size_t i = 0; i < LEN; ++i) {
        #pragma HLS pipeline II = 1
        output[i] = temp_output[i] - temp_result[i];
    }
}

// Function to perform modified Gram-Schmidt QR decomposition, returns Q as transposed
// Rii_inv used in subsequent backsubstitution for compute reduction
template<int M, int N>
void modifiedGramSchmidt(float A[M][N], float Q[N][M], float R[N][N], float Rii_inv[N]) {
    #pragma HLS inline off

    //float v[N][M];

    MGS_load_loop: for (int j = 0; j < N; j++) {
        #pragma HLS pipeline II = 1
        for(int i = 0; i < M; i++){
            #pragma HLS unroll
            Q[j][i] = A[i][j];
        }
    }

    MGS_calc_loop: for (int j = 0; j < N; ++j) {
        #pragma HLS loop_tripcount min=N max=N
        R[j][j] = L2_norm<M>(Q[j]);
        scal_div<M>( Q[j], Q[j], R[j][j], Rii_inv[j]);
        MGS_inner_loop: for (int k = j + 1; k < N; k++){
            #pragma HLS loop_tripcount min=1 max=(N-1)
            R[j][k] = dotProduct<M>(Q[j], Q[k]);
            scal_sub<M>(Q[j], Q[k], R[j][k]);            
        }
    }
}