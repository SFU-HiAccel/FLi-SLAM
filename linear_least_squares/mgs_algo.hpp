#pragma once

#ifndef __gmp_const
    #define __gmp_const const // system installed gmp has higher priority than Vitis gmp lib
#endif

#include "hls_math.h"
#include "definitions.h"


void qr_algo_hw(float A[M_SIZE][N_SIZE], float Q[N_SIZE][M_SIZE], float R[N_SIZE][N_SIZE], float Rii_inv[N_SIZE]);

// Function for adder trees with a len <= 6, this function should be edited if the len parameter is changed
template<std::size_t LEN, typename qt = float>
qt AdderTree5(qt result[LEN]){

#define HARDCODE_LEN 6 // do not change without changing the adder tree

#ifndef __SYNTHESIS__
    assert(LEN <= HARDCODE_LEN);
#endif

    qt partials[HARDCODE_LEN] = {0};
    #pragma HLS array_partition variable=partials complete dim=0

    AddTreeLoad: for(int i = 0; i < LEN; i++){ // load values up to LEN
        #pragma HLS unroll
        partials[i] = result[i];
    }

    qt partials3[HARDCODE_LEN / 2];
    #pragma HLS array_partition variable=partials3 complete dim=0

    AddTreeLoop: for(int i = 0; i < HARDCODE_LEN/2; i++){
        #pragma HLS unroll
        partials3[i] = partials[i*2] + partials[i*2+1];
    }

    // qt output = partials3[0] + partials3[1] + partials3[2];
    qt sum_partials_0_1 = partials3[0] + partials3[1]; // partials3[0] + partials3[1] (32-bit result)
    qt output = sum_partials_0_1 + partials3[2]; // sum_partials_0_1 + partials3[2] (32-bit result)

    return output; 
} 

// Function to compute dot product of two vectors
template<std::size_t LEN, typename qt = float>
qt dotProduct(qt v1[LEN], qt v2[LEN]) {
    qt result[LEN];
    #pragma HLS array_partition variable=result complete dim=0

    dotProductLoop: for (std::size_t i = 0; i < LEN; ++i) {
        #pragma HLS pipeline II = 1
        result[i] = v1[i] * v2[i];
    }
    return AdderTree5<LEN, qt>(result);
}

// Get L2 norm
template<std::size_t LEN, typename qt = float>
qt L2_norm(qt v[LEN]) {
    qt norm = hls::sqrt( dotProduct<LEN, qt>(v, v) );
    return norm;
}

// Function to normalize a vector
template<std::size_t LEN, typename qt = float>
void normalize(qt v[LEN]) {
    //qt norm = L2_norm<LEN>(v);
    qt inv_norm = quantized_fast_inv_sqrt<qt>(dotProduct<LEN, qt>(v, v));
    //qt inv_norm = half(1.0)/(hls::sqrt(half((dotProduct<LEN, qt>(v, v)))));

    normalize_loop: for (std::size_t i = 0; i < LEN; ++i) {
        #pragma HLS pipeline II = 1
        v[i] *= inv_norm;
    }
}

// Function to imp scalar division
template<std::size_t LEN, typename qt = float>
void scal_div_wrapper(qt input[LEN], qt output[LEN], qt divisor) {

    #pragma HLS inline

    qt temp_output[LEN];

    qt inv_divisor = qt(1.0) / divisor;

    scal_div_div_loop: for (std::size_t i = 0; i < LEN; ++i) {
        #pragma HLS pipeline II = 1
        temp_output[i] = input[i] * inv_divisor; // need to do this first, otherwise II is not one ...
    }

    scal_div_store_loop: for (std::size_t i = 0; i < LEN; ++i) {
        #pragma HLS pipeline II = 1
        output[i] = temp_output[i];
    }
}
template<typename qt = float>
static void calc_inverse(qt divisor, qt& Rii_inv){
    #pragma HLS inline
    Rii_inv = qt(1.0) / divisor;
}

// Function to imp scalar division
template<std::size_t LEN, typename qt = float>
void scal_div(qt input[LEN], qt output[LEN], const qt divisor, qt& Rii_inv) {

    #pragma HLS inline

    // calculate these two in parallel
    scal_div_wrapper<LEN, qt>( input, output, divisor);
    calc_inverse<qt>(divisor, Rii_inv);

}

// Function to imp vector subtraction
template<std::size_t LEN, typename qt = float>
void scal_sub(qt input[LEN], qt output[LEN], qt mult) {

    qt temp_output[LEN];
    qt temp_result[LEN];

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
template<int M, int N, typename qt = float>
void modifiedGramSchmidt(const qt A[M][N], qt Q[N][M], qt R[N][N], qt Rii_inv[N]) {
    #pragma HLS inline

    //qt v[N][M];

    MGS_load_loop: for (int j = 0; j < N; j++) {
        #pragma HLS unroll
        for(int i = 0; i < M; i++){
            #pragma HLS unroll
            Q[j][i] = A[i][j];
        }
    }

    MGS_calc_loop: for (int j = 0; j < N; ++j) {
        #pragma HLS loop_tripcount min=N max=N
        //#pragma HLS pipeline II = 1
        #pragma HLS unroll
        R[j][j] = L2_norm<M, qt>(Q[j]);
        scal_div<M, qt>( Q[j], Q[j], R[j][j], Rii_inv[j]);
        MGS_inner_loop: for (int k = j + 1; k < N; k++){
            #pragma HLS unroll
            #pragma HLS loop_tripcount min=1 max=(N-1)
            R[j][k] = dotProduct<M, qt>(Q[j], Q[k]);
            scal_sub<M, qt>(Q[j], Q[k], R[j][k]);            
        }

        /*MGS_inner_loop: for (int k = 0; k < N; k++){
            #pragma HLS unroll
            #pragma HLS loop_tripcount min=1 max=(N-1)
            if(k >= j + 1){
                R[j][k] = dotProduct<M>(Q[j], Q[k]);
                scal_sub<M>(Q[j], Q[k], R[j][k]);            
            }
        }*/
    }
}