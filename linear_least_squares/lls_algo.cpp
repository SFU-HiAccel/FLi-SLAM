#include "lls_algo.hpp"
#include "definitions.h"

const int M_ = M_SIZE;
const int N_ = N_SIZE;

void lls_algo_hw(float A[M_][N_], float B[M_], float X[N_]){


    #pragma HLS interface m_axi depth=M_*N_ offset=slave port=A  bundle=m_i1
    #pragma HLS interface m_axi depth=M_ offset=slave port=B  bundle=m_i1
    #pragma HLS interface m_axi depth=N_ offset=slave port=X  bundle=m_i2

    #pragma HLS INTERFACE s_axilite port=A bundle=control
    #pragma HLS INTERFACE s_axilite port=B bundle=control
    #pragma HLS INTERFACE s_axilite port=X bundle=control
    #pragma HLS INTERFACE s_axilite port=return bundle=control

    const int iter = 10;

    float A_dev[iter][M_][N_];
    float B_dev[iter][M_];
    float X_dev[iter][N_] = {0};
    #pragma HLS array_partition variable=A_dev complete dim=0
    #pragma HLS array_partition variable=B_dev complete dim=0
    #pragma HLS array_partition variable=X_dev complete dim=0

    float matQ[iter][N_][M_];
    #pragma HLS array_partition variable=matQ complete dim=0
    float matR[iter][M_][N_];
    #pragma HLS array_partition variable=matR complete dim=0
    float Rii_inv[iter][N_];
    #pragma HLS array_partition variable=Rii_inv complete dim=0

    TB_loop_load_A: for(int i = 0; i < M_; i++){
        for(int j = 0; j < N_; j++){
            #pragma HLS pipeline II=1
            A_dev[0][i][j] = A[i][j];
        }
    }
    TB_loop_load_B: for(int i = 0; i < M_; i++){
        #pragma HLS pipeline II=1
        B_dev[0][i] = B[i];
    }
    top_level_loop: for(int i = 0; i < 10; i++){
        #pragma HLS pipeline II=1
        linear_least_squares<M_SIZE, N_SIZE>(A_dev[i], B_dev[i], X_dev[i], matQ[i], matR[i], Rii_inv[i]);
    }


    TB_loop_store_X: for(int i = 0; i < N_; i++){
        #pragma HLS pipeline II=1
        X[i] = X_dev[0][i];
    }

}