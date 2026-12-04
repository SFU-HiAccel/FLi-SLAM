#include "mgs_algo.hpp"
#include "definitions.h"

const int M = M_SIZE;
const int N = N_SIZE;

void qr_algo_hw(float A[M][N], float Q[N][M], float R[N][N], float Rii_inv[N]){


    #pragma HLS interface m_axi depth=M*N offset=slave port=A  bundle=m_i1
    #pragma HLS interface m_axi depth=M*N offset=slave port=Q  bundle=m_i1
    #pragma HLS interface m_axi depth=N*N offset=slave port=R  bundle=m_i2
    #pragma HLS interface m_axi depth=N offset=slave port=Rii_inv  bundle=m_i2

    #pragma HLS INTERFACE s_axilite port=A bundle=control
    #pragma HLS INTERFACE s_axilite port=Q bundle=control
    #pragma HLS INTERFACE s_axilite port=R bundle=control
    #pragma HLS INTERFACE s_axilite port=Rii_inv bundle=control
    #pragma HLS INTERFACE s_axilite port=return bundle=control

    float A_dev[M][N];
    float Q_dev[N][M];
    float R_dev[N][N] = {0};
    float Rii_inv_dev[N];

    TB_loop_load_A: for(int i = 0; i < M; i++){
        for(int j = 0; j < N; j++){
            #pragma HLS pipeline II=1
            A_dev[i][j] = A[i][j];
        }
    }

    #pragma HLS array_partition variable=A_dev complete dim=0
    #pragma HLS array_partition variable=Q_dev complete dim=0
    #pragma HLS array_partition variable=R_dev complete dim=0
    #pragma HLS array_partition variable=Rii_inv_dev complete dim=0

    modifiedGramSchmidt<M_SIZE, N_SIZE>(A_dev, Q_dev, R_dev, Rii_inv_dev); 


    TB_loop_store_QR: for(int i = 0; i < M; i++){
        for(int j = 0; j < N; j++){
            #pragma HLS pipeline II=1
            Q[j][i] = Q_dev[j][i];
            if(i < N){
                R[j][i] = R_dev[j][i];
            }
            if(i == 0){
                Rii_inv[j] = Rii_inv_dev[j];
            }
        }
    }

}