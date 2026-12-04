#include "backSub.hpp"

#include "definitions.h"

void backSubstitutionAlgoWrapper(const float U[N][N], const float b[N], float x[N], float Uii_inv[N]) {

    #pragma HLS interface m_axi depth=N*N offset=slave port=U  bundle=m_i1
    #pragma HLS interface m_axi depth=N offset=slave port=b  bundle=m_i1
    #pragma HLS interface m_axi depth=N offset=slave port=x  bundle=m_i2

    #pragma HLS INTERFACE s_axilite port=U bundle=control
    #pragma HLS INTERFACE s_axilite port=b bundle=control
    #pragma HLS INTERFACE s_axilite port=x bundle=control
    #pragma HLS INTERFACE s_axilite port=return bundle=control

    float U_dev[N][N];
    float b_dev[N];
    float x_dev[N];
    float Uii_inv_dev[N];

    TB_loop_load_U: for(int i = 0; i < N; i++){
        for(int j = 0; j < N; j++){
            #pragma HLS pipeline II=1
            U_dev[i][j] = U[i][j];
        }
        b_dev[i] = b[i];
        Uii_inv_dev[i] = Uii_inv[i];
    }

    #pragma HLS array_partition variable=U_dev complete dim=0
    #pragma HLS array_partition variable=b_dev complete dim=0
    #pragma HLS array_partition variable=x_dev complete dim=0
    #pragma HLS array_partition variable=Uii_inv_dev complete dim=0

    backSubstitution<float, N>(U_dev, b_dev, x_dev, Uii_inv_dev);

    TB_loop_store_BX: for(int i = 0; i < N; i++){
        #pragma HLS pipeline II=1
        x[i] = x_dev[i];
    }

}