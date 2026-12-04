#include "eigen_decomp_algo.hpp"

// implements hermitian 3x3 eigen decomposition analytically
// idea from https://hal.science/hal-01501221/document
// the paper from Charles-Alban Deledalle, Loic Denis, Sonia Tabti, Florence Tupin

void eigen_decomp_hw(float matrix[3][3], float eigenvalues[3], float eigenvectors[3][3]){

    #pragma HLS interface m_axi depth=3*3 offset=slave port=matrix  bundle=m_i1
    #pragma HLS interface m_axi depth=3 offset=slave port=eigenvalues  bundle=m_i1
    #pragma HLS interface m_axi depth=3*3 offset=slave port=eigenvectors  bundle=m_i2

    #pragma HLS INTERFACE s_axilite port=matrix bundle=control
    #pragma HLS INTERFACE s_axilite port=eigenvalues bundle=control
    #pragma HLS INTERFACE s_axilite port=eigenvectors bundle=control
    #pragma HLS INTERFACE s_axilite port=return bundle=control

    const int iter = 10;

    float matrix_dev[iter][3][3];
    float eigenvalues_dev[iter][3];
    float eigenvectors_dev[iter][3][3];

    for(int it = 0; it < iter; it++){
        TB_loop_load_matrix: for(int i = 0; i < 3; i++){
            for(int j = 0; j < 3; j++){
                #pragma HLS pipeline II=1
                matrix_dev[it][i][j] = matrix[i][j];
            }
        }
    }

    #pragma HLS array_partition variable=matrix_dev complete dim=0
    #pragma HLS array_partition variable=eigenvalues_dev complete dim=0
    #pragma HLS array_partition variable=eigenvectors_dev complete dim=0

    for(int i = 0; i < iter; i++){
        #pragma HLS pipeline II=80
        eigen_decomp(matrix_dev[i], eigenvalues_dev[i], eigenvectors_dev[i]);
    }

    TB_loop_store_eigen: for(int i = 0; i < 3; i++){
        for(int j = 0; j < 3; j++){
            #pragma HLS pipeline II=1
            eigenvectors[j][i] = eigenvectors_dev[6][j][i];
            if(i == 0){
                eigenvalues[j] = eigenvalues_dev[6][j];
            }
        }
    }

}
