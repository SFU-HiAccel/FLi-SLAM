#include "lm_opt_mm.hpp"

void lm_opt_mm_hw(const int arrIndex, float matA[OriArrMaxSize][6], float matAt[6][OriArrMaxSize], float matB[OriArrMaxSize], float matAtA[6][6], float matAtB[6])
{
    #pragma HLS interface m_axi depth=OriArrMaxSize*6 offset=slave port=matA  bundle=m_i1
    #pragma HLS interface m_axi depth=OriArrMaxSize*6 offset=slave port=matAt  bundle=m_i1
    #pragma HLS interface m_axi depth=OriArrMaxSize offset=slave port=matB  bundle=m_i1
    #pragma HLS interface m_axi depth=6*6 offset=slave port=matAtA  bundle=m_i1
    #pragma HLS interface m_axi depth=6 offset=slave port=matAtB  bundle=m_i1

    #pragma HLS INTERFACE s_axilite port=arrIndex bundle=control
    #pragma HLS INTERFACE s_axilite port=matA bundle=control
    #pragma HLS INTERFACE s_axilite port=matAt bundle=control
    #pragma HLS INTERFACE s_axilite port=matB bundle=control
    #pragma HLS INTERFACE s_axilite port=matAtA bundle=control
    #pragma HLS INTERFACE s_axilite port=matAtB bundle=control
    #pragma HLS INTERFACE s_axilite port=return bundle=control

    const int arrIndex_dev = arrIndex;

	float matA_dev[OriArrMaxSize][6];
    #pragma HLS array_partition variable=matA complete dim=2
	float matAt_dev[6][OriArrMaxSize];
    #pragma HLS array_partition variable=matAt complete dim=1
	float matAtA_dev[6][6];
    #pragma HLS array_partition variable=matAtA complete dim=2 // for some reason complete partitioning cause the MM below to have poor II
    //#pragma HLS bind_storage variable=matAtA type=ram_s2p impl=auto
	float matB_dev[OriArrMaxSize];
	float matAtB_dev[6];
    #pragma HLS array_partition variable=matAtB complete dim=0
    //#pragma HLS bind_storage variable=matAtB type=ram_s2p impl=auto

    TB_load_A_and_At: for (int i = 0; i < OriArrMaxSize; ++i) {
        for (int j = 0; j < 6; ++j) {
            matA_dev[i][j] = matA[i][j]; // Cap the value
            matAt_dev[j][i] = matAt[j][i]; // Since matAt is the transpose of matA
        }
    }

    TB_load_B: for (int i = 0; i < OriArrMaxSize; ++i) {
        matB_dev[i] = matB[i]; 
    }

    LMOpt_MM(arrIndex_dev, matA_dev, matAt_dev, matB_dev, matAtA_dev, matAtB_dev);

    TB_store_matAtA: for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 6; ++j) {
            matAtA[i][j] = matAtA_dev[i][j];
        }
    }

    for (int i = 0; i < 6; ++i) {
        matAtB[i] = matAtB_dev[i];
    }

}
