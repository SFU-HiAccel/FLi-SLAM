#pragma once

#include "definitions.h"

//#include <iostream>
//#include <vector>
const int N = N_SIZE;

void backSubstitutionAlgoWrapper(const float U[N][N], const float b[N], float x[N], float Uii_inv[N]); 

template<typename T, int n>
void backSubstitution(const T U[n][n], const T b[n], T x[n], T Uii_inv[n]) {
    #pragma HLS inline

    backSubTopLoop: for (int i = n - 1; i >= 0; --i) {
        #pragma HLS unroll
        #pragma HLS dependence variable=x type=intra false
        T partial[n];
        backSubInnerLoop: for (int z = 0; z < n; ++z) { // change to const loop bound to unroll
            #pragma HLS unroll            
            //#pragma HLS pipeline II = 1
            partial[z] = 0;

            int offset = i + 1; // Compute i + 1
            int j = offset + z; // Compute offset + z

            //int j = i + 1 + z;

            if(j < n) {
                partial[z] = U[i][j] * x[j];
                //#pragma HLS bind_op variable=partial op=fmul impl=maxdsp latency=7
            }
        }

        T sum = 0;

        backSubAccumulateLoop: for(int j = 0; j < n; j++){
                #pragma HLS unroll
                sum += partial[j];
        }


        T b_minus_sum = b[i] - sum; // Compute b[i] - sum
        x[i] = b_minus_sum * Uii_inv[i]; // Compute (b[i] - sum) * Uii_inv[i]

    }
}
