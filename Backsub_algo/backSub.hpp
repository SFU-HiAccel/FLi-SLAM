#pragma once

#include "definitions.h"

//#include <iostream>
//#include <vector>
const int N = N_SIZE;

void backSubstitutionAlgoWrapper(const float U[N][N], const float b[N], float x[N], float Uii_inv[N]); 

template<typename T, int n>
void backSubstitution(const T U[n][n], const T b[n], T x[n], T Uii_inv[n]) {
    #pragma HLS inline off

    backSubTopLoop: for (int i = n - 1; i >= 0; --i) {
        //#pragma HLS pipeline II = 1
        #pragma HLS dependence variable=x type=intra false
        T partial[n];
        backSubInnerLoop: for (int z = 0; z < n; ++z) { // change to const loop bound to unroll
            //#pragma HLS unroll            
            #pragma HLS pipeline II = 1
            partial[z] = 0;

            int j = i + 1 + z;
            if(j < n) {
                partial[z] = U[i][j] * x[j];
                #pragma HLS bind_op variable=partial op=fmul impl=maxdsp latency=7
            }
        }

        T sum = 0;

        backSubAccumulateLoop: for(int j = 0; j < n; j++){ 
                #pragma HLS unroll
                sum += partial[j];
        }



        x[i] = (b[i] - sum) * Uii_inv[i];
        #pragma HLS bind_op variable=x op=fmul impl=maxdsp latency=7
        #pragma HLS bind_op variable=x op=fsub impl=fulldsp latency=12
    }
}

/* int main() {
    std::vector<std::vector<double>> U = {
        {1, 2, 3},
        {0, 4, 5},
        {0, 0, 6}
    };

    std::vector<double> b = {9, 8, 6};

    std::vector<double> x = backSubstitution(U, b);

    std::cout << "Solution vector x:" << std::endl;
    for (size_t i = 0; i < x.size(); ++i) {
        std::cout << "x[" << i << "] = " << x[i] << std::endl;
    }

    return 0;
} */
