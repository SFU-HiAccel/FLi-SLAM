#include <iostream>
#include <stdio.h>
#include <cmath>

#include "lls_algo.hpp"
#include "definitions.h"

const int M_ = M_SIZE;
const int N_ = N_SIZE;

int main(void){

    float A[M_][N_] = {
        {2.34, 5.35, 9.34},
        {8.45, 2.33, 13.23},
        {4.23, 5.65, 1.23},
        {9.23, 9.67, 3.22},
        {1.22, 2.43, 1.32}
    };
    float B[M_] = {-1.0f, -1.0f, -1.0f, -1.0f, -1.0f};
    float X[N_] = {0};

    printf("A Matrix: \n");
    printf("%f %f %f\n", A[0][0], A[0][1], A[0][2]);
    printf("%f %f %f\n", A[1][0], A[1][1], A[1][2]);
    printf("%f %f %f\n", A[2][0], A[2][1], A[2][2]);
    printf("%f %f %f\n", A[3][0], A[3][1], A[3][2]);
    printf("%f %f %f\n", A[4][0], A[4][1], A[4][2]);


    lls_algo_hw(A, B, X);

    printf("Finish Computation: \n");

    printf("\nB Array: \n");
    for(int i = 0; i < M_; i++) {
        printf("%f\n", B[i]);
    }

    printf("\nX Array: \n");
    for(int i = 0; i < N_; i++) {
        printf("%f\n", X[i]);
    }

    // Perform matrix multiplication B' = A * X
    float B_prime[M_] = {0};
    for(int i = 0; i < M_; i++) {
        for(int j = 0; j < N_; j++) {
            B_prime[i] += A[i][j] * X[j];
        }
    }

    printf("\nB Prime Array: \n");
    for(int i = 0; i < M_; i++) {
        printf("%f\n", B_prime[i]);
    }

    // Compare B and B_prime
    int test_passes = 1;
    for(int i = 0; i < M_; i++) {
        if (fabs(B[i] - B_prime[i]) > 1e-6) {  // using a tolerance for floating point comparison
            test_passes = 0;
            break;
        }
    }


    // Define the solution vector X
    float _X[3] = {0.0162, -0.1263, -0.0568};

    // Define the computed B_prime vector
    float _B_prime[5] = {-1.1684, -0.9090, -0.7153, -1.2553, -0.3622};

    // Print the solution for X
    printf("\nMatlab Solution for X:\n");
    for(int i = 0; i < 3; i++) {
        printf("    %.4f\n", _X[i]);
    }

    // Print the result of A * X
    printf("\nB_prime (A * X):\n");
    for(int i = 0; i < 5; i++) {
        printf("   %.4f\n", _B_prime[i]);
    }


}