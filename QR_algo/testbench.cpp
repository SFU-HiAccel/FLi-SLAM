#include <iostream>
#include <stdio.h>
#include <cmath>

#include "mgs_algo.hpp"
#include "definitions.h"

const int M = M_SIZE;
const int N = N_SIZE;

int main(void){

    float A[M][N] = {
        {2.34, 5.35, 9.34},
        {8.45, 2.33, 13.23},
        {4.23, 5.65, 1.23},
        {9.23, 9.67, 3.22},
        {1.22, 2.43, 1.32}
    };
    float Q[N][M] = {0};
    float R[N][N] = {0};

    printf("A Matrix: \n");
    printf("%f %f %f\n", A[0][0], A[0][1], A[0][2]);
    printf("%f %f %f\n", A[1][0], A[1][1], A[1][2]);
    printf("%f %f %f\n", A[2][0], A[2][1], A[2][2]);
    printf("%f %f %f\n", A[3][0], A[3][1], A[3][2]);
    printf("%f %f %f\n", A[4][0], A[4][1], A[4][2]);

    float Rii_inv[N];

    qr_algo_hw(A, Q, R, Rii_inv);

    printf("Finish Computation: \n");

    printf("Q Matrix: \n");
    printf("%f %f %f %f %f\n", Q[0][0], Q[0][1], Q[0][2], Q[0][3], Q[0][4]);
    printf("%f %f %f %f %f\n", Q[1][0], Q[1][1], Q[1][2], Q[1][3], Q[1][4]);
    printf("%f %f %f %f %f\n", Q[2][0], Q[2][1], Q[2][2], Q[2][3], Q[2][4]);

    printf("R Matrix: \n");
    printf("%f %f %f\n", R[0][0], R[0][1], R[0][2]);
    printf("%f %f %f\n", R[1][0], R[1][1], R[1][2]);
    printf("%f %f %f\n", R[2][0], R[2][1], R[2][2]);

    printf("Rii_inv vector: \n");
    printf("%f %f %f\n", Rii_inv[0], Rii_inv[1], Rii_inv[2]);


    float recreate_A[M][N] = {0};

    // Test check Q * R = A
    for(int i = 0; i < M; i++){
        for(int j = 0; j < N; j++){
            for(int k = 0; k < N; k++){
                recreate_A[i][j] += Q[k][i] * R[k][j];
            }
        }
    }

    printf("Recreate A Matrix: \n");
    printf("%f %f %f\n", recreate_A[0][0], recreate_A[0][1], recreate_A[0][2]);
    printf("%f %f %f\n", recreate_A[1][0], recreate_A[1][1], recreate_A[1][2]);
    printf("%f %f %f\n", recreate_A[2][0], recreate_A[2][1], recreate_A[2][2]);
    printf("%f %f %f\n", recreate_A[3][0], recreate_A[3][1], recreate_A[3][2]);
    printf("%f %f %f\n", recreate_A[4][0], recreate_A[4][1], recreate_A[4][2]);

    for(int i = 0; i < M; i++){
        for(int j = 0; j < N; j++){
            if(! (abs(recreate_A[i][j] - A[i][j]) < 0.001) ){
                printf("Recreate A does not recreate properly!\n");
            }
        }
    }

    // Ensure that the columns of Q are orthonormal
    for(int i = 0; i < N; i++){
        for(int j = 0; j < N; j++){
            if(i != j){
                //dot product
                float x = 0;
                for(int p = 0; p < M; p++){
                    x += Q[i][p] * Q[j][p];
                    //printf("Dot Product %f * %f = %f; x: %f \n", Q[i][p], Q[j][p], Q[i][p]*Q[j][p], x);
                } 
                if(abs(x) > 0.01){
                    printf("Q columns %d and %d, are not orthonormal! Dot product %f \n", i+1, j+1, x);
                }
            }
        }
    }

    // Assert Rii_inv is correct
    for(int i = 0; i < N; i++){
        if(! (abs(Rii_inv[i] - 1/R[i][i] < 0.001) )){
            printf("Rii_inv[%d] = %F, 1/R[i][i] = %f \n", i, Rii_inv[i], 1/R[i][i]);
        }
    }

}