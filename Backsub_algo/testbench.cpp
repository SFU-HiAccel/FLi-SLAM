#include <iostream>
#include <stdio.h>
#include <cmath>

#include "backSub.hpp"
#include "definitions.h"

int main(void){

    float U[N][N] = {
        {2.34, 5.35, 9.34},
        {0, 2.33, 13.23},
        {0, 0, 1.23},
    };
    float b[N] = {-1.32, 2.73, 3.78};
    float x[N] = {0};
    float Uii_inv[N] = {1/U[0][0], 1/U[1][1], 1/U[2][2]};

    printf("U Matrix: \n");
    printf("%f %f %f\n", U[0][0], U[0][1], U[0][2]);
    printf("%f %f %f\n", U[1][0], U[1][1], U[1][2]);
    printf("%f %f %f\n", U[2][0], U[2][1], U[2][2]);

    printf("B Vector: \n");
    printf("%f %f %f\n", b[0], b[1], b[2]);

    backSubstitutionAlgoWrapper(U, b, x, Uii_inv);

    printf("Finish Computation: \n");

    printf("x Vector: \n");
    printf("%f %f %f\n", x[0], x[1], x[2]);


    float recreate_B[N] = {0};

    // Test check U * x = b
    for(int j = 0; j < N; j++){
        for(int k = 0; k < N; k++){
            recreate_B[j] += U[j][k] * x[k];
        }
    }

    printf("Recreate B Vector: \n");
    printf("%f %f %f\n", recreate_B[0], recreate_B[1], recreate_B[2]);

    for(int j = 0; j < N; j++){
        if(! (abs(recreate_B[j] - b[j]) < 0.001) ){
            printf("Recreate B does not recreate properly!\n");
        }
    }

}