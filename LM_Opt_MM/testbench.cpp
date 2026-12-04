#include <iostream>
#include <stdio.h>
#include <cmath>

const int OriArrMaxSize = 6220;

void lm_opt_mm_hw(const int arrIndex, float matA[OriArrMaxSize][6], float matAt[6][OriArrMaxSize], float matB[OriArrMaxSize], float matAtA[6][6], float matAtB[6]);

// Function to cap the value between -50 and 50
static float capValue(float value) {
    const float cap = 10.0f;
    if (value > cap) return (std::fmod(value, cap));
    if (value < -cap) return (std::fmod(value, -cap));
    return value;
}


int main(void){

    float matA[OriArrMaxSize][6]; 
    float matAt[6][OriArrMaxSize]; 
    float matB[OriArrMaxSize]; 

    float matAtA[6][6]; 
    float matAtB[6];

    float matAtA_dev[6][6]; 
    float matAtB_dev[6];

    // Initialize matA and matAt with values including negative floats
    for (int i = 0; i < OriArrMaxSize; ++i) {
        for (int j = 0; j < 6; ++j) {
            float value = static_cast<float>((i - OriArrMaxSize / 2) * (j - 3) + 0.5);
            matA[i][j] = capValue(value); // Cap the value
            matAt[j][i] = matA[i][j]; // Since matAt is the transpose of matA
        }
    }

    // Initialize matB with values including negative floats
    for (int i = 0; i < OriArrMaxSize; ++i) {
        float value = static_cast<float>((i - OriArrMaxSize / 2) + 0.5);
        matB[i] = capValue(value); // Cap the value
    }

    // Calculate matAtA = matAt * matA
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 6; ++j) {
            matAtA[i][j] = 0;
            for (int k = 0; k < OriArrMaxSize; ++k) {
                matAtA[i][j] += matAt[i][k] * matA[k][j];
            }
        }
    }

    // Calculate matAtB = matAt * matB
    for (int i = 0; i < 6; ++i) {
        matAtB[i] = 0;
        for (int j = 0; j < OriArrMaxSize; ++j) {
            matAtB[i] += matAt[i][j] * matB[j];
        }
    }

    lm_opt_mm_hw(OriArrMaxSize, matA, matAt, matB, matAtA_dev, matAtB_dev);

    // Print matAtA for verification
    std::cout << "matAtA:" << std::endl;
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 6; ++j) {
            std::cout << matAtA[i][j] << " ";
        }
        std::cout << std::endl;
    }

    // Print matAtB for verification
    std::cout << "matAtB:" << std::endl;
    for (int i = 0; i < 6; ++i) {
        std::cout << matAtB[i] << " ";
    }
    std::cout << std::endl;

    std::cout << "FGPA matAtA:" << std::endl;
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 6; ++j) {
            std::cout << matAtA_dev[i][j] << " ";
        }
        std::cout << std::endl;
    }

    // Print matAtB for verification
    std::cout << "FPGA matAtB:" << std::endl;
    for (int i = 0; i < 6; ++i) {
        std::cout << matAtB_dev[i] << " ";
    }
    std::cout << std::endl;

}