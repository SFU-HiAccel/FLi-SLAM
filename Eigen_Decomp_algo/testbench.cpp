#include <iostream>
#include <stdio.h>

#include "eigen_decomp_algo.hpp"

using namespace std;

int main() {

    // Define a 3x3 Hermitian matrix
    /*float matrix[3][3] = {
        {0.3, 0.2, 0.33},
        {0.2, 0.23, 0.12},
        {0.33, 0.12, 0.18}
    };*/

    float matrix[3][3] = {
        {3.9, 4.65, 1.3},
        {4.65, 12.3, 0.52},
        {1.3, 0.52, 4.6}
    };

/* Correct inputs and outputs

Input Matrix:
[ 3.9,  4.65,  1.3, ;
 4.65,  12.3,  0.52, ;
 1.3,  0.52,  4.6, ;]
Eigenvalues:
[1.51647, 14.4687, 4.81481, ]
Eigenvectors:
[ -0.87864,  0.411099,  0.242877, ;
 0.363978,  0.905879,  -0.216571, ;
 0.30905,  0.101886,  0.945573, ;]

 */

    // Print the input matrix
    cout << "Input Matrix: " << endl << "[";
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            cout << " " << matrix[i][j] << ", ";
        }
        cout << ";";
        if(i != 2) cout << endl;
    }
    cout << "]";

    // Array to store eigenvalues
    float eigenvalues[3];

    // Array to store eigenvectors
    float eigenvectors[3][3];

    eigen_decomp_hw(matrix, eigenvalues, eigenvectors);

    // Output the results
    cout  << endl << "Eigenvalues: " << endl << "[";
    for (int i = 0; i < 3; ++i) {
        cout << eigenvalues[i] << ", ";
    }
    cout << "]" << endl;

    cout << "Eigenvectors: " << endl << "[";
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            cout << " " << eigenvectors[i][j] << ", ";
        }
        cout << ";";
        if(i != 2) cout << endl;
    }
    cout << "]"<< endl;

    return 0;
}