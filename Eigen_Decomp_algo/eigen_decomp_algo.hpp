#pragma once

// Charles-Alban Deledalle, Loic Denis, Sonia Tabti, Florence Tupin. Closed-form expressions of the eigen decomposition of 2 x 2 and 3 x 3 Hermitian matrices. [Research Report] Université de Lyon. 2017. ⟨hal-01501221⟩

#ifndef __gmp_const
    #define __gmp_const const // system installed gmp has higher priority than Vitis gmp lib
#endif

#include "hls_math.h"
//#include <cmath>

template <typename qt>
static void eigen_decomp(qt matrix[3][3], qt eigenvalues[3], qt eigenvectors[3][3]);

// Function to calculate the eigenvalues of a 3x3 Hermitian matrix
template <typename qt>
static void calculateEigenvalues(qt matrix[3][3], qt eigenvalues[3]) {
    #pragma HLS inline

    // Extract matrix elements
    qt a = matrix[0][0];
    qt b = matrix[1][1];
    qt c = matrix[2][2];
    qt d = matrix[0][1];
    qt e = matrix[1][2];
    qt f = matrix[0][2];

    // Compute squares
    qt d_sqr = d * d;
    qt f_sqr = f * f;
    qt e_sqr = e * e;

    // Compute scaled values
    qt _2a = qt(2.0) * a;
    qt _2b = qt(2.0) * b;
    qt _2c = qt(2.0) * c;

    // Compute intermediate subtraction results
    qt _2a_minus_b = _2a - b; // _2a - b
    qt _2a_b_c = _2a_minus_b - c; // _2a - b - c

    qt _2b_minus_a = _2b - a; // _2b - a
    qt _2b_a_c = _2b_minus_a - c; // _2b - a - c

    qt _2c_minus_a = _2c - a; // _2c - a
    qt _2c_a_b = _2c_minus_a - b; // _2c - a - b

    // Compute x1
    qt a_sqr = a * a;
    qt b_sqr = b * b;
    qt c_sqr = c * c;
    qt ab = a * b;
    qt ac = a * c;
    qt bc = b * c;

    qt sum_a_b = a_sqr + b_sqr; // a_sqr + b_sqr
    qt sum_squares = sum_a_b + c_sqr; // a_sqr + b_sqr + c_sqr

    qt sum_ab_ac = ab + ac; // ab + ac
    qt sum_products = sum_ab_ac + bc; // ab + ac + bc

    qt sum_d_f = d_sqr + f_sqr; // d_sqr + f_sqr
    qt sum_d_sqr_f_sqr_e_sqr = sum_d_f + e_sqr; // d_sqr + f_sqr + e_sqr

    qt term1_sum_squares_sum_products = sum_squares - sum_products; // sum_squares - sum_products
    qt term2_sum_d_sqr_f_sqr_e_sqr = qt(3.0) * sum_d_sqr_f_sqr_e_sqr; // 3.0 * sum_d_sqr_f_sqr_e_sqr
    qt x1 = term1_sum_squares_sum_products + term2_sum_d_sqr_f_sqr_e_sqr; // sum_squares - sum_products + 3.0 * sum_d_sqr_f_sqr_e_sqr

    // Compute x2
    // Break down term1 = _2a_b_c * _2b_a_c * _2c_a_b
    qt term1_intermediate1 = _2a_b_c * _2b_a_c; // 32-bit result
    qt term1_intermediate2 = term1_intermediate1 * _2c_a_b; // 32-bit result
    qt term1_a = term1_intermediate2; // Final 32-bit result

    // Break down term2 = 9.0 * (_2c_a_b * d_sqr + _2b_a_c * f_sqr + _2a_b_c * e_sqr)
    qt term2_part1 = _2c_a_b * d_sqr; // 32-bit result
    qt term2_part2 = _2b_a_c * f_sqr; // 32-bit result
    qt term2_part3 = _2a_b_c * e_sqr; // 32-bit result
    qt term2_sum_part1 = term2_part1 + term2_part2; // term2_part1 + term2_part2
    qt term2_sum = term2_sum_part1 + term2_part3; // term2_part1 + term2_part2 + term2_part3
    qt term2_a = qt(9.0) * term2_sum; // 32-bit result

    // Break down term3 = 54.0 * d * e * f
    qt term3_intermediate1 = d * e; // 32-bit result
    qt term3_intermediate2 = term3_intermediate1 * f; // 32-bit result
    qt term3_a = qt(54.0) * term3_intermediate2; // 32-bit result

    // Final computation of x2
    qt x2_part1 = -term1_a + term2_a; // -term1 + term2
    qt x2 = x2_part1 - term3_a; // -term1 + term2 - term3



    //qt x1 = a * a + b * b + c * c - a * b - a * c - b * c + qt(3.0) * (d_sqr + f_sqr + e_sqr);
    //qt x2 = - _2a_b_c * _2b_a_c * _2c_a_b
    //            + qt(9.0) * (_2c_a_b * d_sqr + _2b_a_c * f_sqr + _2a_b_c * e_sqr)
    //            - qt(54.0) * d * e * f;

    qt x1_sqr = x1 * x1; // x1^2
    qt x1_cube = x1_sqr * x1; // x1^3
    qt _4x1_cube = qt(4.0) * x1_cube; // 4.0 * x1^3
    qt x2_sqr = x2 * x2; // x2^2
    qt numerator_inside_sqrt = _4x1_cube - x2_sqr; // 4.0 * x1^3 - x2^2
    qt sqrt_result = hls::sqrt(numerator_inside_sqrt); // sqrt(...)

    if (x2 == qt(0.0)){ // temporary fix
        x2 = qt(0.00001);
    }
#ifndef __SYNTHESIS__
    //printf("division result values sqrt_result: %f, x2: %f\n", sqrt_result.to_float(), x2.to_float());
    //std:fflush(stdout);
#endif

    qt division_result = sqrt_result / x2; // sqrt(...) / x2
    qt atan_sqrt_4x1cube_x2_etc = hls::atan(division_result); // atan(...)

    //float atan_sqrt_4x1cube_x2_etc = hls::atanf(hls::sqrtf(4.0f * x1 * x1 * x1 - x2 * x2) / x2);
    //qt atan_sqrt_4x1cube_x2_etc = hls::atan(hls::sqrt(qt(4.0) * x1 * x1 * x1 - x2 * x2) / x2);

    const qt one_half = qt(0.5); // one half
    const qt one_third = qt(0.3333333333333333333); // one third
    const qt pi = qt(M_PI); // Precompute pi

    qt phi;
    if (x2 > qt(0.0)) {
        phi = atan_sqrt_4x1cube_x2_etc;
    } else if (x2 == qt(0.0)) { // Note to self: since floating point, this never gets used, should change to epilson range around zero
        phi = pi * one_half;
    } else {
        phi = atan_sqrt_4x1cube_x2_etc + pi;
    }

    qt a_plus_b = a + b; // a + b
    qt a_b_c = a_plus_b + c; // a + b + c
    qt sqrt_x1 = hls::sqrt(x1); // hls::sqrt(x1)
    qt _2_sqrt_x1 = qt(2.0) * sqrt_x1; // 2.0 * sqrt_x1

    qt phi_minus_pi = phi - pi; // phi - pi
    qt phi_plus_pi = phi + pi; // phi + pi

    qt cos_arg1 = phi * one_third; // phi / 3
    qt cos_arg2 = phi_minus_pi * one_third; // (phi - pi) / 3
    qt cos_arg3 = phi_plus_pi * one_third; // (phi + pi) / 3

    qt cos1 = hls::cos(cos_arg1); // cos(phi / 3)
    qt cos2 = hls::cos(cos_arg2); // cos((phi - pi) / 3)
    qt cos3 = hls::cos(cos_arg3); // cos((phi + pi) / 3)

    qt term1_b = _2_sqrt_x1 * cos1; // 2 * sqrt(x1) * cos(phi / 3)
    qt term2_b = _2_sqrt_x1 * cos2; // 2 * sqrt(x1) * cos((phi - pi) / 3)
    qt term3_c = _2_sqrt_x1 * cos3; // 2 * sqrt(x1) * cos((phi + pi) / 3)

    qt a_b_c_minus_term1 = a_b_c - term1_b; // a_b_c - term1
    eigenvalues[0] = a_b_c_minus_term1 * one_third; // (a_b_c - term1) * one_third

    qt a_b_c_plus_term2 = a_b_c + term2_b; // a_b_c + term2
    eigenvalues[1] = a_b_c_plus_term2 * one_third; // (a_b_c + term2) * one_third

    qt a_b_c_plus_term3 = a_b_c + term3_c; // a_b_c + term3
    eigenvalues[2] = a_b_c_plus_term3 * one_third; // (a_b_c + term3) * one_third

    //eigenvalues[0] = (a_b_c - _2_sqrt_x1 * hls::cos(phi * one_third)) * one_third;
    //eigenvalues[1] = (a_b_c + _2_sqrt_x1 * hls::cos((phi - qt(M_PI)) * one_third)) * one_third;
    //eigenvalues[2] = (a_b_c + _2_sqrt_x1 * hls::cos((phi + qt(M_PI)) * one_third)) * one_third;
}

// Function to calculate the eigenvectors of a 3x3 Hermitian matrix
template <typename qt>
static void calculateEigenvectors(qt matrix[3][3], qt eigenvalues[3], qt eigenvectors[3][3]) {
    #pragma HLS inline

    qt a = matrix[0][0];
    qt b = matrix[1][1];
    qt c = matrix[2][2];
    qt d = matrix[0][1];
    qt e = matrix[1][2];
    qt f = matrix[0][2];

    qt ef = e * f;
    qt de = d * e;

    calc_eigenvectors: for (int i = 0; i < 3; ++i) {
        qt lambda = eigenvalues[i]; // Current eigenvalue
        qt b_minus_lambda = b - lambda; // b - lambda
        qt c_minus_lambda = c - lambda; // c - lambda

        qt d_times_c_minus_lambda = d * c_minus_lambda; // d * (c - lambda)
        qt numerator_m = d_times_c_minus_lambda - ef; // d * (c - lambda) - e * f (32-bit subtraction)

        qt f_times_b_minus_lambda = f * b_minus_lambda; // f * (b - lambda)
        qt denominator_m = f_times_b_minus_lambda - de; // f * (b - lambda) - d * e (32-bit subtraction)


        //if (denominator_m == qt(0.0)){  // temporary fix
        //    denominator_m = qt(0.00001);
        //}

#ifndef __SYNTHESIS__
        //printf("eigenDecomp values num_m: %f, denom_m: %f\n", numerator_m.to_float(), denominator_m.to_float());
        //std:fflush(stdout);
#endif

        qt m = numerator_m / denominator_m; // m = (d * (c - lambda) - e * f) / (f * (b - lambda) - d * e)

        qt lambda_minus_c = lambda - c; // lambda - c
        qt e_times_m = e * m; // e * m
        qt numerator_eigenvec0 = lambda_minus_c - e_times_m; // lambda - c - e * m
        eigenvectors[0][i] = numerator_eigenvec0 / f; // eigenvector[0][i] = (lambda - c - e * m) / f
        eigenvectors[1][i] = m; // eigenvector[1][i] = m
        eigenvectors[2][i] = qt(1.0); // eigenvector[2][i] = 1.0

        qt eigenvec0_sqr = eigenvectors[0][i] * eigenvectors[0][i]; // eigenvector[0][i]^2
        qt eigenvec1_sqr = eigenvectors[1][i] * eigenvectors[1][i]; // eigenvector[1][i]^2
        qt eigenvec2_sqr = eigenvectors[2][i] * eigenvectors[2][i]; // eigenvector[2][i]^2

        // Break down magnitude_sqr to avoid 64-bit additions
        qt sum_eigenvec0_eigenvec1 = eigenvec0_sqr + eigenvec1_sqr; // eigenvec0_sqr + eigenvec1_sqr (32-bit addition)
        qt magnitude_sqr = sum_eigenvec0_eigenvec1 + eigenvec2_sqr; // sum_eigenvec0_eigenvec1 + eigenvec2_sqr (32-bit addition)

        qt inv_magnitude = quantized_fast_inv_sqrt<qt>(magnitude_sqr); // 1 / sqrt(magnitude^2)
        eigenvectors[0][i] *= inv_magnitude; // Normalize eigenvector[0][i]
        eigenvectors[1][i] *= inv_magnitude; // Normalize eigenvector[1][i]
        eigenvectors[2][i] *= inv_magnitude; // Normalize eigenvector[2][i]
    }

    // calc_eigenvectors: for (int i = 0; i < 3; ++i) {
    //     qt lambda = eigenvalues[i];
    //     qt m = (d * (c - lambda) - e * f) / (f * (b - lambda) - d * e);
    //     eigenvectors[0][i] = (lambda - c - e * m) / f;
    //     eigenvectors[1][i] = m;
    //     eigenvectors[2][i] = qt(1.0);

    //     // normalize eigenvector
    //     qt inv_magnitude = quantized_fast_inv_sqrt<qt>(eigenvectors[0][i]*eigenvectors[0][i] + eigenvectors[1][i]*eigenvectors[1][i] + eigenvectors[2][i]*eigenvectors[2][i]);
    //     eigenvectors[0][i] *= inv_magnitude;
    //     eigenvectors[1][i] *= inv_magnitude;
    //     eigenvectors[2][i] *= inv_magnitude;
    // }
}

template <typename qt>
static void eigen_decomp(qt matrix[3][3], qt eigenvalues[3], qt eigenvectors[3][3]){
    #pragma HLS inline

    // Calculate eigenvalues
    calculateEigenvalues<qt>(matrix, eigenvalues);

    // Calculate eigenvectors
    calculateEigenvectors<qt>(matrix, eigenvalues, eigenvectors);

}