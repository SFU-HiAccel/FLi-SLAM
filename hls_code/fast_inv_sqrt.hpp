static float fast_inv_sqrt_original( float number )
{
    #pragma HLS inline
    // From https://en.wikipedia.org/wiki/Fast_inverse_square_root
    // and https://www.youtube.com/watch?v=p8u_k2LIZyo

	int i;
	float x2, y;
	const float threehalfs = 1.5F;

	x2 = number * 0.5F;
	y  = number;
	i  = * ( int * ) &y;						// evil floating point bit level hacking
	i  = 0x5f3759df - ( i >> 1 );               // perform sqrt and account for constants in log2 format
	y  = * ( float * ) &i;
	y  = y * ( threehalfs - ( x2 * y * y ) );   // 1st iteration
	y  = y * ( threehalfs - ( x2 * y * y ) );   // 2nd iteration, this can be removed

	return y;
}

static float fast_inv_sqrt_v2( float x )
{
    #pragma HLS inline
    // https://www.mdpi.com/1099-4300/23/1/86
    //Improving the Accuracy of the Fast Inverse Square Root by Modifying Newton–Raphson Corrections by Cezary J. Walczyk 1ORCID,Leonid V. Moroz 2 andJan L. Cieśliński 1,*ORCID

    float halfx = 0.5f * x;
	int i  = * ( int * ) & x;					
	i  = 0x5f376908 - ( i >> 1 );               
	float y  = * ( float * ) &i;
    y *= 1.50087896f - halfx*y*y;
    //y *= 1.50000057f - halfx*y*y;
	return y;
}


static float quant_fast_inv_sqrt_v2( float x )
{
    #pragma HLS inline
    // https://www.mdpi.com/1099-4300/23/1/86
	// quantized version of above

#ifndef __SYNTHESIS__

	//printf("quant_fast_inv_sqrt_v2: %f\n", x);

#endif

	typedef ap_fixed<32, 14> q_t; 

	q_t q_x = q_t(x);
    q_t q_halfx = q_t(0.5) * q_x;

	// continue here

	int i  = * ( int * ) & x;					
	i  = 0x5f376908 - ( i >> 1 );               
	float y  = * ( float * ) &i;
	q_t q_y = q_t(y);
    q_y *= q_t(1.50087896) - q_halfx * q_y * q_y;
    //y *= 1.50000057f - halfx*y*y;
	return float(q_y);
}


template <typename T>
static T fixed_cast_float_fast_inv_sqrt_v2( T fixed_number )
{
    #pragma HLS inline
    // https://www.mdpi.com/1099-4300/23/1/86
	// quantized version of above but input is fixed point, then cast into float

#ifndef __SYNTHESIS__

	//printf("quant_fast_inv_sqrt_v2: %f\n", x);

#endif

	float x = float(fixed_number);

	typedef ap_fixed<32, 14> q_t; 

	q_t q_x = q_t(fixed_number);
    q_t q_halfx = q_t(0.5) * q_x;

	// continue here

	int i  = * ( int * ) & x;					
	i  = 0x5f376908 - ( i >> 1 );               
	float y  = * ( float * ) &i;
	q_t q_y = q_t(y);
    q_y *= q_t(1.50087896) - q_halfx * q_y * q_y;
    //y *= 1.50000057f - halfx*y*y;
	return T(q_y);
}

static float fast_inv_sqrt( float number )
{
    #pragma HLS inline off  
	//return fast_inv_sqrt_original(number);
	//return fast_inv_sqrt_v2(number);
	return quant_fast_inv_sqrt_v2(number);
}

template <typename T>
static T quantized_fast_inv_sqrt( T fixed_number ){
	#pragma HLS inline

	// note to self, see if can use direct sqrt and division instead
	//return  fixed_cast_float_fast_inv_sqrt_v2<T>(fixed_number);
	return T(1)/hls::sqrt(fixed_number);
}
