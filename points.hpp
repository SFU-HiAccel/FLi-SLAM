#pragma once

#ifndef __SYNTHESIS__

#include <sstream>

#endif


struct Point{ // Default PCL XYZI representation
	float x;
	float y;
	float z;
	float pad1;

	float intensity;
	float pad2;
	float pad3;
	float pad4;

    bool operator==(const Point& other) const {
        float delta = 0.001;
        return (std::abs(x - other.x) < delta) 
            && (std::abs(y - other.y) < delta) 
            && (std::abs(z - other.z) < delta);
    }

    bool operator!=(const Point& other) const {
        return !(*this == other);
    }

    Point(float _x, float _y, float _z, float _intensity) : x(_x), y(_y), z(_z), intensity(_intensity){
        pad1 = 0; pad2 = 0; pad3 = 0; pad4 = 0;   
    }

    Point() {
    }
};

struct PointCompressed { // This representation makes more sense, integrate later
    float x;
	float y; 
	float z; 
	float intensity; 

    PointCompressed(float _x, float _y, float _z, float _intensity) : x(_x), y(_y), z(_z), intensity(_intensity){

    }

    PointCompressed(){
    }
    
    PointCompressed& operator=(const PointCompressed& other) {
#ifndef __SYNTHESIS__
        //printf("%x, in point.hpp \n", &other, other.x, other.y, other.z, other.intensity);
        //std::fflush(stdout);
#endif 
        x = other.x;
        y = other.y;
        z = other.z;
        intensity = other.intensity;
        return *this;
    }

    PointCompressed(const PointCompressed &t){
        x = t.x;
        y = t.y;
        z = t.z;
        intensity = t.intensity;
    }
};

#ifndef __SYNTHESIS__
static std::ostream& operator<<(std::ostream& os, const PointCompressed& p) {
    // Customize the output format as you like
    os << "(x: " << p.x 
       << ", y: " << p.y 
       << ", z: " << p.z 
       << ", intens: " << p.intensity << ")";
    return os; // Return the stream
}
#endif 

#ifndef __SYNTHESIS__
static void printPointCloud(PointCompressed points[], int numPoints) {
    int max_print = 8;
    for (int i = 0; i < numPoints; ++i) {
        if (i >= max_print){
            return;
        }
        std::cout << points[i].x << " " << points[i].y << " " << points[i].z << " " << points[i].intensity << std::endl;
    }
}
#endif


#if defined(_HLS_HALF_H_) || defined(X_HLS_HALF_H_)

struct PointCompressedHalf {
    half x;
	half y; 
	half z; 
	half intensity; 

    PointCompressedHalf(half _x, half _y, half _z, half _intensity) : x(_x), y(_y), z(_z), intensity(_intensity){

    }

    PointCompressedHalf(){
    }
    
    PointCompressedHalf& operator=(const PointCompressedHalf& other) {
#ifndef __SYNTHESIS__
        //printf("%x, in point.hpp \n", &other, other.x, other.y, other.z, other.intensity);
        //std::fflush(stdout);
#endif 
        x = other.x;
        y = other.y;
        z = other.z;
        intensity = other.intensity;
        return *this;
    }

    PointCompressedHalf(const PointCompressedHalf &t){
        x = t.x;
        y = t.y;
        z = t.z;
        intensity = t.intensity;
    }
};

#endif

struct PointXYZ { // Point without the intensity
    float x;
	float y; 
	float z; 

    PointXYZ(float _x, float _y, float _z) : x(_x), y(_y), z(_z){
    }

    PointXYZ(){
    }

    PointXYZ& operator=(const PointXYZ& other) {
        x = other.x;
        y = other.y;
        z = other.z;
        return *this;
    }

    PointXYZ(const PointXYZ &t){
        x = t.x;
        y = t.y;
        z = t.z;
    }
};

static float pointAxis(const Point& point, const int axis){
    if(axis == 0){
        return point.x;
    } else if (axis == 1){
        return point.y;
    } else {
        return point.z;
    }
}

// compressed to point
static inline Point c2p(const PointCompressed& a) {
    Point temp(a.x, a.y, a.z, a.intensity);
    return temp;
}

static inline bool compare_points(const Point& a, const PointCompressed& b, bool approximate) {
    float delta = 0.01;
    if(approximate){
        return (std::abs(a.x - b.x) < delta) && (std::abs(a.y - b.y) < delta) && (std::abs(a.z - b.z) < delta) && (std::abs(a.intensity - b.intensity) < delta);
    } else {
        return a.x == b.x && a.y == b.y && a.z == b.z && a.intensity == b.intensity;
    }
}

