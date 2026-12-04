#pragma once

#ifndef __SYNTHESIS__

#include <sstream>
static std::string p2s(const PointXYZ& p) {
    std::stringstream ss;
    ss << "(" << p.x << ", " << p.y << ", " << p.z << ")";
    return ss.str();
}
static std::string p2s(const PointCompressed& p) {
    std::stringstream ss;
    ss << "(" << p.x << ", " << p.y << ", " << p.z << ", " << p.intensity << ")";
    return ss.str();
}
#endif



static float pointAxis(const PointCompressed& point, const int axis){
    if(axis == 0){
        return point.x;
    } else if (axis == 1){
        return point.y;
    } else {
        return point.z;
    }
}

template <typename T>
static T myMax(const T& val1, const T& val2, const T& val3){
    T largest = val1;
    if(val2 > largest) largest = val2;
    if(val3 > largest) largest = val3;
    return largest;
}

template <typename T>
static T myMin(const T& val1, const T& val2, const T& val3){
    T smallest = val1;
    if(val2 < smallest) smallest = val2;
    if(val3 < smallest) smallest = val3;
    return smallest;
}


static PointXYZ pC2pX(const PointCompressed& point){
    PointXYZ tempPoint(point.x, point.y, point.z);
    return tempPoint;
}

struct PointCompressedAndIndex { 
    PointCompressed point;
    int index;
    PointCompressedAndIndex(PointCompressed _point, int _index) : point(_point), index(_index){
    }

    PointCompressedAndIndex(){
    }
};

struct KnnMetaData {
};

struct KnnToOptData{
    float farNeighbourDis;
    PointXYZ neighbourPoints[TOP];
    PointXYZ translatedPoint;
    PointXYZ oriPoint;
    bool streamValid;
};

static void extractPoint(const INTERFACE_t a, PointCompressed& temp){
    #pragma HLS inline off
    ap_uint<32> x_ = a.range( 0 * FLOAT_WIDTH + (FLOAT_WIDTH - 1), 0 * FLOAT_WIDTH); 
    ap_uint<32> y_ = a.range( 1 * FLOAT_WIDTH + (FLOAT_WIDTH - 1), 1 * FLOAT_WIDTH);
    ap_uint<32> z_ = a.range( 2 * FLOAT_WIDTH + (FLOAT_WIDTH - 1), 2 * FLOAT_WIDTH);
    ap_uint<32> intens_ = a.range( 3 * FLOAT_WIDTH + (FLOAT_WIDTH - 1), 3 * FLOAT_WIDTH);

    temp.x = *(float*)(&x_);
    temp.y = *(float*)(&y_);
    temp.z = *(float*)(&z_);
    temp.intensity = *(float*)(&intens_);
}

static void packIntegers(const int a, const int b, const int c, const int d, INTERFACE_t &result) {
    #pragma HLS inline
    // Convert the 32-bit integers to 32-bit unsigned types
    ap_uint<32> a_ = *reinterpret_cast<const ap_uint<32>*>(&a);
    ap_uint<32> b_ = *reinterpret_cast<const ap_uint<32>*>(&b);
    ap_uint<32> c_ = *reinterpret_cast<const ap_uint<32>*>(&c);
    ap_uint<32> d_ = *reinterpret_cast<const ap_uint<32>*>(&d);

    // Pack each 32-bit value into the corresponding 32-bit segment of the 128-bit interface
    result.range(0 * 32 + (32 - 1), 0 * 32) = a_;
    result.range(1 * 32 + (32 - 1), 1 * 32) = b_;
    result.range(2 * 32 + (32 - 1), 2 * 32) = c_;
    result.range(3 * 32 + (32 - 1), 3 * 32) = d_;
}

void pointAssociateToMap(const PointCompressed& pi, PointCompressed& po, const float t[4][4])
{
    #pragma HLS inline off
    po.x = t[0][0] * pi.x + t[0][1] * pi.y + t[0][2] * pi.z + t[0][3];
    po.y = t[1][0] * pi.x + t[1][1] * pi.y + t[1][2] * pi.z + t[1][3];
    po.z = t[2][0] * pi.x + t[2][1] * pi.y + t[2][2] * pi.z + t[2][3];
    po.intensity = pi.intensity;
}

float sinWrapper(float input){
    #pragma HLS inline
    return hls::sinf(input);
}

float cosWrapper(float input){
    #pragma HLS inline
    return hls::cosf(input);
}

void getTransformation (float x, float y, float z,
                   float roll, float pitch, float yaw,
                   float t[4][4])
{
    #pragma HLS inline

    // add these pipelines in, hopefully can fix HLS sine / cos outputs issue
    float inputs[3];
    float outputs[3];

    inputs[0] = yaw;
    inputs[1] = pitch;
    inputs[2] = roll;

    for(int i = 0; i < 3; i++){
        #pragma HLS pipeline II = 10
        outputs[i] = cosWrapper(inputs[i]);
    }

    float A = outputs[0];
    float C  = outputs[1];
    float E = outputs[2];

    for(int i = 0; i < 3; i++){
        #pragma HLS pipeline II = 10
        outputs[i] = sinWrapper(inputs[i]);
    }

    float B = outputs[0];
    float D  = outputs[1];
    float F = outputs[2];

    float DE = D*E;
    float DF = D*F;

#ifndef __SYNTHESIS__
    if(0){
        printf("getTransformation \n");
        printf("A %f B %f C %f D %f E %f F %f \n", A, B, C, D, E, F);
    }
#endif

    //#pragma HLS bind_op op=fadd variable=t latency=4
    //#pragma HLS bind_op op=fsub variable=t latency=4

    t [0][0] = A*C;  
    t [0][1] = A*DF - B*E;  
    t [0][2] = B*F + A*DE;  
    t [0][3] = x;
    t [1][0] = B*C;  
    t [1][1] = A*E + B*DF;  
    t [1][2] = B*DE - A*F;  
    t [1][3] = y;
    t [2][0] = -D;   
    t [2][1] = C*F;         
    t [2][2] = C*E;         
    t [2][3] = z;
    t [3][0] = 0.0f;    
    t [3][1] = 0.0f;           
    t [3][2] = 0.0f;           
    t [3][3] = 1.0f;
}

void trans2Affine3f(float transformIn[6], float t[4][4], float itsc[6]) 
{
    #pragma HLS inline off
    getTransformation(transformIn[3], transformIn[4], transformIn[5], transformIn[0], transformIn[1], transformIn[2], t);

    // itsc: input transform sine cos
	itsc[0] = sinWrapper(transformIn[1]); // taken from first step of LMOptimization
	itsc[1] = cosWrapper(transformIn[1]);
	itsc[2] = sinWrapper(transformIn[2]);
	itsc[3] = cosWrapper(transformIn[2]);
	itsc[4] = sinWrapper(transformIn[0]);
	itsc[5] = cosWrapper(transformIn[0]);
}

void load_node_cache(INTERFACE_t TreeNodes[(STN_Max_Size*FLOAT_WIDTH - 1) / DWIDTH + 1], float* TreeNodesCache, size_t NodesSize){
    #pragma HLS inline
    count_t count = 0;
    int load_size_dwidth = (NodesSize*FLOAT_WIDTH - 1) / DWIDTH + 1;

    load_node_cache_loop: for(int i = 0; i < load_size_dwidth; i++){
    #pragma HLS pipeline II=1
    #pragma HLS loop_tripcount min=64 max=256
        INTERFACE_t temp = TreeNodes[i];
        load_node_cache_loop_unpack: for(int j = 0; j < DWIDTH/FLOAT_WIDTH; j++){
        #pragma HLS unroll
            if(count < NodesSize){
                ap_uint<FLOAT_WIDTH> temp_read = temp.range(j*FLOAT_WIDTH + (FLOAT_WIDTH - 1), j*FLOAT_WIDTH);
                TreeNodesCache[i*(DWIDTH/FLOAT_WIDTH) + j] = *(float*)(&temp_read);
            }   
            count++;
        }
    }
}

void write_out_profiling(int index, int arrPtr[MAX_PROFILE_SIZE], INTERFACE_t output[surfaceTreeBucketsMaxDepth]){
    #pragma HLS inline off

    int iterSize = ((index - 1) / 4) + 1; // ceil_div. Div by 4 bc 128 bits / 32 bits is 4.

    const int tripcount = MAX_PROFILE_SIZE/4;

    write_profile_loop: for(int i = 0; i < iterSize; i++){
        #pragma HLS pipeline II = 1
        #pragma HLS loop_tripcount min=tripcount max=tripcount
        INTERFACE_t temp;
        int baseAddr = i*4;
        int a = (baseAddr + 0 < index) ? arrPtr[baseAddr + 0] : 0;
        int b = (baseAddr + 1 < index) ? arrPtr[baseAddr + 1] : 0;
        int c = (baseAddr + 2 < index) ? arrPtr[baseAddr + 2] : 0;
        int d = (baseAddr + 3 < index) ? arrPtr[baseAddr + 3] : 0;

        packIntegers(a, b, c, d, temp);
        output[i] = temp;
    }
}

void load_and_sort_points(size_t ScanSize, INTERFACE_t ScannedPoints[SSsize_Max], const float t[4][4], int TDepth, float TreeNodesCache[STN_Max_Size], 
        PointCompressed ScannedPoints_Cache[SSsize_Max], PointCompressed TranslatedPoints_Cache[SSsize_Max], int PointsSortList[SSsize_Max], bool BucketHitList[STN_Max_Size]){

    #pragma HLS inline
    
    // Read Scanned Points
    load_and_sort_points_loop: for(int i = 0; i < ScanSize; i++){
        #pragma HLS pipeline II=1
        #pragma HLS loop_tripcount min=SSsize_Max max=SSsize_Max
        PointCompressed tempPoint;
        INTERFACE_t temp128 = ScannedPoints[i];
        extractPoint(temp128, tempPoint);

        PointCompressed pointTrans;

        // do point associate to map
        pointAssociateToMap(tempPoint, pointTrans, t);

        int offset = 0;

        tree_traversal_loop: for(int depth = 0; depth < T_Max_Depth; depth++){
            #pragma HLS unroll
            if(depth < TDepth){
                int axis = depth % 3;

                bool rightBranch = TreeNodesCache[offset] < pointAxis(pointTrans, axis);
                int delta = (rightBranch) ? 2 : 1;

                offset *= 2;
                offset += delta;
            }
        }

        int treeLayerOffset = offset - ((1 << (int)floor( hls::log2f(offset + 1))) - 1 ); // Double check this is log2, it should be though

#ifndef __SYNTHESIS__
        //printf("load_and_sort_points, 128bit: %x ori_point: %s translated_point: %s treeLayerOffset: %d offset: %d\n", temp128.to_uint(), p2s(tempPoint).c_str(), p2s(pointTrans).c_str(), treeLayerOffset, offset);
#endif

        ScannedPoints_Cache[i] = tempPoint;
        TranslatedPoints_Cache[i] = pointTrans;
        PointsSortList[i] = treeLayerOffset;
        BucketHitList[treeLayerOffset] = true;
    }

}