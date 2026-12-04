#ifndef __SYNTHESIS__
    #include <cstdlib>
    #include <fstream>
    #include <string>
#endif

#ifndef __SYNTHESIS__
    #define GLOBAL_ITERCOUNT
    int iterCount = 0; // to be used in logging
#endif

#include "lidar_slam.hpp"

#include "lidar_downsample_hw.hpp"

#include "hls_code/load_and_sort.hpp"
#include "hls_code/fetch_bucket_and_knn_query.hpp"
#include "hls_code/cornerOptimization.hpp"
#include "hls_code/wrapper_corner_opt.hpp"
#include "hls_code/surfaceOptimization.hpp"
#include "hls_code/wrapper_surface_opt.hpp"
#include "hls_code/LMOptimization.hpp"

void wrapper_corner_surface_opt(
    size_t CSsize,    
    PointCompressed CornerScan_Points[CSsize_Max],
    PointCompressed CornerScan_PointsTranslated[CSsize_Max],
    int CS_PointsSortList[CSsize_Max],
    bool CS_BucketsHitList[CTN_Max_Size],
    int CS_SeqBucketHitNums[CTN_Max_Size],
    int CSnumHitBuckets, 
    PointXYZ cornerLaserCloudOriArr[CSsize_Max],
    PointCompressed cornerCoeffSelArr[CSsize_Max],
    int& cornerArrIndex,
    INTERFACE_t cornerTreeBuckets[MaxTreeBucketsMaxSize],
    int CSQPtsPerBucket[MAX_HIT_BUCKETS], // for profiling
    int& CSQPtsPerBucketInd,
    int CSSearchSpaceStats[MAX_CORNER_SEARCH_SPACE_STATS],
    int& CSSearchSpaceStatsInd, // end
    size_t SSsize, 
    PointCompressed SurfaceScan_Points[SSsize_Max],
    PointCompressed SurfaceScan_PointsTranslated[SSsize_Max],
    int SS_PointsSortList[SSsize_Max],
    bool SS_BucketsHitList[STN_Max_Size],
    int SS_SeqBucketHitNums[STN_Max_Size],
    int SSnumHitBuckets,
    PointXYZ surfaceLaserCloudOriArr[SSsize_Max],
    PointCompressed surfaceCoeffSelArr[SSsize_Max],
    int& surfaceArrIndex,
    INTERFACE_t surfaceTreeBuckets[MaxTreeBucketsMaxSize],
    int SSQPtsPerBucket[MAX_HIT_BUCKETS], // for profiling
    int& SSQPtsPerBucketInd,
    int SSSearchSpaceStats[MAX_SURFACE_SEARCH_SPACE_STATS],
    int& SSSearchSpaceStatsInd // end
)
{
    #pragma HLS inline off

    // Corner Points
    wrapper_corner_opt(CSsize, CornerScan_Points, CornerScan_PointsTranslated, CS_PointsSortList, CS_BucketsHitList, CS_SeqBucketHitNums, CSnumHitBuckets,
            cornerLaserCloudOriArr, cornerCoeffSelArr, cornerArrIndex, cornerTreeBuckets, CSQPtsPerBucket, CSQPtsPerBucketInd, CSSearchSpaceStats, CSSearchSpaceStatsInd);


#ifndef __SYNTHESIS__
    //printf("Finished Corner Opt\n");
    //fflush(stdout);
#endif

    // Surface Points
    wrapper_surface_opt(SSsize, SurfaceScan_Points, SurfaceScan_PointsTranslated, SS_PointsSortList, SS_BucketsHitList, SS_SeqBucketHitNums, SSnumHitBuckets,
            surfaceLaserCloudOriArr, surfaceCoeffSelArr, surfaceArrIndex, surfaceTreeBuckets, SSQPtsPerBucket, SSQPtsPerBucketInd, SSSearchSpaceStats, SSSearchSpaceStatsInd);

#ifndef __SYNTHESIS__
    //printf("Finished Surface Opt\n");
    //fflush(stdout);
#endif
}

void wrapper_corner_surface_load_and_sort(
    size_t CSsize, INTERFACE_t CornerScan[CSsize_Max],
    float t1[4][4], int CT_depth, float cornerTreeNodesCache[CTN_Max_Size],
    PointXYZ cornerLaserCloudOriArr[CSsize_Max],
    PointCompressed cornerCoeffSelArr[CSsize_Max],
    int& cornerArrIndex,
    INTERFACE_t cornerTreeBuckets[MaxTreeBucketsMaxSize],
    int& CSnumHitBuckets, 
    int CSQPtsPerBucket[MAX_HIT_BUCKETS], // for profiling
    int& CSQPtsPerBucketInd, 
    int CSSearchSpaceStats[MAX_CORNER_SEARCH_SPACE_STATS],
    int& CSSearchSpaceStatsInd, // end
    size_t SSsize, INTERFACE_t SurfaceScan[SSsize_Max],
    float t2[4][4], int ST_depth, float surfaceTreeNodesCache[STN_Max_Size],
    PointXYZ surfaceLaserCloudOriArr[SSsize_Max],
    PointCompressed surfaceCoeffSelArr[SSsize_Max],
    int& surfaceArrIndex,
    INTERFACE_t surfaceTreeBuckets[MaxTreeBucketsMaxSize],
    int& SSnumHitBuckets, 
    int SSQPtsPerBucket[MAX_HIT_BUCKETS], // for profiling
    int& SSQPtsPerBucketInd,
    int SSSearchSpaceStats[MAX_SURFACE_SEARCH_SPACE_STATS],
    int& SSSearchSpaceStatsInd // end
)
{
    #pragma HLS inline

    // Corner Points
    PointCompressed CornerScan_Points[CSsize_Max];
    PointCompressed CornerScan_PointsTranslated[CSsize_Max];
    int CS_PointsSortList[CSsize_Max];
    bool CS_BucketsHitList[CTN_Max_Size];
    set_corner_bucket_hit_zero: for(int i = 0; i < CTN_Max_Size; i++){
            #pragma HLS pipeline II=1
            CS_BucketsHitList[i] = false;
    }

    // Surface Points
    PointCompressed SurfaceScan_Points[SSsize_Max];
    PointCompressed SurfaceScan_PointsTranslated[SSsize_Max];
    int SS_PointsSortList[SSsize_Max];
    bool SS_BucketsHitList[STN_Max_Size];
    set_surface_bucket_hit_zero: for(int i = 0; i < STN_Max_Size; i++){
            #pragma HLS pipeline II=1
            SS_BucketsHitList[i] = false;
    }

#ifndef __SYNTHESIS__
    printf("CSsize: %d\n", CSsize);
#endif

    load_and_sort_points(CSsize, CornerScan, t1, CT_depth, cornerTreeNodesCache, 
                    CornerScan_Points, CornerScan_PointsTranslated, CS_PointsSortList, CS_BucketsHitList);

#ifndef __SYNTHESIS__
    printf("SSsize: %d\n", SSsize);
#endif

    load_and_sort_points(SSsize, SurfaceScan, t2, ST_depth, surfaceTreeNodesCache, 
                    SurfaceScan_Points, SurfaceScan_PointsTranslated, SS_PointsSortList, SS_BucketsHitList);

#ifndef __SYNTHESIS__
    //printf("Finished Load and Sort Points \n");
    //fflush(stdout);
#endif

    // get all hit buckets into one continuous sequence
    int CS_SeqBucketHitNums[CTN_Max_Size];
    CSSequentialize_Buckets: for(int bNum = 0; bNum < CTN_Max_Size; bNum++){
            #pragma HLS pipeline II=1
            //#pragma HLS unroll factor=4
            if(CS_BucketsHitList[bNum]){
                    CS_SeqBucketHitNums[CSnumHitBuckets++] = bNum;
            }
    }
                             
#ifndef __SYNTHESIS__
    printf("CS Num Hit Buckets %d \n", CSnumHitBuckets);
    fflush(stdout);
#endif



#ifndef __SYNTHESIS__
    //printf("Finished Load and Sort Points \n");
    //fflush(stdout);
#endif

    // get all hit buckets into one continuous sequence
    int SS_SeqBucketHitNums[STN_Max_Size];
    SSSequentialize_Buckets: for(int bNum = 0; bNum < STN_Max_Size; bNum++){
            #pragma HLS pipeline II=1
            //#pragma HLS unroll factor=4
            if(SS_BucketsHitList[bNum]){
                    SS_SeqBucketHitNums[SSnumHitBuckets++] = bNum;
            }
    }

#ifndef __SYNTHESIS__
    printf("SS Num Hit Buckets %d \n", SSnumHitBuckets);
    fflush(stdout);
#endif

    wrapper_corner_surface_opt(
        CSsize, CornerScan_Points, CornerScan_PointsTranslated, CS_PointsSortList, CS_BucketsHitList, CS_SeqBucketHitNums, CSnumHitBuckets, 
        cornerLaserCloudOriArr, cornerCoeffSelArr, cornerArrIndex, cornerTreeBuckets, CSQPtsPerBucket, CSQPtsPerBucketInd, CSSearchSpaceStats, CSSearchSpaceStatsInd,
        SSsize, SurfaceScan_Points, SurfaceScan_PointsTranslated, SS_PointsSortList, SS_BucketsHitList, SS_SeqBucketHitNums, SSnumHitBuckets, 
        surfaceLaserCloudOriArr, surfaceCoeffSelArr, surfaceArrIndex, surfaceTreeBuckets, SSQPtsPerBucket, SSQPtsPerBucketInd, SSSearchSpaceStats, SSSearchSpaceStatsInd);

}


void lidar_slam_hw(INTERFACE_t CornerScan[CornerScanMaxDepth], size_t CSsize,
                   INTERFACE_t SurfaceScan[SurfaceScanMaxDepth], size_t SSsize,
                   INTERFACE_t cornerTreeNodes[cornerTreeNodesMaxDepth], size_t CTNsize, size_t CT_depth,
                   INTERFACE_t cornerTreeBuckets[cornerTreeBucketsMaxDepth],
                   INTERFACE_t surfaceTreeNodes[surfaceTreeNodesMaxDepth], size_t STNsize, size_t ST_depth,
                   INTERFACE_t surfaceTreeBuckets[surfaceTreeBucketsMaxDepth], 
                   float InputTransform[6],
                   float OutputTransform[6],

                   PointCompressed laserCloudOriArrOut[laserCloudOriArrOutMaxDepth], 
                   PointCompressed coeffSelArrOut[coeffSelArrOutMaxDepth], 
                   int& arrIndexOut
                   )
{

    #pragma HLS interface m_axi depth=CornerScanMaxDepth offset=slave port=CornerScan  bundle=m_i1
    #pragma HLS interface m_axi depth=SurfaceScanMaxDepth offset=slave port=SurfaceScan  bundle=m_i2
    #pragma HLS interface m_axi depth=cornerTreeNodesMaxDepth offset=slave port=cornerTreeNodes  bundle=m_i1
    #pragma HLS interface m_axi depth=cornerTreeBucketsMaxDepth offset=slave port=cornerTreeBuckets  bundle=m_i1
    #pragma HLS interface m_axi depth=surfaceTreeNodesMaxDepth offset=slave port=surfaceTreeNodes  bundle=m_i2
    #pragma HLS interface m_axi depth=surfaceTreeBucketsMaxDepth offset=slave port=surfaceTreeBuckets  bundle=m_i2
    #pragma HLS interface m_axi depth=6 offset=slave port=InputTransform  bundle=m_i1
    #pragma HLS interface m_axi depth=6 offset=slave port=OutputTransform  bundle=m_i1
    #pragma HLS interface m_axi depth=laserCloudOriArrOutMaxDepth offset=slave port=laserCloudOriArrOut  bundle=m_i1
    #pragma HLS interface m_axi depth=coeffSelArrOutMaxDepth offset=slave port=coeffSelArrOut  bundle=m_i1

    #pragma HLS INTERFACE s_axilite port=CornerScan bundle=control
    #pragma HLS INTERFACE s_axilite port=CSsize bundle=control
    #pragma HLS INTERFACE s_axilite port=SurfaceScan bundle=control
    #pragma HLS INTERFACE s_axilite port=SSsize bundle=control
    #pragma HLS INTERFACE s_axilite port=cornerTreeNodes bundle=control
    #pragma HLS INTERFACE s_axilite port=CTNsize bundle=control
    #pragma HLS INTERFACE s_axilite port=CT_depth bundle=control
    #pragma HLS INTERFACE s_axilite port=cornerTreeBuckets bundle=control
    #pragma HLS INTERFACE s_axilite port=surfaceTreeNodes bundle=control
    #pragma HLS INTERFACE s_axilite port=STNsize bundle=control
    #pragma HLS INTERFACE s_axilite port=ST_depth bundle=control
    #pragma HLS INTERFACE s_axilite port=surfaceTreeBuckets bundle=control
    #pragma HLS INTERFACE s_axilite port=InputTransform bundle=control
    #pragma HLS INTERFACE s_axilite port=OutputTransform bundle=control
    #pragma HLS INTERFACE s_axilite port=laserCloudOriArrOut bundle=control
    #pragma HLS INTERFACE s_axilite port=coeffSelArrOut bundle=control
    #pragma HLS INTERFACE s_axilite port=arrIndexOut bundle=control
    #pragma HLS INTERFACE s_axilite port=return bundle=control

    // Determine whether in the downsampling path    
    int local_arrIndexOut = arrIndexOut;

    if(INCLUDE_DOWNSAMPLING && local_arrIndexOut == DOWNSAMPLING_MODE ){
        // call downsampling hardware with translated inputs

#ifndef __SYNTHESIS__
        printf("Beginning Downsampling HW Program\n");
        fflush(stdout);
#endif


        // CornerMapInput → surfaceTreeNodes
        // CMIsize → CSsize
        // SurfaceMapInput → surfaceTreeBuckets
        // SMIsize → SSsize
        // (leaf size corner x, y, z, leaf size surface x, y, z) → InputTransform

        // Use the same Tree Buckets arrays for the outputs:

        // CornerMapOutput → cornerTreeNodes
        // CMOsize → OutputTransform[0]
        // SurfaceMapOutput → cornerTreeBuckets
        // SMOsize → OutputTransform[1] 

        float leafSizesCache[6];
        #pragma HLS array_partition variable=leafSizesCache complete dim=0

        load_leaf_sizes: for(int i = 0; i < 6; i++){
            #pragma HLS pipeline II=1
            leafSizesCache[i] = InputTransform[i];
#ifndef __SYNTHESIS__
            //printf("%f ", InputTransformCache[i]);
#endif
        }

        size_t CMOsize = CT_depth;
        size_t SMOsize = ST_depth;

        size_t CMIsize = CSsize;
        size_t SMIsize = SSsize;

#ifndef __SYNTHESIS__

        if(0){
            // Helper union to interpret 128-bit data as four 32-bit floats
            typedef union {
                INTERFACE_t data_128 = 0;
                float f[4];
            } interface_t_union;

            printf("--- Debug: Inputs to lidar_downsample_hw ---\n");

            // Print scalar and small array inputs
            printf("CMIsize: %zu, SMIsize: %zu\n", CMIsize, SMIsize);
            printf("Leaf Sizes (Corner x,y,z): {%f, %f, %f}\n", leafSizesCache[0], leafSizesCache[1], leafSizesCache[2]);
            printf("Leaf Sizes (Surface x,y,z): {%f, %f, %f}\n", leafSizesCache[3], leafSizesCache[4], leafSizesCache[5]);
            printf("Initial Output Sizes (CMOsize, SMOsize): {%zu, %zu}\n", CMOsize, SMOsize);

            // Print the first 12 elements of cornerTreeBuckets
            printf("--- cornerTreeBuckets (first 12) ---\n");
            for (int i = 0; i < 12; ++i) {
                if (i < CMIsize) {
                    interface_t_union u;
                    u.data_128 = cornerTreeBuckets[i];
                    printf("  [%2d]: {%8.3f, %8.3f, %8.3f, %8.3f}\n", i, u.f[0], u.f[1], u.f[2], u.f[3]);
                }
            }

            // Print the first 12 elements of surfaceTreeBuckets
            printf("--- surfaceTreeBuckets (first 12) ---\n");
            for (int i = 0; i < 12; ++i) {
                if (i < SMIsize) {
                    interface_t_union u;
                    u.data_128 = surfaceTreeBuckets[i];
                    printf("  [%2d]: {%8.3f, %8.3f, %8.3f, %8.3f}\n", i, u.f[0], u.f[1], u.f[2], u.f[3]);
                }
            }

            fflush(stdout);
        }
#endif


        lidar_downsample_hw(
            /*CornerMapInput*/ surfaceTreeNodes,  // debug port
            /*CMIsize*/ CMIsize,
            /*SurfaceMapInput*/ surfaceTreeBuckets, 
            /*SMIsize*/ SMIsize,
			// Voxel leaf dimensions (these define the size of each 3D voxel cell)
			/*cor_leaf_size_x*/ leafSizesCache[0], 
            /*cor_leaf_size_y*/ leafSizesCache[1], 
            /*cor_leaf_size_z*/ leafSizesCache[2],
			/*sur_leaf_size_x*/ leafSizesCache[3], 
            /*sur_leaf_size_y*/ leafSizesCache[4], 
            /*sur_leaf_size_z*/ leafSizesCache[5],
            /*CornerMapOutput*/ cornerTreeNodes, 
            /*CMOsize*/ CMOsize,
            /*SurfaceMapOutput*/ cornerTreeBuckets,
            /*SMOsize*/SMOsize
		);

        // write out output voxel size
        OutputTransform[0] = *(float*)(&CMOsize);
        OutputTransform[1] = *(float*)(&SMOsize);

        return;

    }
    

#ifndef __SYNTHESIS__
    printf("Beginning Lidar Slam HW Program\n");
    fflush(stdout);
#endif

    if(CSsize > CSsize_Max){
#ifndef __SYNTHESIS__
        printf("Error: CSsize (%d) > CSsize_Max (%d)", CSsize, CSsize_Max);
        fflush(stdout);
#endif
        CSsize = CSsize_Max;
    }
    if(SSsize > SSsize_Max){
#ifndef __SYNTHESIS__
        printf("Error: SSsize (%d) > SSsize_Max (%d)", SSsize, SSsize_Max);
        fflush(stdout);
#endif
        SSsize = SSsize_Max;
    }

#ifndef __SYNTHESIS__
    printf("CT_depth (%d) CT_Max_Depth (%d) \n", CT_depth, CT_Max_Depth);
    fflush(stdout);
    assert(CT_depth <= CT_Max_Depth);

    printf("ST_depth (%d) ST_Max_Depth (%d) \n", ST_depth, ST_Max_Depth);
    fflush(stdout);
    assert(ST_depth <= ST_Max_Depth);
    assert(CTNsize <= CTN_Max_Size);
    assert(STNsize <= STN_Max_Size);
    assert(CSsize <= CSsize_Max);
    assert(SSsize <= SSsize_Max);

    //assert( (CorKNNqPointSize % CORNER_OPT_PAR) == 0);
    //assert( (SurKNNqPointSize % SURFACE_OPT_PAR) == 0 );
    assert( (SurKNNqPointSize % SP_SEP) == 0 );
#endif

    float cornerTreeNodesCache[CTN_Max_Size];
    #pragma HLS array_partition variable=cornerTreeNodesCache complete dim=0
    float surfaceTreeNodesCache[STN_Max_Size];
    #pragma HLS array_partition variable=surfaceTreeNodesCache complete dim=0

    float InputTransformCache[6];
    #pragma HLS array_partition variable=InputTransformCache complete dim=0

    load_input_transform: for(int i = 0; i < 6; i++){
        #pragma HLS pipeline II=1
        InputTransformCache[i] = InputTransform[i];
#ifndef __SYNTHESIS__
        //printf("%f ", InputTransformCache[i]);
#endif
    }

    // load corner tree nodes
    load_node_cache(cornerTreeNodes, cornerTreeNodesCache, CTNsize);
    // load surface tree nodes
    load_node_cache(surfaceTreeNodes, surfaceTreeNodesCache, STNsize);

    // check the arrIndexOut var whether to do profiling
    const int DO_PROFILE = local_arrIndexOut;

    // for profiling

    int cornerProfileOutput[MAX_PROFILE_SIZE];
    #pragma HLS array_partition variable=cornerProfileOutput type=cyclic factor=4 dim=0
    int surfaceProfileOutput[MAX_PROFILE_SIZE];
    #pragma HLS array_partition variable=surfaceProfileOutput type=cyclic factor=4 dim=0

    int cPInd = 2; // the first value is reserved for size, second is the iteration count
    int sPInd = 2;

    // end for profiling

#ifndef __SYNTHESIS__
      main_iter_loop: for(; iterCount < MAX_ITERATIONS; iterCount++){ // so that iterCount can be a global variable that can be logged
#else
      int iterCount = 0; // local iterCount

  #if COSIM
      main_iter_loop: for(; iterCount < 1; iterCount++){
  #else
      main_iter_loop: for(; iterCount < MAX_ITERATIONS; iterCount++){
  #endif // COSIM

#endif //__SYNTHESIS__

    #pragma HLS loop_tripcount min=4 max=4

        float t[4][4];
        #pragma HLS array_partition variable=t complete dim=0
        float itsc[6];
        #pragma HLS array_partition variable=itsc complete dim=0
        trans2Affine3f(InputTransformCache, t, itsc);

#ifndef __SYNTHESIS__
        if(0){
            for(int i = 0; i < 4; i++){
                for(int j = 0; j < 4; j++){
                    printf("t[%d][%d] = %f ", i, j, t[i][j]);
                }
                printf("\n");
            }
            printf("\n");
        }
#endif

        // for cornerOptimization
        PointXYZ cornerLaserCloudOriArr[CSsize_Max];
        PointCompressed cornerCoeffSelArr[CSsize_Max];
        int cornerArrIndex = 0;

        // for profiling
        int CSnumHitBuckets = 0;
        int CSQPtsPerBucket[MAX_HIT_BUCKETS];
        int CSQPtsPerBucketInd = 0;

        int CSSearchSpaceStats[MAX_CORNER_SEARCH_SPACE_STATS];
        int CSSearchSpaceStatsInd = 0;

        // for surfaceOptimization
        PointXYZ surfaceLaserCloudOriArr[SSsize_Max];
        PointCompressed surfaceCoeffSelArr[SSsize_Max];
        int surfaceArrIndex = 0;

        // for profiling
        int SSnumHitBuckets = 0;
        int SSQPtsPerBucket[MAX_HIT_BUCKETS];
        int SSQPtsPerBucketInd = 0;

        int SSSearchSpaceStats[MAX_SURFACE_SEARCH_SPACE_STATS];
        int SSSearchSpaceStatsInd = 0;

        wrapper_corner_surface_load_and_sort(
            CSsize, CornerScan, t, CT_depth, cornerTreeNodesCache, cornerLaserCloudOriArr, cornerCoeffSelArr, cornerArrIndex, cornerTreeBuckets, CSnumHitBuckets, CSQPtsPerBucket, CSQPtsPerBucketInd, CSSearchSpaceStats, CSSearchSpaceStatsInd,
            SSsize, SurfaceScan, t, ST_depth, surfaceTreeNodesCache, surfaceLaserCloudOriArr, surfaceCoeffSelArr, surfaceArrIndex, surfaceTreeBuckets, SSnumHitBuckets, SSQPtsPerBucket, SSQPtsPerBucketInd, SSSearchSpaceStats, SSSearchSpaceStatsInd);
                
        if(0){
            /*for(int i = 0; i < cornerArrIndex; i++){
                #pragma HLS loop_tripcount min=300 max=300
                #pragma HLS pipeline II=1
                            PointXYZ p = cornerLaserCloudOriArr[i];
                            PointCompressed temp(p.x, p.y, p.z, 0);
                
                laserCloudOriArrOut[i] = temp;
                coeffSelArrOut[i] = cornerCoeffSelArr[i];
            }
            arrIndexOut = cornerArrIndex;

            for(int i = cornerArrIndex; i < cornerArrIndex + surfaceArrIndex; i++){
                #pragma HLS loop_tripcount min=2000 max=2000
                #pragma HLS pipeline II=1
                            PointXYZ p = surfaceLaserCloudOriArr[i - cornerArrIndex];
                            PointCompressed temp(p.x, p.y, p.z, 0);
                
                laserCloudOriArrOut[i] = temp;
                coeffSelArrOut[i] = surfaceCoeffSelArr[i - cornerArrIndex];
            }
                    arrIndexOut = cornerArrIndex + surfaceArrIndex;
            */
        }

        bool isConverge;

        LMOptimization(InputTransformCache, itsc, isConverge, 
            surfaceLaserCloudOriArr, surfaceCoeffSelArr, surfaceArrIndex,
            cornerLaserCloudOriArr, cornerCoeffSelArr, cornerArrIndex);

        // for profiling
        if( DO_PROFILE ){

            // set num hit buckets marker
            cornerProfileOutput[cPInd++] = NUM_HIT_BUCKETS_MARKER;
            surfaceProfileOutput[sPInd++] = NUM_HIT_BUCKETS_MARKER;

            cornerProfileOutput[cPInd++] = CSnumHitBuckets;
            surfaceProfileOutput[sPInd++] = SSnumHitBuckets;

            int LARGER_HIT_BUCKETS = (SSQPtsPerBucketInd > CSQPtsPerBucketInd) ? (SSQPtsPerBucketInd) : (CSQPtsPerBucketInd);

            Profile_write_PtsPerBkt: for(int i = 0; i < LARGER_HIT_BUCKETS; i++){
                #pragma HLS loop_tripcount min=MAX_HIT_BUCKETS max=MAX_HIT_BUCKETS
                #pragma HLS pipeline II = 1
                if(i < CSQPtsPerBucketInd){
                    cornerProfileOutput[cPInd++] = CSQPtsPerBucket[i];
                }
                if(i < SSQPtsPerBucketInd){
                    surfaceProfileOutput[sPInd++] = SSQPtsPerBucket[i];
                }
            }

            // set number search space points marker
            cornerProfileOutput[cPInd++] = NUM_SEARCH_SPACE_PTS_MARKER;
            surfaceProfileOutput[sPInd++] = NUM_SEARCH_SPACE_PTS_MARKER;

            Profile_Write_Corner_SSStats: for(int i = 0; i < CSSearchSpaceStatsInd; i++){
                #pragma HLS loop_tripcount min=MAX_CORNER_SEARCH_SPACE_STATS max=MAX_CORNER_SEARCH_SPACE_STATS
                #pragma HLS pipeline II = 1
                cornerProfileOutput[cPInd++] = CSSearchSpaceStats[i];
            }

            Profile_Write_Surface_SSStats: for(int i = 0; i < SSSearchSpaceStatsInd; i++){
                #pragma HLS loop_tripcount min=MAX_SURFACE_SEARCH_SPACE_STATS max=MAX_SURFACE_SEARCH_SPACE_STATS
                #pragma HLS pipeline II = 1
                surfaceProfileOutput[sPInd++] = SSSearchSpaceStats[i];
            }
            // set LM Opt Coeff marker
            cornerProfileOutput[cPInd++] = LM_COEFF_PTS_MARKER;
            surfaceProfileOutput[sPInd++] = LM_COEFF_PTS_MARKER;

            cornerProfileOutput[cPInd++] = cornerArrIndex;
            surfaceProfileOutput[sPInd++] = surfaceArrIndex;

        }

        // end for profiling

#ifndef __SYNTHESIS__
        // for cosim debugging

        if(0){

            printf("cornerArrIndex: %d, surfaceArrIndex: %d\n", cornerArrIndex, surfaceArrIndex);

            for(int i = 0; i < CSsize_Max; i++){
                if(i < cornerArrIndex){
                    PointXYZ p = cornerLaserCloudOriArr[i];
                    printf("cornerLaserCloudOriArr[%d](%f, %f, %f)\n", i, p.x, p.y, p.z);

                    PointCompressed pc = cornerCoeffSelArr[i];
                    printf("cornerCoeffSelArr[%d](%f, %f, %f, %f)\n", i, pc.x, pc.y, pc.z, pc.intensity);
                }
            }

            for(int i = 0; i < SSsize_Max; i++){
                if(i < surfaceArrIndex){

                    PointXYZ p = surfaceLaserCloudOriArr[i];
                    printf("surfaceLaserCloudOriArr[%d](%f, %f, %f)\n", i, p.x, p.y, p.z);

                    PointCompressed pc = surfaceCoeffSelArr[i];
                    printf("surfaceCoeffSelArr[%d](%f, %f, %f, %f)\n", i, pc.x, pc.y, pc.z, pc.intensity);

                }
            }
        }
#endif

        if(isConverge){
#ifndef __SYNTHESIS__
            printf("Hardware converged on iteration %d \n", iterCount);
            fflush(stdout);
#endif
            break;
        }

    } // main_iter_loop

    OutputTransform[0] = InputTransformCache[0]; 
    OutputTransform[1] = InputTransformCache[1];
    OutputTransform[2] = InputTransformCache[2];
    OutputTransform[3] = InputTransformCache[3];
    OutputTransform[4] = InputTransformCache[4];
    OutputTransform[5] = InputTransformCache[5];

    // Output profiling information

    if( DO_PROFILE ){
        // the first number is always the size
        cornerProfileOutput[0] = cPInd;
        surfaceProfileOutput[0] = sPInd;

        // the second number is the iteration count
        cornerProfileOutput[1] = iterCount;
        surfaceProfileOutput[1] = iterCount;

        // write out the packed cornerProfileOutput and surfaceProfileOutput in a function
        write_out_profiling(cPInd, cornerProfileOutput, cornerTreeBuckets);
        write_out_profiling(sPInd, surfaceProfileOutput, surfaceTreeBuckets);

        // end output profiling information
    }

#ifndef __SYNTHESIS__
    printf("Finished Hardware Execution\n");
    fflush(stdout);
#endif

}
