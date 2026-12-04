#pragma once

template<typename qt>
qt distance(const PointCompressed& p1, const PointCompressed& p2) {
    #pragma HLS inline
    qt dx = qt(p1.x) - qt(p2.x);
    qt dy = qt(p1.y) - qt(p2.y);
    qt dz = qt(p1.z) - qt(p2.z);
    return dx * dx + dy * dy + dz * dz;
}


void corner_gather_qpoints(size_t CSsize, int bNum, int &numQPoints, int CS_PointsSortList[CSsize_Max], bool CS_BucketsHitList[CTN_Max_Size],
        PointCompressed queryPoints[CSQueryBufferSize], PointCompressed originalPoints[CSQueryBufferSize], 
        PointCompressed CornerScan_Points[CSsize_Max], PointCompressed CornerScan_PointsTranslated[CSsize_Max],
        int CSQPtsPerBucket[MAX_HIT_BUCKETS], // for profiling
        int& CSQPtsPerBucketInd // end
        ){

        #pragma HLS inline off
        gather_qpoints: for(int pNum = 0; pNum < CSsize; pNum++){
        #pragma HLS pipeline II=1
        #pragma HLS loop_tripcount min=CSsize_Max max=CSsize_Max
                if(CS_PointsSortList[pNum] == bNum && numQPoints < CSQueryBufferSize){
                        queryPoints[numQPoints] = CornerScan_PointsTranslated[pNum];
                        originalPoints[numQPoints] = CornerScan_Points[pNum];
                        numQPoints++;
                }
        }

        #ifndef __SYNTHESIS__
						//printf("Corner numQPoints %d \n", numQPoints);
            //fflush(stdout);
        #endif

        // for profiling
        if(CSQPtsPerBucketInd < MAX_HIT_BUCKETS){
            CSQPtsPerBucket[CSQPtsPerBucketInd++] = numQPoints;
        } else {
#ifndef __SYNTHESIS__
            printf("Corner Gather QPoints MAX_HIT_BUCKETS too small! CSQPtsPerBucketInd %d \n", CSQPtsPerBucketInd);
            fflush(stdout);
#endif
        }

}

void surface_gather_qpoints(size_t SSsize, int bNum, int &numQPoints, int SS_PointsSortList[SSsize_Max], bool SS_BucketsHitList[STN_Max_Size],
        PointCompressed queryPoints[SSQueryBufferSize], PointCompressed originalPoints[SSQueryBufferSize], 
        PointCompressed SurfaceScan_Points[SSsize_Max], PointCompressed SurfaceScan_PointsTranslated[SSsize_Max],
        int SSQPtsPerBucket[MAX_HIT_BUCKETS], // for profiling
        int& SSQPtsPerBucketInd // end
        ){

        #pragma HLS inline off
        gather_qpoints: for(int pNum = 0; pNum < SSsize; pNum++){
        #pragma HLS pipeline II=1
        #pragma HLS loop_tripcount min=SSsize_Max max=SSsize_Max
                if(SS_PointsSortList[pNum] == bNum && numQPoints < SSQueryBufferSize){
                        queryPoints[numQPoints] = SurfaceScan_PointsTranslated[pNum];
                        originalPoints[numQPoints] = SurfaceScan_Points[pNum];
                        numQPoints++;
                }
        }

        #ifndef __SYNTHESIS__
            //printf("Surface numQPoints %d \n", numQPoints);
            //fflush(stdout);
        #endif

        // for profiling
        if(SSQPtsPerBucketInd < MAX_HIT_BUCKETS){
            SSQPtsPerBucket[SSQPtsPerBucketInd++] = numQPoints;
        } else {
#ifndef __SYNTHESIS__
            printf("Surface Gather QPoints MAX_HIT_BUCKETS too small! SSQPtsPerBucketInd %d \n", SSQPtsPerBucketInd);
            fflush(stdout);
#endif
        }

}

// used in corner and surface opt codes
void load_from_memory(bool& isBucketCached, PointCompressed bucketCache[BUCKET_SIZE], int bNum, INTERFACE_t TreeBuckets[MaxTreeBucketsMaxSize]){

        #pragma HLS inline off

        if(!isBucketCached){
                int bStartIndex = bNum * BUCKET_SIZE;
                int bEndIndex = bStartIndex + BUCKET_SIZE;
                load_from_memory: for(int b_i = bStartIndex; b_i < bEndIndex; b_i++){
                        #pragma HLS pipeline II=1
                        #pragma HLS loop_tripcount min=BUCKET_SIZE max=BUCKET_SIZE
                        PointCompressed temp_point;
                        INTERFACE_t temp128read = TreeBuckets[b_i];
                        extractPoint(temp128read, temp_point);

                        //PointCompressed temp_point = bucketCache[b_i];
                        bucketCache[b_i - bStartIndex] = temp_point;
                }
                isBucketCached = true;
        }

}

void swap_neighbours(float* a, float* b, PointCompressed* x, PointCompressed* y){
    #pragma HLS inline
    float tmp_1;
    PointCompressed tmp_2;

    tmp_1 = *a;
    *a = *b;
    *b = tmp_1;

    tmp_2 = *x;
    *x = *y;
    *y = tmp_2;
}

template<int KNNqPointSize, typename qt>
void compare_knn_neighbours(int b_i, PointCompressed inPoint, PointCompressed queryPoints[SSQueryBufferSize], int validQPoints, 
        PointCompressed nearestNeighbours[KNNqPointSize][TOP+1], qt KnnDistances[KNNqPointSize][TOP+1]){
    #pragma HLS inline

    compare_knn_neighbours_calc_distance: for(int q = 0; q < KNNqPointSize; q++){
        #pragma HLS unroll

        // calculate distance
        //float disSq = queryPoints[q].x; // distance(inPoint, queryPoints[q]);
        qt disSq = distance<qt>(inPoint, queryPoints[q]);

        nearestNeighbours[q][0] = inPoint;
        KnnDistances[q][0] = disSq;

    }

#ifndef __SYNTHESIS__
    //printf("Compare Nearest Neighbours bi: %d, %s, %s, %s, %s, %s, %s\n", b_i, KnnDistances[0][0], p2s(nearestNeighbours[0][0]).c_str(), p2s(nearestNeighbours[0][1]).c_str(), p2s(nearestNeighbours[0][2]).c_str(), p2s(nearestNeighbours[0][3]).c_str(), p2s(nearestNeighbours[0][4]).c_str(), p2s(nearestNeighbours[0][5]).c_str());
    //printf("Compare Nearest Neighbours Distances %f, %f, %f, %f, %f, %f\n", KnnDistances[0][0], KnnDistances[0][1], KnnDistances[0][2], KnnDistances[0][3], KnnDistances[0][4], KnnDistances[0][5]);
#endif

    compare_knn_neighbours_q_unroll: for(int q = 0; q < KNNqPointSize; q++){
        #pragma HLS unroll
        // compare and swap odd
        compare_and_swap_odd: for(int ii = 1; ii<TOP; ii+=2){
            #pragma HLS unroll
            #pragma HLS dependence variable=KnnDistances inter false
            #pragma HLS dependence variable=nearestNeighbours inter false
            qt a_f = KnnDistances[q][ii];
            qt b_f = KnnDistances[q][ii+1];
            KNN_INT_COMPARE_t a = *(KNN_INT_COMPARE_t*)(& a_f);
            KNN_INT_COMPARE_t b = *(KNN_INT_COMPARE_t*)(& b_f);
            if(a < b){
                //swap_neighbours(&KnnDistances[q][ii], &KnnDistances[q][ii+1], &nearestNeighbours[q][ii], &nearestNeighbours[q][ii+1]);
                qt tmp = KnnDistances[q][ii];
                KnnDistances[q][ii] = KnnDistances[q][ii+1];
                KnnDistances[q][ii+1] = tmp;

                PointCompressed tmpPoint =  nearestNeighbours[q][ii];
                nearestNeighbours[q][ii] = nearestNeighbours[q][ii+1];
                nearestNeighbours[q][ii+1] = tmpPoint;

            }
        }
        // compare and swap even
        compare_and_swap_even: for(int ii = 1; ii<TOP+1; ii+=2){
            #pragma HLS unroll
            //int ii = 1;
            #pragma HLS dependence variable=KnnDistances inter false
            #pragma HLS dependence variable=nearestNeighbours inter false
            //#pragma HLS dependence variable=tmp inter false
            //#pragma HLS dependence variable=tmpPoint inter false
            //
            qt a_f = KnnDistances[q][ii];
            qt b_f = KnnDistances[q][ii-1];
            KNN_INT_COMPARE_t a = *(KNN_INT_COMPARE_t*)(& a_f);
            KNN_INT_COMPARE_t b = *(KNN_INT_COMPARE_t*)(& b_f);
            if( a > b ){
                //swap_neighbours(&KnnDistances[q][ii], &KnnDistances[q][ii-1], &nearestNeighbours[q][ii], &nearestNeighbours[q][ii-1]);
                qt tmp = KnnDistances[q][ii];
                KnnDistances[q][ii] = KnnDistances[q][ii-1];
                KnnDistances[q][ii-1] = tmp;

                PointCompressed tmpPoint =  nearestNeighbours[q][ii];
                nearestNeighbours[q][ii] = nearestNeighbours[q][ii-1];
                nearestNeighbours[q][ii-1] = tmpPoint;

            }
        }
    }
}

template<int KNNqPointSize, typename qt>
void compare_knn_neighbours_separated(int b_i, const int sep, PointCompressed inPoint, PointCompressed queryPoints[SSQueryBufferSize], int validQPoints, 
        PointCompressed nearestNeighbours[SP_GSIZE][TOP+1], qt KnnDistances[SP_GSIZE][TOP+1]){
    #pragma HLS inline

    compare_knn_neighbours_calc_distance: for(int q = 0; q < SP_GSIZE; q++){
        #pragma HLS unroll

        // calculate distance
        //float disSq = queryPoints[q].x; // distance(inPoint, queryPoints[q]);
        qt disSq = distance<qt>(inPoint, queryPoints[sep*SP_GSIZE + q]);

        nearestNeighbours[q][0] = inPoint;
        KnnDistances[q][0] = disSq;

    }

#ifndef __SYNTHESIS__
    //printf("Compare Nearest Neighbours bi: %d, %s, %s, %s, %s, %s, %s\n", b_i, KnnDistances[0][0], p2s(nearestNeighbours[0][0]).c_str(), p2s(nearestNeighbours[0][1]).c_str(), p2s(nearestNeighbours[0][2]).c_str(), p2s(nearestNeighbours[0][3]).c_str(), p2s(nearestNeighbours[0][4]).c_str(), p2s(nearestNeighbours[0][5]).c_str());
    //printf("Compare Nearest Neighbours Distances %f, %f, %f, %f, %f, %f\n", KnnDistances[0][0], KnnDistances[0][1], KnnDistances[0][2], KnnDistances[0][3], KnnDistances[0][4], KnnDistances[0][5]);
#endif

    compare_knn_neighbours_q_unroll: for(int q = 0; q < SP_GSIZE; q++){
        #pragma HLS unroll
        // compare and swap odd
        compare_and_swap_odd: for(int ii = 1; ii<TOP; ii+=2){
            #pragma HLS unroll
            #pragma HLS dependence variable=KnnDistances inter false
            #pragma HLS dependence variable=nearestNeighbours inter false
            qt a_f = KnnDistances[q][ii];
            qt b_f = KnnDistances[q][ii+1];
            KNN_INT_COMPARE_t a = *(KNN_INT_COMPARE_t*)(& a_f);
            KNN_INT_COMPARE_t b = *(KNN_INT_COMPARE_t*)(& b_f);
            if(a < b){
                //swap_neighbours(&KnnDistances[q][ii], &KnnDistances[q][ii+1], &nearestNeighbours[q][ii], &nearestNeighbours[q][ii+1]);
                qt tmp_odd = KnnDistances[q][ii];
                KnnDistances[q][ii] = KnnDistances[q][ii+1];
                KnnDistances[q][ii+1] = tmp_odd;

                PointCompressed tmpPoint_odd =  nearestNeighbours[q][ii];
                nearestNeighbours[q][ii] = nearestNeighbours[q][ii+1];
                nearestNeighbours[q][ii+1] = tmpPoint_odd;

            }
        }
        // compare and swap even
        compare_and_swap_even: for(int ii = 1; ii<TOP+1; ii+=2){
            #pragma HLS unroll
            //int ii = 1;
            #pragma HLS dependence variable=KnnDistances inter false
            #pragma HLS dependence variable=nearestNeighbours inter false
            //#pragma HLS dependence variable=tmp inter false
            //#pragma HLS dependence variable=tmpPoint inter false
            //
            qt a_f = KnnDistances[q][ii];
            qt b_f = KnnDistances[q][ii-1];
            KNN_INT_COMPARE_t a = *(KNN_INT_COMPARE_t*)(& a_f);
            KNN_INT_COMPARE_t b = *(KNN_INT_COMPARE_t*)(& b_f);
            if( a > b ){
                //swap_neighbours(&KnnDistances[q][ii], &KnnDistances[q][ii-1], &nearestNeighbours[q][ii], &nearestNeighbours[q][ii-1]);
                qt tmp_even = KnnDistances[q][ii];
                KnnDistances[q][ii] = KnnDistances[q][ii-1];
                KnnDistances[q][ii-1] = tmp_even;

                PointCompressed tmpPoint_even =  nearestNeighbours[q][ii];
                nearestNeighbours[q][ii] = nearestNeighbours[q][ii-1];
                nearestNeighbours[q][ii-1] = tmpPoint_even;

            }
        }
    }
}


template<int KNNqPointSize, int KNN_II, int PRUNE_PAR_FACTOR, int PRUNED_STREAM_SIZE, typename qt>
void knn_from_cache(const int num_pruned_points[PRUNE_PAR_FACTOR], PointCompressed prunedBucketCache[PRUNE_PAR_FACTOR][PRUNED_STREAM_SIZE], //PointCompressed bucketCache[BUCKET_SIZE],
        PointCompressed queryPoints[SSQueryBufferSize], int validQPoints, PointCompressed nearestNeighbours[KNNqPointSize][TOP+1], qt KnnDistances[KNNqPointSize][TOP+1],
        int SSSearchSpaceStats[MAX_SURFACE_SEARCH_SPACE_STATS], int& SSSearchSpaceStatsInd // this line for profiling
        ){

    #pragma HLS inline off

    // load bucket / perform KNN search, can load points and perform queries at the same time
    //int bStartIndex = bNum * BUCKET_SIZE;
    //int bEndIndex = bStartIndex + BUCKET_SIZE;

    // read from cache
    /*load_from_cache_then_knn: for(int b_i = 0; b_i < num_pruned_points; b_i++){
        #pragma HLS pipeline II=KNN_II
        #pragma HLS loop_tripcount min=BUCKET_SIZE max=BUCKET_SIZE
        PointCompressed temp_point = bucketCache[b_i]; 

        compare_knn_neighbours<KNNqPointSize>(b_i, temp_point, queryPoints, validQPoints, nearestNeighbours, KnnDistances);

    }*/

    int total_search_space_points = 0;
    int staggered_bucket_num_points[PRUNE_PAR_FACTOR]; // running sum of num pruned points at each bucket
    staggered_bucket_num_points[0] = 0;

    KNN_add_num_pruned_points: for(int j = 0; j < PRUNE_PAR_FACTOR; j++){
        #pragma HLS pipeline II = 1
        int stream_num_elements = num_pruned_points[j];

        total_search_space_points += stream_num_elements;
        staggered_bucket_num_points[j] = total_search_space_points;
#ifndef __SYNTHESIS__
        //printf("num_pruned_points[%d]: %d, staggered_bucket_num_points[%d]: %d \n", j, num_pruned_points[j], j, staggered_bucket_num_points[j]);
#endif
    }

    // profile the number of search space points
    if( (KNNqPointSize == SurKNNqPointSize && SSSearchSpaceStatsInd < MAX_SURFACE_SEARCH_SPACE_STATS) || (KNNqPointSize == CorKNNqPointSize && SSSearchSpaceStatsInd < MAX_CORNER_SEARCH_SPACE_STATS) ){
        SSSearchSpaceStats[SSSearchSpaceStatsInd++] = total_search_space_points;
    } else {
#ifndef __SYNTHESIS__
        printf("KNN From Cache (PAR: %d) MAX Search Space Stats Array Overloaded! SSSearchSpaceStatsInd %d \n", KNNqPointSize, SSSearchSpaceStatsInd);
        fflush(stdout);
#endif
    }

    constexpr int knn_loop_tripcount = int(( BUCKET_SIZE ) * 0.15); // average pruning rate

    KNN_from_cache_loop: for(int knn_i = 0; knn_i < total_search_space_points; knn_i++){

        #pragma HLS pipeline II=KNN_II
        #pragma HLS loop_tripcount min=knn_loop_tripcount max=knn_loop_tripcount

        int prune_stream_num = 0;

        find_stream_num: for(int s_n = 0; s_n < PRUNE_PAR_FACTOR; s_n++){
            #pragma HLS unroll
            if(knn_i >= staggered_bucket_num_points[s_n]){
                prune_stream_num = s_n + 1;
            }
        }

        PointCompressed temp_point; 

        get_temp_point: for(int s_n = 0; s_n < PRUNE_PAR_FACTOR; s_n++){
            #pragma HLS unroll
            if(prune_stream_num == s_n){
                int difference = (s_n == 0) ? 0 : staggered_bucket_num_points[s_n - 1];
                int index = knn_i - difference;
                temp_point = prunedBucketCache[s_n][index];
#ifndef __SYNTHESIS__
                //printf("knn_i: %d, prune_stream_num: %d, index: %d \n", knn_i, prune_stream_num, index);
#endif
            }
        }
        

        compare_knn_neighbours<KNNqPointSize, qt>(0 /* unused b_i*/, temp_point, queryPoints, validQPoints, nearestNeighbours, KnnDistances);
    }

}


template<int KNNqPointSize, int KNN_II, int PRUNE_PAR_FACTOR, int PRUNED_STREAM_SIZE, typename qt>
void knn_from_cache_separated(const int num_pruned_points[SP_SEP][PRUNE_PAR_FACTOR], PointCompressed prunedBucketCache[SP_SEP][PRUNE_PAR_FACTOR][PRUNED_STREAM_SIZE], //PointCompressed bucketCache[BUCKET_SIZE],
        PointCompressed queryPoints[SSQueryBufferSize], int validQPoints, PointCompressed nearestNeighbours[SP_SEP][SP_GSIZE][TOP+1], qt KnnDistances[SP_SEP][SP_GSIZE][TOP+1],
        int SSSearchSpaceStats[MAX_SURFACE_SEARCH_SPACE_STATS], int& SSSearchSpaceStatsInd // this line for profiling
        ){

    #pragma HLS inline off

    int total_search_space_points[SP_SEP] = {0};
    int staggered_bucket_num_points[SP_SEP][PRUNE_PAR_FACTOR]; // running sum of num pruned points at each bucket
    staggered_bucket_num_points[SP_SEP][0] = 0;

    Add_num_pruned_points: for(int sep = 0; sep < SP_SEP; sep++){
        KNN_add_num_pruned_points: for(int j = 0; j < PRUNE_PAR_FACTOR; j++){
            #pragma HLS pipeline II = 1
            int stream_num_elements = num_pruned_points[sep][j];

            total_search_space_points[sep] += stream_num_elements;
            staggered_bucket_num_points[sep][j] = total_search_space_points[sep];
    #ifndef __SYNTHESIS__
            //printf("num_pruned_points[%d]: %d, staggered_bucket_num_points[%d]: %d \n", j, num_pruned_points[j], j, staggered_bucket_num_points[j]);
    #endif
        }
    }

    int max_search_space_points = 0;
    find_max_search_space_points: for(int sep = 0; sep < SP_SEP; sep++){
        if(total_search_space_points[sep] > max_search_space_points){
            max_search_space_points = total_search_space_points[sep];
        }
    }

    // profile the number of search space points
    if( (KNNqPointSize == SurKNNqPointSize && SSSearchSpaceStatsInd < MAX_SURFACE_SEARCH_SPACE_STATS) || (KNNqPointSize == CorKNNqPointSize && SSSearchSpaceStatsInd < MAX_CORNER_SEARCH_SPACE_STATS) ){
        SSSearchSpaceStats[SSSearchSpaceStatsInd++] = max_search_space_points;
    } else {
#ifndef __SYNTHESIS__
        printf("KNN From Cache (PAR: %d) MAX Search Space Stats Array Overloaded! SSSearchSpaceStatsInd %d \n", KNNqPointSize, SSSearchSpaceStatsInd);
        fflush(stdout);
#endif
    }

    constexpr int knn_loop_tripcount = int(( BUCKET_SIZE ) * 0.15); // average pruning rate

    KNN_from_cache_loop: for(int knn_i = 0; knn_i < max_search_space_points; knn_i++){

        #pragma HLS pipeline II=KNN_II
        #pragma HLS loop_tripcount min=knn_loop_tripcount max=knn_loop_tripcount

        KNN_sep_loop: for(int sep = 0; sep < SP_SEP; sep++){
        #pragma HLS unroll

            if(knn_i < total_search_space_points[sep]){

                int prune_stream_num = 0;

                find_stream_num: for(int s_n = 0; s_n < PRUNE_PAR_FACTOR; s_n++){
                    #pragma HLS unroll
                    if(knn_i >= staggered_bucket_num_points[sep][s_n]){
                        prune_stream_num = s_n + 1;
                    }
                }

                PointCompressed temp_point(0, 0, 0, 0); 

                get_temp_point: for(int s_n = 0; s_n < PRUNE_PAR_FACTOR; s_n++){
                    #pragma HLS unroll
                    if(prune_stream_num == s_n){
                        int difference = (s_n == 0) ? 0 : staggered_bucket_num_points[sep][s_n - 1];
                        int index = knn_i - difference;
                        temp_point = prunedBucketCache[sep][s_n][index];
#ifndef __SYNTHESIS__
                    //printf("knn_i: %d, prune_stream_num: %d, index: %d \n", knn_i, prune_stream_num, index);
#endif
                    }
                }
                

                compare_knn_neighbours_separated<KNNqPointSize, qt>(0 /* unused b_i*/, sep, temp_point, queryPoints, validQPoints, nearestNeighbours[sep], KnnDistances[sep]);
            }
        }

    }

}

#ifndef __SYNTHESIS__

static void findMinMax(PointCompressed points[], int numPoints, 
                float &minX, float &maxX, 
                float &minY, float &maxY, 
                float &minZ, float &maxZ) {
    minX = maxX = points[0].x;
    minY = maxY = points[0].y;
    minZ = maxZ = points[0].z;

    for (int i = 1; i < numPoints; ++i) {
        if (points[i].x < minX) minX = points[i].x;
        if (points[i].x > maxX) maxX = points[i].x;

        if (points[i].y < minY) minY = points[i].y;
        if (points[i].y > maxY) maxY = points[i].y;

        if (points[i].z < minZ) minZ = points[i].z;
        if (points[i].z > maxZ) maxZ = points[i].z;
    }
}

static void countOutsidePoints(PointCompressed points[], int numPoints,
                        float minX, float maxX, 
                        float minY, float maxY, 
                        float minZ, float maxZ) {
    int count = 0;
    for (int i = 0; i < numPoints; ++i) {
        if ((points[i].x < minX - 1.0f || points[i].x > maxX + 1.0f) ||
            (points[i].y < minY - 1.0f || points[i].y > maxY + 1.0f) ||
            (points[i].z < minZ - 1.0f || points[i].z > maxZ + 1.0f)) {
            ++count;
        }
    }
    float percentage = static_cast<float>(count) / numPoints * 100.0f;
    std::cout << "Number of points outside the range [min-1, max+1] for x, y, or z: " << count << std::endl;
    std::cout << "Percentage of points outside this criteria: " << percentage << "%" << std::endl;
}

#endif

template<int KNNqPointSize, int KNN_II, int PRUNE_PAR_FACTOR, int PRUNED_STREAM_SIZE, typename qt = knn_dist_t>
void knn_and_package(const int qPIter, 
        PointCompressed qPoints[KNNqPointSize], PointCompressed oPoints[KNNqPointSize],
        //PointCompressed prunedBucketCache[SURFACE_PRUNED_BUCKET_SIZE],
        PointCompressed prunedBucketCache[PRUNE_PAR_FACTOR][PRUNED_STREAM_SIZE],
        int validQPoints,
        int numQPoints, const int num_pruned_points[PRUNE_PAR_FACTOR],  
        hls::stream<KnnToOptData>& Knn_Results_Stream,
        int SSSearchSpaceStats[MAX_SURFACE_SEARCH_SPACE_STATS], int& SSSearchSpaceStatsInd // this line for profiling
        ){

    #pragma HLS inline off

    // load bucket / perform KNN search, can load points and perform queries at the same time

    // number of times needed to go through all query points
    //int qPIterMax = (numQPoints - 1) / KNNqPointSize + 1;


    qt KnnDistances[KNNqPointSize][TOP+1];
    #pragma HLS array_partition variable=KnnDistances complete dim=0
    PointCompressed nearestNeighbours[KNNqPointSize][TOP+1];
    #pragma HLS array_partition variable=nearestNeighbours complete dim=0

    // reset KNN distances
    reset_knn_dist_loop: for(int qp = 0; qp < KNNqPointSize; qp++){
        #pragma HLS unroll
        reset_knn_dist: for(int ii = 0; ii < TOP+1; ii++){
            #pragma HLS unroll
            KnnDistances[qp][ii] = qt(maxF);
        }
    }

    knn_from_cache<KNNqPointSize, KNN_II, PRUNE_PAR_FACTOR, PRUNED_STREAM_SIZE, qt>(num_pruned_points, prunedBucketCache, qPoints, validQPoints, nearestNeighbours, KnnDistances, SSSearchSpaceStats, SSSearchSpaceStatsInd);

#ifndef __SYNTHESIS__
        //printf("Finished knn_from_cache, qPIter: %d \n", qPIter);
#endif

    // package completed KNN queries
    package_knn_queries: for(int qp = 0; qp < KNNqPointSize; qp++){
        #pragma HLS pipeline II=1
        // package data
        KnnToOptData KnnResults;
        float farDistance = 0;
        gather_neighbours_unroll: for(int i = 1; i < TOP+1; i++){
            #pragma HLS unroll
            KnnResults.neighbourPoints[i-1] = pC2pX(nearestNeighbours[qp][i]);
            if(KnnDistances[qp][i] > farDistance){
                farDistance = KnnDistances[qp][i];
            }
        }
        KnnResults.farNeighbourDis = farDistance;

        KnnResults.translatedPoint = pC2pX(qPoints[qp]);
        KnnResults.oriPoint = pC2pX(oPoints[qp]);

        KnnResults.streamValid = (qPIter + qp < numQPoints); // if out of bounds, packet is not valid

        // write into stream
        Knn_Results_Stream.write(KnnResults);

#ifndef __SYNTHESIS__
        //printf("KNN Queries: qp %d ori_point: %s translated_point: %s farDistance: %f, streamValid %x\n", qp, p2s(oPoints[qp]).c_str(), p2s(qPoints[qp]).c_str(), farDistance, KnnResults.streamValid);
        //printf("Nearest Neighbours %s, %s, %s, %s, %s\n", p2s(nearestNeighbours[qp][1]).c_str(), p2s(nearestNeighbours[qp][2]).c_str(), p2s(nearestNeighbours[qp][3]).c_str(), p2s(nearestNeighbours[qp][4]).c_str(), p2s(nearestNeighbours[qp][5]).c_str());
        //fflush(stdout);
#endif

    }

#ifndef __SYNTHESIS__
        //printf("Finished Package KNN Queries, qPIter: %d \n", qPIter);
        //printf("Knn_Results_Stream.size() %d \n", Knn_Results_Stream.size());
        //fflush(stdout);
#endif

}

template<int KNNqPointSize, int KNN_II, int PRUNE_PAR_FACTOR, int PRUNED_STREAM_SIZE, typename qt = knn_dist_t>
void knn_and_package_separated(const int qPIter, 
        PointCompressed qPoints[KNNqPointSize], PointCompressed oPoints[KNNqPointSize],
        //PointCompressed prunedBucketCache[SURFACE_PRUNED_BUCKET_SIZE],
        PointCompressed prunedBucketCache[SP_SEP][PRUNE_PAR_FACTOR][PRUNED_STREAM_SIZE],
        int validQPoints,
        int numQPoints, const int num_pruned_points[SP_SEP][PRUNE_PAR_FACTOR],  
        hls::stream<KnnToOptData>& Knn_Results_Stream,
        int SSSearchSpaceStats[MAX_SURFACE_SEARCH_SPACE_STATS], int& SSSearchSpaceStatsInd // this line for profiling
        ){

    #pragma HLS inline off

    qt KnnDistances[SP_SEP][SP_GSIZE][TOP+1];
    #pragma HLS array_partition variable=KnnDistances complete dim=0
    PointCompressed nearestNeighbours[SP_SEP][SP_GSIZE][TOP+1];
    #pragma HLS array_partition variable=nearestNeighbours complete dim=0

    // reset KNN distances
    reset_dist_loop: for(int sep = 0; sep < SP_SEP; sep++){
    #pragma HLS unroll
        reset_knn_dist_loop: for(int qp = 0; qp < SP_GSIZE; qp++){
            #pragma HLS unroll
            reset_knn_dist: for(int ii = 0; ii < TOP+1; ii++){
                #pragma HLS unroll
                KnnDistances[sep][qp][ii] = qt(maxF);
            }
        }
    }

    knn_from_cache_separated<KNNqPointSize, KNN_II, PRUNE_PAR_FACTOR, PRUNED_STREAM_SIZE, qt>(num_pruned_points, prunedBucketCache, qPoints, validQPoints, nearestNeighbours, KnnDistances, SSSearchSpaceStats, SSSearchSpaceStatsInd);

#ifndef __SYNTHESIS__
        //printf("Finished knn_from_cache, qPIter: %d \n", qPIter);
#endif

    // package completed KNN queries
    package_knn_queries: for(int sep = 0; sep < SP_SEP; sep++){
        for(int qp = 0; qp < SP_GSIZE; qp++){
            #pragma HLS pipeline II=1
            // package data
            KnnToOptData KnnResults;
            float farDistance = 0;
            gather_neighbours_unroll: for(int i = 1; i < TOP+1; i++){
                #pragma HLS unroll
                KnnResults.neighbourPoints[i-1] = pC2pX(nearestNeighbours[sep][qp][i]);
                if(KnnDistances[sep][qp][i] > farDistance){
                    farDistance = KnnDistances[sep][qp][i];
                }
            }
            KnnResults.farNeighbourDis = farDistance;

            KnnResults.translatedPoint = pC2pX(qPoints[sep*SP_GSIZE + qp]);
            KnnResults.oriPoint = pC2pX(oPoints[sep*SP_GSIZE + qp]);

            KnnResults.streamValid = (qPIter + sep * SP_GSIZE + qp < numQPoints); // if out of bounds, packet is not valid

            // write into stream
            Knn_Results_Stream.write(KnnResults);

#ifndef __SYNTHESIS__
            //printf("KNN Queries: qp %d ori_point: %s translated_point: %s farDistance: %f, streamValid %x\n", qp, p2s(oPoints[qp]).c_str(), p2s(qPoints[qp]).c_str(), farDistance, KnnResults.streamValid);
            //printf("Nearest Neighbours %s, %s, %s, %s, %s\n", p2s(nearestNeighbours[qp][1]).c_str(), p2s(nearestNeighbours[qp][2]).c_str(), p2s(nearestNeighbours[qp][3]).c_str(), p2s(nearestNeighbours[qp][4]).c_str(), p2s(nearestNeighbours[qp][5]).c_str());
            //fflush(stdout);
#endif

        }
    }

#ifndef __SYNTHESIS__
        //printf("Finished Package KNN Queries, qPIter: %d \n", qPIter);
        //printf("Knn_Results_Stream.size() %d \n", Knn_Results_Stream.size());
        //fflush(stdout);
#endif

}

/*static int f2int32(float value){
    return *(int*)(& value);
}*/
/*static int f2int32(float value){
    return *(int*)(& value);
}*/
/*float f2int32(float value){ // casting to int32 for comparisons only works for all positive values
    return value;
}*/

template<int KNNqPointSize, int PRUNE_PAR_FACTOR, int PRUNED_STREAM_SIZE> // prune par factor defined in lidar_slam.hpp
void prune_knn_bucket(const int qPIter, 
        PointCompressed qPoints[KNNqPointSize], PointCompressed oPoints[KNNqPointSize],
        PointCompressed bucketCache[BUCKET_SIZE],
        PointCompressed prunedBucketCache[PRUNE_PAR_FACTOR][PRUNED_STREAM_SIZE],
        PointCompressed queryPoints[SSQueryBufferSize], PointCompressed originalPoints[SSQueryBufferSize], const int numQPoints, int& validQPoints, int num_pruned_points[PRUNE_PAR_FACTOR]){

    #pragma HLS inline off

    // find the min and max x, y, and z of the query points, then prune the loaded buckets for this set of query points

    float minX, maxX;
    float minY, maxY;
    float minZ, maxZ;

    minX = maxX = queryPoints[qPIter].x;
    minY = maxY = queryPoints[qPIter].y;
    minZ = maxZ = queryPoints[qPIter].z;

#ifndef __SYNTHESIS__
    float test_minX, test_maxX;
    float test_minY, test_maxY;
    float test_minZ, test_maxZ;
    test_minX = test_maxX = queryPoints[qPIter].x;
    test_minY = test_maxY = queryPoints[qPIter].y;
    test_minZ = test_maxZ = queryPoints[qPIter].z;
#endif

    validQPoints = 0;

    // package these query points, then find min/max
    package_query_points_loop: for(int qp = 0; qp < KNNqPointSize; qp++){
        #pragma HLS pipeline II=1
        if(qPIter + qp < numQPoints){
            PointCompressed point = queryPoints[qPIter + qp];
            qPoints[qp] = point;
            oPoints[qp] = originalPoints[qPIter + qp];

            validQPoints++;

            // find the min and max x, y and z 
            if ((point.x) < (minX)) minX = point.x;
            if ((point.x) > (maxX)) maxX = point.x;
            if ((point.y) < (minY)) minY = point.y;

            if ((point.y) > (maxY)) maxY = point.y;
            if ((point.z) < (minZ)) minZ = point.z;
            if ((point.z) > (maxZ)) maxZ = point.z;

#ifndef __SYNTHESIS__
            if (point.x < test_minX) test_minX = point.x;
            if ((point.x) > (test_maxX)) test_maxX = point.x;

            if ((point.y) < (test_minY)) test_minY = point.y;
            if ((point.y) > (test_maxY)) test_maxY = point.y;

            if ((point.z) < (test_minZ)) test_minZ = point.z;
            if ((point.z) > (test_maxZ)) test_maxZ = point.z;

            if 
            (
                minX != test_minX ||
                minY != test_minY ||
                minZ != test_minZ ||
                maxX != test_maxX ||
                maxY != test_maxY ||
                maxZ != test_maxZ 
            ) {
                printf("Outputs not matching!\n");
                printf("New query point: (%f, %f, %f)\n", point.x, point.y, point.z);
                printf("minX: %f maxX: %f minY: %f maxY: %f minZ: %f maxZ: %f\n", minX, maxX, minY, maxY, minZ, maxZ);
                printf("test_minX: %f test_maxX: %f test_minY: %f test_maxY: %f test_minZ: %f test_maxZ: %f\n", test_minX, test_maxX, test_minY, test_maxY, test_minZ, test_maxZ);
            }


#endif
        }
    }

    // update the bounding cube, to have 1 + the walls of the bounding cube, such that the sqr distance of any point outside is always greater than 1

    minX -= 1.0f;
    minY -= 1.0f;
    minZ -= 1.0f;

    maxX += 1.0f;
    maxY += 1.0f;
    maxZ += 1.0f;

    Set_Num_Pruned_Points_Zero: for(int i = 0; i < PRUNE_PAR_FACTOR; i++){
        #pragma HLS unroll
        num_pruned_points[i] = 0;
    }

    // if none of the query points are valid, do not execute pruning
    if(validQPoints == 0){
        return;
    }

    // prune the KNN bucket points
    for (int i = 0; i < BUCKET_SIZE; i+=PRUNE_PAR_FACTOR) {
    #pragma HLS pipeline II = 1
        for(int j = 0; j < PRUNE_PAR_FACTOR; j++){
        #pragma HLS unroll

            PointCompressed point = bucketCache[i+j];

#ifndef __SYNTHESIS__
            //printf("%x, bucketCache[%d], point(x, y, z, i) = (%f, %f, %f, %f) \n", &point, i, point.x, point.y, point.z, point.intensity);
            //std::fflush(stdout);
#endif 

//            if ((f2int32(point.x) < minX || f2int32(point.x > maxX) ) ||
//                (f2int32(point.y) < minY || f2int32(point.y > maxY) ) ||
//                (f2int32(point.z) < minZ || f2int32(point.z) > maxZ )) {

            if (((point.x) < minX || (point.x > maxX) ) ||
                ((point.y) < minY || (point.y > maxY) ) ||
                ((point.z) < minZ || (point.z > maxZ) )) {
                // point should not be included
                // pass
            } else {
                // point should be included
                int index = num_pruned_points[j];
                if(index < PRUNED_STREAM_SIZE ){
                    prunedBucketCache[j][index] = point;
                    num_pruned_points[j]++;
                }
#ifndef __SYNTHESIS__
            //printf("Bucket Point, nowhere to write \n");
            //std::fflush(stdout);
#endif 
            }
        }

    }
#ifndef __SYNTHESIS__
		if(0){
			int total_unpruned_size = 0;
			for(int j = 0; j < PRUNE_PAR_FACTOR; j++){
					total_unpruned_size += num_pruned_points[j];
			}
			float percentage = (float(BUCKET_SIZE - total_unpruned_size) / float(BUCKET_SIZE)) * 100.0f;

			// Get filename from environment variable or use default
			const char* env_filename = std::getenv("PRUNE_OUTPUT_FILE");
			std::string filename = (env_filename && env_filename[0] != '\0') ? env_filename : "pruning_ratio.txt";

			std::ofstream out_file(filename, std::ios::app);
			if (out_file.is_open()) {
					out_file << "Pruning Ratio: " << percentage << "%" << std::endl;
			} else {
					std::cerr << "Error: Unable to open output file '" << filename << "'" << std::endl;
			}
			if (percentage == 50.0f){
					out_file << "50% oddity! breakpoint here" << std::endl;
					printf("minX: %f maxX: %f minY: %f maxY: %f minZ: %f maxZ: %f\n", minX, maxX, minY, maxY, minZ, maxZ);
					printf("test_minX: %f test_maxX: %f test_minY: %f test_maxY: %f test_minZ: %f test_maxZ: %f\n", test_minX, test_maxX, test_minY, test_maxY, test_minZ, test_maxZ);

									for(int qp = 0; qp < KNNqPointSize; qp++){
											if(qPIter + qp < numQPoints){
													PointCompressed point = queryPoints[qPIter + qp];
													qPoints[qp] = point;
													oPoints[qp] = originalPoints[qPIter + qp];
															printf("Query points: (%f, %f, %f)\n", point.x, point.y, point.z);
													}
											}
									for (int i = 0; i < BUCKET_SIZE; i+=PRUNE_PAR_FACTOR) {
											for(int j = 0; j < PRUNE_PAR_FACTOR; j++){
													PointCompressed point = bucketCache[i+j];
													#ifndef __SYNTHESIS__
															printf("%x, bucketCache[%d], point(x, y, z, i) = (%f, %f, %f, %f) \n", &point, i, point.x, point.y, point.z, point.intensity);
															std::fflush(stdout);
													#endif 
											}
									}

			}
		}
#endif // __SYNTHESIS__

}

template<int KNNqPointSize, int PRUNE_PAR_FACTOR, int PRUNED_STREAM_SIZE> // prune par factor defined in lidar_slam.hpp
void prune_knn_bucket_separated(const int qPIter, 
        PointCompressed qPoints[KNNqPointSize], PointCompressed oPoints[KNNqPointSize],
        PointCompressed bucketCache[BUCKET_SIZE],
        PointCompressed prunedBucketCache[SP_SEP][PRUNE_PAR_FACTOR][PRUNED_STREAM_SIZE],
        PointCompressed queryPoints[SSQueryBufferSize], PointCompressed originalPoints[SSQueryBufferSize], const int numQPoints, int& validQPoints, int num_pruned_points[SP_SEP][PRUNE_PAR_FACTOR]){

    #pragma HLS inline off

    // find the min and max x, y, and z of the query points, then prune the loaded buckets for this set of query points, do it for separate groups of query points to improve pruning ratios

    float minX[SP_SEP], maxX[SP_SEP];
    float minY[SP_SEP], maxY[SP_SEP];
    float minZ[SP_SEP], maxZ[SP_SEP];

    #pragma HLS array_partition variable=minX complete dim=0
    #pragma HLS array_partition variable=minY complete dim=0
    #pragma HLS array_partition variable=minZ complete dim=0
    #pragma HLS array_partition variable=maxX complete dim=0
    #pragma HLS array_partition variable=maxY complete dim=0
    #pragma HLS array_partition variable=maxZ complete dim=0

    SP_SEP_SET_ZERO: for(int i = 0; i < SP_SEP; i++){
        #pragma HLS unroll
        minX[i] = maxX[i] = queryPoints[qPIter + SP_GSIZE * i ].x;
        minY[i] = maxY[i] = queryPoints[qPIter + SP_GSIZE * i ].y;
        minZ[i] = maxZ[i] = queryPoints[qPIter + SP_GSIZE * i ].z;
    }

    validQPoints = 0;

    // package these query points, then find min/max
    package_qp_sp_sep: for(int sep = 0; sep < SP_SEP; sep++){
        package_query_points_loop: for(int qp = 0; qp < SP_GSIZE; qp++){
            #pragma HLS pipeline II=1
            if(qPIter + (sep * SP_GSIZE) + qp < numQPoints){
                PointCompressed point = queryPoints[qPIter + (sep * SP_GSIZE) + qp];
                qPoints[(sep * SP_GSIZE) + qp] = point;
                oPoints[(sep * SP_GSIZE) + qp] = originalPoints[qPIter + (sep * SP_GSIZE) + qp];

                validQPoints++;

                // find the min and max x, y and z 
                if ((point.x) < (minX[sep])) minX[sep] = point.x;
                if ((point.x) > (maxX[sep])) maxX[sep] = point.x;
                if ((point.y) < (minY[sep])) minY[sep] = point.y;

                if ((point.y) > (maxY[sep])) maxY[sep] = point.y;
                if ((point.z) < (minZ[sep])) minZ[sep] = point.z;
                if ((point.z) > (maxZ[sep])) maxZ[sep] = point.z;

            }
        }
    }

    // update the bounding cube, to have 1 + the walls of the bounding cube, such that the sqr distance of any point outside is always greater than 1
    SP_SEP_UPDATE_BOUNDING_BOX: for(int i = 0; i < SP_SEP; i++){
    #pragma HLS unroll
        minX[i] -= 1.0f;
        minY[i] -= 1.0f;
        minZ[i] -= 1.0f;

        maxX[i] += 1.0f;
        maxY[i] += 1.0f;
        maxZ[i] += 1.0f;
    }


    SP_SEP_Set_Num_Pruned_Points_Zero: for(int sep = 0; sep < SP_SEP; sep++){
        Set_Num_Pruned_Points_Zero: for(int i = 0; i < PRUNE_PAR_FACTOR; i++){
            #pragma HLS unroll
            num_pruned_points[sep][i] = 0;
        }
    }

    // assume at least one qpoint is valid
    //if(validQPoints == 0){
    //    return;
    //}

    // prune the KNN bucket points
    SP_SEP_PRUNE_POINTS: for (int i = 0; i < BUCKET_SIZE; i+=PRUNE_PAR_FACTOR) {
    #pragma HLS pipeline II = 1

        for(int sep = 0; sep < SP_SEP; sep++){
        #pragma HLS unroll

            for(int j = 0; j < PRUNE_PAR_FACTOR; j++){
            #pragma HLS unroll

                PointCompressed point = bucketCache[i+j];


                if (((point.x) < minX[sep] || (point.x > maxX[sep]) ) ||
                    ((point.y) < minY[sep] || (point.y > maxY[sep]) ) ||
                    ((point.z) < minZ[sep] || (point.z > maxZ[sep]) )) {
                    // point should not be included
                    // pass
                } else {
                    // point should be included
                    int index = num_pruned_points[sep][j];
                    if(index < PRUNED_STREAM_SIZE ){
                        prunedBucketCache[sep][j][index] = point;
                        num_pruned_points[sep][j]++;
                    }
                }
            }
        }

    }

}
