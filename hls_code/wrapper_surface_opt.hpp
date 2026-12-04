#pragma once

void knn_and_surface_opt(PointCompressed bucketCache[BUCKET_SIZE], int bNum,
                PointCompressed queryPoints[SSQueryBufferSize], PointCompressed originalPoints[SSQueryBufferSize], int numQPoints,
                PointXYZ laserCloudOriArr[SSsize_Max], PointCompressed coeffSelArr[SSsize_Max], int& arrIndex,
                int SSSearchSpaceStats[MAX_SURFACE_SEARCH_SPACE_STATS], int& SSSearchSpaceStatsInd // this line for profiling
                )
{
    #pragma HLS inline off
    hls::stream<KnnToOptData, SurKNNqPointSize + 3> Knn_Results_Stream_A;
    hls::stream<KnnToOptData, SurKNNqPointSize + 3> Knn_Results_Stream_B;

    int num_pruned_points_A[SP_SEP][SURFACE_PRUNE_PAR_FACTOR];
    int num_pruned_points_B[SP_SEP][SURFACE_PRUNE_PAR_FACTOR];
    #pragma HLS array_partition variable=num_pruned_points_A complete dim=0
    #pragma HLS array_partition variable=num_pruned_points_B complete dim=0

    PointCompressed prunedBucket_A[SP_SEP][SURFACE_PRUNE_PAR_FACTOR][SURFACE_PRUNE_STREAM_SIZE];
    PointCompressed prunedBucket_B[SP_SEP][SURFACE_PRUNE_PAR_FACTOR][SURFACE_PRUNE_STREAM_SIZE];
    #pragma HLS array_partition variable=prunedBucket_A complete dim=1
    #pragma HLS array_partition variable=prunedBucket_B complete dim=1
    #pragma HLS array_partition variable=prunedBucket_A complete dim=2
    #pragma HLS array_partition variable=prunedBucket_B complete dim=2

    PointCompressed qPoints_A[SurKNNqPointSize];
    PointCompressed oPoints_A[SurKNNqPointSize];
    #pragma HLS array_partition variable=qPoints_A complete dim=0
    //#pragma HLS array_partition variable=oPoints_A complete dim=0
    PointCompressed qPoints_B[SurKNNqPointSize];
    PointCompressed oPoints_B[SurKNNqPointSize];
    #pragma HLS array_partition variable=qPoints_B complete dim=0
    //#pragma HLS array_partition variable=oPoints_B complete dim=0

    int validQPoints_A = 0;
    int validQPoints_B = 0;

    int pingpong = 0;


    prune_knn_bucket_separated<SurKNNqPointSize, SURFACE_PRUNE_PAR_FACTOR, SURFACE_PRUNE_STREAM_SIZE>(0 /*qPIter*/, qPoints_A, oPoints_A, 
                                    bucketCache, prunedBucket_A, queryPoints, originalPoints, numQPoints, validQPoints_A, num_pruned_points_A);


    prune_knn_bucket_separated<SurKNNqPointSize, SURFACE_PRUNE_PAR_FACTOR, SURFACE_PRUNE_STREAM_SIZE>(SurKNNqPointSize, qPoints_B, oPoints_B, 
                                    bucketCache, prunedBucket_B, queryPoints, originalPoints, numQPoints, validQPoints_B, num_pruned_points_B);
    knn_and_package_separated<SurKNNqPointSize, SurKNN_II, SURFACE_PRUNE_PAR_FACTOR, SURFACE_PRUNE_STREAM_SIZE>(0 /*qPIter*/ , qPoints_A, oPoints_A, prunedBucket_A, validQPoints_A, numQPoints, num_pruned_points_A, Knn_Results_Stream_A, SSSearchSpaceStats, SSSearchSpaceStatsInd);

    int prev_qPIter = SurKNNqPointSize;

    knn_and_surface_opt_qPIter_loop: for(int qPIter = SurKNNqPointSize * 2; qPIter < numQPoints; qPIter+= SurKNNqPointSize){
        #pragma HLS loop_tripcount min = 100/SurKNNqPointSize max = 100/SurKNNqPointSize
        if(pingpong == 0){
            prune_knn_bucket_separated<SurKNNqPointSize, SURFACE_PRUNE_PAR_FACTOR, SURFACE_PRUNE_STREAM_SIZE>(qPIter, qPoints_A, oPoints_A, 
                                            bucketCache, prunedBucket_A, queryPoints, originalPoints, numQPoints, validQPoints_A, num_pruned_points_A);
            knn_and_package_separated<SurKNNqPointSize, SurKNN_II, SURFACE_PRUNE_PAR_FACTOR, SURFACE_PRUNE_STREAM_SIZE>( prev_qPIter, qPoints_B, oPoints_B, prunedBucket_B, validQPoints_B, numQPoints, num_pruned_points_B, Knn_Results_Stream_B, SSSearchSpaceStats, SSSearchSpaceStatsInd);

            surfaceOptimization(numQPoints, Knn_Results_Stream_A, laserCloudOriArr, coeffSelArr, arrIndex);

            prev_qPIter = qPIter;
            pingpong = 1;
        } else {
            // pingpong == 1 
            prune_knn_bucket_separated<SurKNNqPointSize, SURFACE_PRUNE_PAR_FACTOR, SURFACE_PRUNE_STREAM_SIZE>(qPIter, qPoints_B, oPoints_B, 
                                            bucketCache, prunedBucket_B, queryPoints, originalPoints, numQPoints, validQPoints_B, num_pruned_points_B);
            knn_and_package_separated<SurKNNqPointSize, SurKNN_II, SURFACE_PRUNE_PAR_FACTOR, SURFACE_PRUNE_STREAM_SIZE>( prev_qPIter, qPoints_A, oPoints_A, prunedBucket_A, validQPoints_A, numQPoints, num_pruned_points_A, Knn_Results_Stream_A, SSSearchSpaceStats, SSSearchSpaceStatsInd);

            surfaceOptimization(numQPoints, Knn_Results_Stream_B, laserCloudOriArr, coeffSelArr, arrIndex);

            prev_qPIter = qPIter;
            pingpong = 0;
        }
    }
    if(pingpong == 0){
        knn_and_package_separated<SurKNNqPointSize, SurKNN_II, SURFACE_PRUNE_PAR_FACTOR, SURFACE_PRUNE_STREAM_SIZE>( prev_qPIter, qPoints_B, oPoints_B, prunedBucket_B, validQPoints_B, numQPoints, num_pruned_points_B, Knn_Results_Stream_B, SSSearchSpaceStats, SSSearchSpaceStatsInd);
        surfaceOptimization(numQPoints, Knn_Results_Stream_A, laserCloudOriArr, coeffSelArr, arrIndex);


        surfaceOptimization(numQPoints, Knn_Results_Stream_B, laserCloudOriArr, coeffSelArr, arrIndex);
    } else {
        // pingpong == 1
        knn_and_package_separated<SurKNNqPointSize, SurKNN_II, SURFACE_PRUNE_PAR_FACTOR, SURFACE_PRUNE_STREAM_SIZE>( prev_qPIter, qPoints_A, oPoints_A, prunedBucket_A, validQPoints_A, numQPoints, num_pruned_points_A, Knn_Results_Stream_A, SSSearchSpaceStats, SSSearchSpaceStatsInd);
        surfaceOptimization(numQPoints, Knn_Results_Stream_B, laserCloudOriArr, coeffSelArr, arrIndex);

        surfaceOptimization(numQPoints, Knn_Results_Stream_A, laserCloudOriArr, coeffSelArr, arrIndex);
    }
}

void wrapper_surface_opt(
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
    // Surface Points



    // coarse grained parallelism, load bucket, perform KNN search, then perform processing

    // two sets of data for double buffer
    PointCompressed queryPoints_A[SSQueryBufferSize];     // load all query points
    PointCompressed originalPoints_A[SSQueryBufferSize];
    int numQPoints_A = 0;
    bool isBucketCached_A = false;                        // load bucket data
    PointCompressed bucketCache_A[BUCKET_SIZE];
    #pragma HLS array_partition variable=bucketCache_A cyclic factor=SURFACE_PRUNE_PAR_FACTOR dim=0 

    PointCompressed queryPoints_B[SSQueryBufferSize];
    PointCompressed originalPoints_B[SSQueryBufferSize];
    int numQPoints_B = 0;
    bool isBucketCached_B = false;
    PointCompressed bucketCache_B[BUCKET_SIZE];
    #pragma HLS array_partition variable=bucketCache_B cyclic factor=SURFACE_PRUNE_PAR_FACTOR dim=0 

    // gather the query points and memory bucket
    int bNum_A = SS_SeqBucketHitNums[0];
    numQPoints_A = 0;
    isBucketCached_A = false;
    surface_gather_qpoints(SSsize, bNum_A, numQPoints_A, SS_PointsSortList, SS_BucketsHitList,
                    queryPoints_A, originalPoints_A, SurfaceScan_Points, SurfaceScan_PointsTranslated, SSQPtsPerBucket, SSQPtsPerBucketInd);
    load_from_memory(isBucketCached_A, bucketCache_A, bNum_A, surfaceTreeBuckets);

    int bNum_B = 0;

    int pingpong = 0;
    // go through all buckets
    iter_through_buckets: for(int b_i = 1; b_i < SSnumHitBuckets; b_i++){
            #pragma HLS loop_tripcount min=13 max=13 // can adjust

            if(pingpong == 0){

                // get the nonzero bucket we are working on    
                bNum_B = SS_SeqBucketHitNums[b_i];
                numQPoints_B = 0;
                isBucketCached_B = false;
                surface_gather_qpoints(SSsize, bNum_B, numQPoints_B, SS_PointsSortList, SS_BucketsHitList,
                                queryPoints_B, originalPoints_B, SurfaceScan_Points, SurfaceScan_PointsTranslated, SSQPtsPerBucket, SSQPtsPerBucketInd);
                load_from_memory(isBucketCached_B, bucketCache_B, bNum_B, surfaceTreeBuckets);

                knn_and_surface_opt(bucketCache_A, bNum_A, queryPoints_A, originalPoints_A, numQPoints_A, surfaceLaserCloudOriArr, surfaceCoeffSelArr, surfaceArrIndex, SSSearchSpaceStats, SSSearchSpaceStatsInd);
                pingpong = 1;

            } else { // pingpong == 1

                // get the nonzero bucket we are working on    
                bNum_A = SS_SeqBucketHitNums[b_i];
                numQPoints_A = 0;
                isBucketCached_A = false;
                surface_gather_qpoints(SSsize, bNum_A, numQPoints_A, SS_PointsSortList, SS_BucketsHitList,
                                queryPoints_A, originalPoints_A, SurfaceScan_Points, SurfaceScan_PointsTranslated, SSQPtsPerBucket, SSQPtsPerBucketInd);
                load_from_memory(isBucketCached_A, bucketCache_A, bNum_A, surfaceTreeBuckets);

                knn_and_surface_opt(bucketCache_B, bNum_B, queryPoints_B, originalPoints_B, numQPoints_B, surfaceLaserCloudOriArr, surfaceCoeffSelArr, surfaceArrIndex, SSSearchSpaceStats, SSSearchSpaceStatsInd);
                pingpong = 0;

            }

#ifndef __SYNTHESIS__
            //printf("Working on Bucket: %d with numQPoints: %d \n", bNum, numQPoints);
#endif

#ifndef __SYNTHESIS__
    //printf("Finished knn and surface opt\n");
#endif
    }

    if(pingpong == 0){
        knn_and_surface_opt(bucketCache_A, bNum_A, queryPoints_A, originalPoints_A, numQPoints_A, surfaceLaserCloudOriArr, surfaceCoeffSelArr, surfaceArrIndex, SSSearchSpaceStats, SSSearchSpaceStatsInd);

    } else { // pingpong == 1

        knn_and_surface_opt(bucketCache_B, bNum_B, queryPoints_B, originalPoints_B, numQPoints_B, surfaceLaserCloudOriArr, surfaceCoeffSelArr, surfaceArrIndex, SSSearchSpaceStats, SSSearchSpaceStatsInd);
    }
    
}