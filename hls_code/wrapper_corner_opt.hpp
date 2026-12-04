#pragma once

void knn_and_corner_opt(PointCompressed bucketCache[BUCKET_SIZE], int bNum,
                PointCompressed queryPoints[CSQueryBufferSize], PointCompressed originalPoints[CSQueryBufferSize], int numQPoints,
                PointXYZ laserCloudOriArr[CSsize_Max], PointCompressed coeffSelArr[CSsize_Max], int& arrIndex,
                int CSSearchSpaceStats[MAX_CORNER_SEARCH_SPACE_STATS], int& CSSearchSpaceStatsInd // this line for profiling
                )
{
    #pragma HLS inline off
    hls::stream<KnnToOptData, CorKNNqPointSize + 3> Knn_Results_Stream_A; // May need to adjust depth
    hls::stream<KnnToOptData, CorKNNqPointSize + 3> Knn_Results_Stream_B;

    int num_pruned_points_A[CORNER_PRUNE_PAR_FACTOR];
    int num_pruned_points_B[CORNER_PRUNE_PAR_FACTOR];
    #pragma HLS array_partition variable=num_pruned_points_A complete dim=0
    #pragma HLS array_partition variable=num_pruned_points_B complete dim=0

    PointCompressed prunedBucket_A[CORNER_PRUNE_PAR_FACTOR][CORNER_PRUNE_STREAM_SIZE];
    PointCompressed prunedBucket_B[CORNER_PRUNE_PAR_FACTOR][CORNER_PRUNE_STREAM_SIZE];
    #pragma HLS array_partition variable=prunedBucket_A complete dim=1
    #pragma HLS array_partition variable=prunedBucket_B complete dim=1

    PointCompressed qPoints_A[CorKNNqPointSize];
    PointCompressed oPoints_A[CorKNNqPointSize];
    #pragma HLS array_partition variable=qPoints_A complete dim=0
    //#pragma HLS array_partition variable=oPoints_A complete dim=0
    PointCompressed qPoints_B[CorKNNqPointSize];
    PointCompressed oPoints_B[CorKNNqPointSize];
    #pragma HLS array_partition variable=qPoints_B complete dim=0
    //#pragma HLS array_partition variable=oPoints_B complete dim=0

    int validQPoints_A = 0;
    int validQPoints_B = 0;

    int pingpong = 0;

    prune_knn_bucket<CorKNNqPointSize, CORNER_PRUNE_PAR_FACTOR, CORNER_PRUNE_STREAM_SIZE>(0 /*qPIter*/, qPoints_A, oPoints_A, 
                                    bucketCache, prunedBucket_A, queryPoints, originalPoints, numQPoints, validQPoints_A, num_pruned_points_A);


    prune_knn_bucket<CorKNNqPointSize, CORNER_PRUNE_PAR_FACTOR, CORNER_PRUNE_STREAM_SIZE>(CorKNNqPointSize, qPoints_B, oPoints_B, 
                                    bucketCache, prunedBucket_B, queryPoints, originalPoints, numQPoints, validQPoints_B, num_pruned_points_B);
    knn_and_package<CorKNNqPointSize, CorKNN_II, CORNER_PRUNE_PAR_FACTOR, CORNER_PRUNE_STREAM_SIZE>( 0 /*qPIter*/, qPoints_A, oPoints_A, prunedBucket_A, validQPoints_A, numQPoints, num_pruned_points_A, Knn_Results_Stream_A, CSSearchSpaceStats, CSSearchSpaceStatsInd);

    int prev_qPIter = CorKNNqPointSize;

    knn_and_corner_opt_qPIter_loop: for(int qPIter = CorKNNqPointSize * 2; qPIter < numQPoints; qPIter+= CorKNNqPointSize){
        #pragma HLS loop_tripcount min = 32/CorKNNqPointSize max = 32/CorKNNqPointSize
        if(pingpong == 0){
            prune_knn_bucket<CorKNNqPointSize, CORNER_PRUNE_PAR_FACTOR, CORNER_PRUNE_STREAM_SIZE>(qPIter, qPoints_A, oPoints_A, 
                                            bucketCache, prunedBucket_A, queryPoints, originalPoints, numQPoints, validQPoints_A, num_pruned_points_A);
            knn_and_package<CorKNNqPointSize, CorKNN_II, CORNER_PRUNE_PAR_FACTOR, CORNER_PRUNE_STREAM_SIZE>( prev_qPIter, qPoints_B, oPoints_B, prunedBucket_B, validQPoints_B, numQPoints, num_pruned_points_B, Knn_Results_Stream_B, CSSearchSpaceStats, CSSearchSpaceStatsInd);
            cornerOptimization<corner_opt_t>(numQPoints, Knn_Results_Stream_A, laserCloudOriArr, coeffSelArr, arrIndex);

            prev_qPIter = qPIter;
            pingpong = 1;
        } else {
            // pingpong == 1 
            prune_knn_bucket<CorKNNqPointSize, CORNER_PRUNE_PAR_FACTOR, CORNER_PRUNE_STREAM_SIZE>(qPIter, qPoints_B, oPoints_B, 
                                            bucketCache, prunedBucket_B, queryPoints, originalPoints, numQPoints, validQPoints_B, num_pruned_points_B);
            knn_and_package<CorKNNqPointSize, CorKNN_II, CORNER_PRUNE_PAR_FACTOR, CORNER_PRUNE_STREAM_SIZE>( prev_qPIter, qPoints_A, oPoints_A, prunedBucket_A, validQPoints_A, numQPoints, num_pruned_points_A, Knn_Results_Stream_A, CSSearchSpaceStats, CSSearchSpaceStatsInd);
            cornerOptimization<corner_opt_t>(numQPoints, Knn_Results_Stream_B, laserCloudOriArr, coeffSelArr, arrIndex);

            prev_qPIter = qPIter;
            pingpong = 0;
        }
    }
    if(pingpong == 0){
        knn_and_package<CorKNNqPointSize, CorKNN_II, CORNER_PRUNE_PAR_FACTOR, CORNER_PRUNE_STREAM_SIZE>( prev_qPIter, qPoints_B, oPoints_B, prunedBucket_B, validQPoints_B, numQPoints, num_pruned_points_B, Knn_Results_Stream_B, CSSearchSpaceStats, CSSearchSpaceStatsInd);
        cornerOptimization<corner_opt_t>(numQPoints, Knn_Results_Stream_A, laserCloudOriArr, coeffSelArr, arrIndex);

        cornerOptimization<corner_opt_t>(numQPoints, Knn_Results_Stream_B, laserCloudOriArr, coeffSelArr, arrIndex);
    } else {
        // pingpong == 1
        knn_and_package<CorKNNqPointSize, CorKNN_II, CORNER_PRUNE_PAR_FACTOR, CORNER_PRUNE_STREAM_SIZE>( prev_qPIter, qPoints_A, oPoints_A, prunedBucket_A, validQPoints_A, numQPoints, num_pruned_points_A, Knn_Results_Stream_A, CSSearchSpaceStats, CSSearchSpaceStatsInd);
        cornerOptimization<corner_opt_t>(numQPoints, Knn_Results_Stream_B, laserCloudOriArr, coeffSelArr, arrIndex);

        cornerOptimization<corner_opt_t>(numQPoints, Knn_Results_Stream_A, laserCloudOriArr, coeffSelArr, arrIndex);
    }
}

void wrapper_corner_opt(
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
    int& CSSearchSpaceStatsInd // end
    )
{

    #pragma HLS inline off
                                    
    // course grained parallelism, load bucket, perform KNN search, then perform processing

    // two sets of data for double buffer
    PointCompressed queryPoints_A[CSQueryBufferSize];     // load all query points
    PointCompressed originalPoints_A[CSQueryBufferSize];
    int numQPoints_A = 0;
    bool isBucketCached_A = false;                        // load bucket data
    PointCompressed bucketCache_A[BUCKET_SIZE];
    #pragma HLS array_partition variable=bucketCache_A cyclic factor=CORNER_PRUNE_PAR_FACTOR dim=0 

    PointCompressed queryPoints_B[CSQueryBufferSize];
    PointCompressed originalPoints_B[CSQueryBufferSize];
    int numQPoints_B = 0;
    bool isBucketCached_B = false;
    PointCompressed bucketCache_B[BUCKET_SIZE];
    #pragma HLS array_partition variable=bucketCache_B cyclic factor=CORNER_PRUNE_PAR_FACTOR dim=0 

    // gather the query points and memory bucket
    int bNum_A = CS_SeqBucketHitNums[0];
    numQPoints_A = 0;
    isBucketCached_A = false;
    corner_gather_qpoints(CSsize, bNum_A, numQPoints_A, CS_PointsSortList, CS_BucketsHitList,
                    queryPoints_A, originalPoints_A, CornerScan_Points, CornerScan_PointsTranslated, CSQPtsPerBucket, CSQPtsPerBucketInd);
    load_from_memory(isBucketCached_A, bucketCache_A, bNum_A, cornerTreeBuckets);

    int bNum_B = 0;

    int pingpong = 0;
    // go through all buckets
    iter_through_buckets: for(int b_i = 1; b_i < CSnumHitBuckets; b_i++){
            #pragma HLS loop_tripcount min=13 max=13 // can adjust

            if(pingpong == 0){

                // get the nonzero bucket we are working on    
                bNum_B = CS_SeqBucketHitNums[b_i];
                numQPoints_B = 0;
                isBucketCached_B = false;
                corner_gather_qpoints(CSsize, bNum_B, numQPoints_B, CS_PointsSortList, CS_BucketsHitList,
                                queryPoints_B, originalPoints_B, CornerScan_Points, CornerScan_PointsTranslated, CSQPtsPerBucket, CSQPtsPerBucketInd);
                load_from_memory(isBucketCached_B, bucketCache_B, bNum_B, cornerTreeBuckets);

                knn_and_corner_opt(bucketCache_A, bNum_A, queryPoints_A, originalPoints_A, numQPoints_A, cornerLaserCloudOriArr, cornerCoeffSelArr, cornerArrIndex, CSSearchSpaceStats, CSSearchSpaceStatsInd);
                pingpong = 1;

            } else { // pingpong == 1

                // get the nonzero bucket we are working on    
                bNum_A = CS_SeqBucketHitNums[b_i];
                numQPoints_A = 0;
                isBucketCached_A = false;
                corner_gather_qpoints(CSsize, bNum_A, numQPoints_A, CS_PointsSortList, CS_BucketsHitList,
                                queryPoints_A, originalPoints_A, CornerScan_Points, CornerScan_PointsTranslated, CSQPtsPerBucket, CSQPtsPerBucketInd);
                load_from_memory(isBucketCached_A, bucketCache_A, bNum_A, cornerTreeBuckets);

                knn_and_corner_opt(bucketCache_B, bNum_B, queryPoints_B, originalPoints_B, numQPoints_B, cornerLaserCloudOriArr, cornerCoeffSelArr, cornerArrIndex, CSSearchSpaceStats, CSSearchSpaceStatsInd);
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
        knn_and_corner_opt(bucketCache_A, bNum_A, queryPoints_A, originalPoints_A, numQPoints_A, cornerLaserCloudOriArr, cornerCoeffSelArr, cornerArrIndex, CSSearchSpaceStats, CSSearchSpaceStatsInd);

    } else { // pingpong == 1

        knn_and_corner_opt(bucketCache_B, bNum_B, queryPoints_B, originalPoints_B, numQPoints_B, cornerLaserCloudOriArr, cornerCoeffSelArr, cornerArrIndex, CSSearchSpaceStats, CSSearchSpaceStatsInd);
    }

}
