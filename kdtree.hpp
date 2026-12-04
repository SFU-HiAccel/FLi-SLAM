#pragma once

// --- CONFIGURATION ---
// Uncomment the line below to enable statistical collection for Voxel Alignment
//#define ENABLE_VOXEL_STATS 
// ---------------------

#include <iostream>
#include <vector>
#include <queue>
#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <random>
#include <sstream>
#include <cassert>
#include <future>
#include <stack>

#ifdef ENABLE_VOXEL_STATS
#include <mutex> 
#include <fstream> 
#endif

#include "points.hpp"

static int random_seed = 20245;

static std::mt19937 gen(random_seed);
static std::uniform_real_distribution<float> distribution(-100.0, 100.0);


// for downsampling partitioning paramters, spatial node partitioning

// --- Hyperparameters ---
const int THREAD_SPAWN_THRESHOLD = 16384; // Point count to spawn new thread
const int MAX_PARTITIONS = 2048;            // Hard cap on divisions per level
const int MIN_PARTITIONS = 2;            // Minimum divisions if splitting
const int PARTITION_SCALE_FACTOR = 1;    // Used in: points.size() / (bucketSize * 3)
const int PARTITION_MULTIPLIER = 8;      // multiply total number of partitions


// -- hyperarameters for stack based partition
//  #define ENABLE_DEBUG_STATS // Uncomment to see detailed partition stats
// #define ENABLE_DEBUG_TIMING // Uncomment to see timing outputs
const int TARGET_BUCKET_SIZE = 4096;
const int THREAD_MIN_POINTS = 16384; 
const int NUM_WORKER_THREADS = 4;  
const int NUM_ACCUM_THREADS = 4;  
const int GET_BOUNDS_NUM_WORKER_THREADS = 4;  

// also see kdtree.hpp:879

static Point constructPoint(float x, float y, float z, bool rand=false){
    Point point(x, y, z, 0);
    if(rand){
        point.x = distribution(gen);
        point.y = distribution(gen);
        point.z = distribution(gen);
    }
    return point;
}

struct pointCompare{
    pointCompare(){}
    bool operator()(const std::pair<Point, float> & a, const std::pair<Point, float> & b){  
        return a.second < b.second;
    };
};


static void printPoint(Point point){
    std::cout << "( " << point.x << ", " << point.y << ", " << point.z << ")";
}

static void printPoint(PointCompressed point){
    std::cout << "( " << point.x << ", " << point.y << ", " << point.z << ")";
}

static std::string p2s(const Point& p) {
    std::stringstream ss;
    ss << "(" << p.x << ", " << p.y << ", " << p.z << ", " << p.intensity << ")";
    return ss.str();
}

static std::string p2s(const PointCompressed& p) {
    std::stringstream ss;
    ss << "(" << p.x << ", " << p.y << ", " << p.z << ", " << p.intensity << ")";
    return ss.str();
}

static std::string p2s(const PointXYZ& p) {
    std::stringstream ss;
    ss << "(" << p.x << ", " << p.y << ", " << p.z << ")";
    return ss.str();
}

// point to compressed
static inline PointCompressed p2c(const Point& a) {
    PointCompressed temp(a.x, a.y, a.z, a.intensity);
    return temp;
}


static void vec_point_to_compressed(const std::vector<Point>& InputScan, std::vector<PointCompressed>& OutputScan) {
    for(int i = 0; i < InputScan.size(); i++){
        OutputScan.push_back(p2c(InputScan[i]));
    }
}

#ifdef ENABLE_VOXEL_STATS

struct VoxelSplitStat {
    int total_points_in_node;
    int offset_found;
    int depth;
};

#endif

struct VoxelTask {
    std::vector<PointCompressed> points;
    Point minPt;
    Point maxPt;
    int depth;
};



class KDNode {
public:
    Point point;
    KDNode* left;
    KDNode* right;

    std::vector<Point>* bucket; 

    KDNode(Point p) : point(p), left(nullptr), right(nullptr), bucket(nullptr) {}
};

class SpatialNode {
public:
    // Bounding box for this node's space
    Point minPt;
    Point maxPt;

    std::vector<SpatialNode*> children; 
    std::vector<Point>* bucket; 

    SpatialNode() : bucket(nullptr) {
        float maxF = std::numeric_limits<float>::max();
        float minF = std::numeric_limits<float>::lowest();
        minPt = constructPoint(maxF, maxF, maxF);
        maxPt = constructPoint(minF, minF, minF);
    }

    SpatialNode(Point minP, Point maxP) : minPt(minP), maxPt(maxP), bucket(nullptr) {}
    
    ~SpatialNode() {
        if (bucket) delete bucket;
        for (auto child : children) {
            if(child) delete child;
        }
    }
};



class KDTree {
private:
    KDNode* root;

    SpatialNode* spatial_root;

    const int maxPointsPerNode;  // Threshold for using a bucket of points
    const int totalPoints;

    const bool allowDuplicates;

    const bool imbalancedTree;

    // for testing purposes
    std::vector<float> treeNodesArr;
    std::vector<PointCompressed> treeBucketsArr;

    std::vector<PointCompressed> final_buckets;
    

#ifdef ENABLE_VOXEL_STATS
    std::vector<VoxelSplitStat> split_stats;
    std::mutex stats_mutex;
#endif

    KDNode* buildTree(std::vector<Point>& points, int depth) {
        if (points.empty()) {
            return nullptr;
        }

	//const int debug = 1;

	//if(debug){
	//    std::cout << "Head Point size: " << points.size() << std::endl;	
	//}

        int axis = depth % 3; // Assuming 3D points (x, y, z)

        if (points.size() <= maxPointsPerNode) {
            // Use a vector of points when the number of points is less than the threshold
            KDNode* node = new KDNode(points[0]);
            node -> bucket = new std::vector<Point>(points);
            return node;
        }

        auto cmp = [axis](const Point& a, const Point& b) {
            if (axis == 0) return a.x < b.x;
            else if (axis == 1) return a.y < b.y;
            else return a.z < b.z;
        };

        int median = points.size() / 2;

        std::nth_element(points.begin(), points.begin() + median, points.end(), cmp);

        KDNode* node = new KDNode(points[median]);

        std::vector<Point> leftPoints(points.begin(), points.begin() + median);
        std::vector<Point> rightPoints(points.begin() + median, points.end());

	if((rightPoints.size() > leftPoints.size()) && allowDuplicates){
		// fix issue where it was possible that left points was less than bucket size
		// but right points was more than bucket size, causing imbalance etc
		leftPoints.push_back(points[median]);
	}

	//if(debug){
	//    std::cout << "Left Point size: " << leftPoints.size() << std::endl;	
	//    std::cout << "Right Point size: " << rightPoints.size() << std::endl;	
	//}


	// If the number of points is still large, parallelize left and right subtree construction
	if (points.size() > 8192) {  // Customize this threshold based on your system
	    // Use std::async to parallelize left and right subtree construction
	    auto leftFuture = std::async(std::launch::async, &KDTree::buildTree, this, std::ref(leftPoints), depth + 1);
	    auto rightFuture = std::async(std::launch::async, &KDTree::buildTree, this, std::ref(rightPoints), depth + 1);
	    // Wait for both tasks to finish and assign the results
	    node->left = leftFuture.get();
	    node->right = rightFuture.get();
	} else {
	    // If the number of points is small, perform the recursive calls synchronously
	    node->left = buildTree(leftPoints, depth + 1);
	    node->right = buildTree(rightPoints, depth + 1);
	}

        return node;
    }

    //Deprecated function

    /**
     * @brief Builds a KDTree by finding the median point and then splitting on its voxel boundary.
     *
     * This implementation follows this logic:
     * 1. Find the spatial median point using nth_element.
     * 2. Iteratively search outwards from the median using nth_element until a voxel boundary is found.
     * 3. Partition the points at that boundary.
     *
     * @param points The vector of points to build the tree from. This vector will be modified.
     * @param depth The current depth in the tree, used to determine the split axis.
     * @param leaf_x The size of the voxel grid cells along the X-axis.
     * @param leaf_y The size of the voxel grid cells along the Y-axis.
     * @param leaf_z The size of the voxel grid cells along the Z-axis.
     * @return KDNode* The root of the constructed sub-tree.
     */
    KDNode* buildTreeVoxelAligned(std::vector<Point>& points, int depth, float leaf_x, float leaf_y, float leaf_z) {
        if (points.empty()) {
            return nullptr;
        }

        // --- Termination Condition: Point count is below threshold ---
        if (points.size() <= maxPointsPerNode) {
            KDNode* node = new KDNode(points[0]);
            node->bucket = new std::vector<Point>(points);
            return node;
        }

        int axis = depth % 3;
        auto get_voxel_idx = [axis, leaf_x, leaf_y, leaf_z](const Point& p) {
            if (axis == 0) return static_cast<long>(std::floor(p.x / leaf_x));
            if (axis == 1) return static_cast<long>(std::floor(p.y / leaf_y));
            return static_cast<long>(std::floor(p.z / leaf_z));
        };

        // --- Voxel-based Splitting Logic (Iterative Search Method) ---
        auto cmp = [axis](const Point& a, const Point& b) {
            if (axis == 0) return a.x < b.x;
            if (axis == 1) return a.y < b.y;
            return a.z < b.z;
        };

        size_t median_idx = points.size() / 2;
        size_t split_idx = points.size(); // Use size() as a sentinel for "not found"

        // 1. Place the median point in its correct sorted position.
        std::nth_element(points.begin(), points.begin() + median_idx, points.end(), cmp);

        // 2. Iteratively search outwards from the median to find a voxel boundary.
        for (size_t offset = 1; offset <= median_idx; ++offset) {
            // Check boundary above the median: (n) vs (n+1)
            if (median_idx + offset < points.size()) {
                std::nth_element(points.begin() + median_idx, points.begin() + median_idx + offset, points.end(), cmp);
                if (get_voxel_idx(points[median_idx + offset - 1]) != get_voxel_idx(points[median_idx + offset])) {
                    split_idx = median_idx + offset;

#ifdef ENABLE_VOXEL_STATS
                    // --- RECORD STATS ---
                    {
                        std::lock_guard<std::mutex> lock(stats_mutex);
                        split_stats.push_back({(int)points.size(), (int)offset, depth});
                    }
                    // --------------------
#endif
                    break;
                }
            }

            // Check boundary below the median: (n-1) vs (n)
            if (median_idx >= offset) {
                 std::nth_element(points.begin(), points.begin() + median_idx - offset, points.begin() + median_idx, cmp);
                 if (get_voxel_idx(points[median_idx - offset]) != get_voxel_idx(points[median_idx - offset + 1])) {
                    split_idx = median_idx - offset + 1;

#ifdef ENABLE_VOXEL_STATS
                    // --- RECORD STATS ---
                    {
                        std::lock_guard<std::mutex> lock(stats_mutex);
                        split_stats.push_back({(int)points.size(), (int)offset, depth});
                    }
                    // --------------------
#endif
                    break;
                 }
            }
        }

        // If the loop finished and no split was found, all points are in the same voxel. Create a leaf.
        if (split_idx == points.size()) {
            KDNode* node = new KDNode(points[0]);
            node->bucket = new std::vector<Point>(points);
            return node;
        }

        // 3. A split point was found. The vector is now partitioned correctly around split_idx.
        KDNode* node = new KDNode(points[split_idx - 1]); // Use point before split as node's reference
        std::vector<Point> leftPoints(points.begin(), points.begin() + split_idx);
        std::vector<Point> rightPoints(points.begin() + split_idx, points.end());

        // --- Recursive Tree Construction ---
        if (points.size() > 8192) {
            auto leftFuture = std::async(std::launch::async, &KDTree::buildTreeVoxelAligned, this, std::ref(leftPoints), depth + 1, leaf_x, leaf_y, leaf_z);
            auto rightFuture = std::async(std::launch::async, &KDTree::buildTreeVoxelAligned, this, std::ref(rightPoints), depth + 1, leaf_x, leaf_y, leaf_z);
            node->left = leftFuture.get();
            node->right = rightFuture.get();
        } else {
            node->left = buildTreeVoxelAligned(leftPoints, depth + 1, leaf_x, leaf_y, leaf_z);
            node->right = buildTreeVoxelAligned(rightPoints, depth + 1, leaf_x, leaf_y, leaf_z);
        }

        return node;
    }

    //Deprecated function

    KDNode* buildTreeVoxelAligned_V2(std::vector<Point>& points, int depth, float leaf_x, float leaf_y, float leaf_z) {
        if (points.empty()) return nullptr;

        // --- Termination Condition ---
        if (points.size() <= maxPointsPerNode) {
            KDNode* node = new KDNode(points[0]);
            node->bucket = new std::vector<Point>(points);
            return node;
        }

        int axis = depth % 3;
        auto get_voxel_idx = [axis, leaf_x, leaf_y, leaf_z](const Point& p) {
            if (axis == 0) return static_cast<long>(std::floor(p.x / leaf_x));
            if (axis == 1) return static_cast<long>(std::floor(p.y / leaf_y));
            return static_cast<long>(std::floor(p.z / leaf_z));
        };

        auto cmp = [axis](const Point& a, const Point& b) {
            if (axis == 0) return a.x < b.x;
            if (axis == 1) return a.y < b.y;
            return a.z < b.z;
        };

        size_t median_idx = points.size() / 2;
        size_t split_idx = points.size(); // Sentinel

        // 1. Place Median (Partitions array: Left < Median < Right)
        std::nth_element(points.begin(), points.begin() + median_idx, points.end(), cmp);

        // 2. Optimized Windowed Search (Donut Strategy)
        // We expand a window outwards but only sort/check the NEW patch, not the inner sorted core.
        size_t window_size = std::max((size_t)32, points.size() / 128); 
        size_t current_offset = 0;

        while (split_idx == points.size() && current_offset < median_idx) {
            size_t prev_offset = current_offset;
            current_offset += window_size;

            // --- Right Side Patch Expansion ---
            // Process range: (median + prev, median + curr]
            if (median_idx + prev_offset + 1 < points.size()) {
                size_t right_limit = std::min(points.size(), median_idx + current_offset + 1);
                
                // A. Partition: bring the smallest available elements of the Right side into this patch
                // Note: We start nth_element AFTER the previously sorted block to preserve it.
                if (median_idx + current_offset < points.size()) {
                    std::nth_element(points.begin() + median_idx + prev_offset + 1, 
                                     points.begin() + median_idx + current_offset, 
                                     points.end(), cmp);
                }

                // B. Sort: only the new patch
                std::sort(points.begin() + median_idx + prev_offset + 1, 
                          points.begin() + right_limit, cmp);

                // C. Scan: check splits in the new patch
                for (size_t i = median_idx + prev_offset + 1; i < right_limit; ++i) {
                    if (get_voxel_idx(points[i - 1]) != get_voxel_idx(points[i])) {
                        split_idx = i;
                        #ifdef ENABLE_VOXEL_STATS
                        { std::lock_guard<std::mutex> lock(stats_mutex); split_stats.push_back({(int)points.size(), (int)(i - median_idx), depth}); }
                        #endif
                        break;
                    }
                }
            }

            if (split_idx != points.size()) break;

            // --- Left Side Patch Expansion ---
            // Process range: [median - curr, median - prev)
            // We want the largest available elements of the Left side (closest to median)
            if (median_idx > prev_offset) {
                size_t left_limit = (median_idx >= current_offset) ? (median_idx - current_offset) : 0;
                
                // A. Partition: Pivot at left_limit. 
                // Elements > pivot move to the right (into our patch: left_limit to median-prev).
                // We scan [0, median-prev) because median-prev is the boundary of the sorted core.
                if (median_idx >= current_offset) {
                    std::nth_element(points.begin(), 
                                     points.begin() + left_limit, 
                                     points.begin() + median_idx - prev_offset, cmp);
                }

                // B. Sort: only the new patch
                std::sort(points.begin() + left_limit, 
                          points.begin() + median_idx - prev_offset, cmp);

                // C. Scan: check splits in the new patch (moving outwards from median)
                for (size_t offset = prev_offset + 1; offset <= current_offset; ++offset) {
                    if (median_idx < offset) break;
                    size_t i = median_idx - offset; // Index in array
                    if (get_voxel_idx(points[i]) != get_voxel_idx(points[i + 1])) {
                        split_idx = i + 1;
                        #ifdef ENABLE_VOXEL_STATS
                        { std::lock_guard<std::mutex> lock(stats_mutex); split_stats.push_back({(int)points.size(), (int)offset, depth}); }
                        #endif
                        break;
                    }
                }
            }
        }

        // Fallback: create leaf if no split found
        if (split_idx == points.size()) {
            KDNode* node = new KDNode(points[0]);
            node->bucket = new std::vector<Point>(points);
            return node;
        }

        // 3. Recursive Construction
        KDNode* node = new KDNode(points[split_idx - 1]); 
        std::vector<Point> leftPoints(points.begin(), points.begin() + split_idx);
        std::vector<Point> rightPoints(points.begin() + split_idx, points.end());

        if (points.size() > 8192) {
            auto leftFuture = std::async(std::launch::async, &KDTree::buildTreeVoxelAligned, this, std::ref(leftPoints), depth + 1, leaf_x, leaf_y, leaf_z);
            auto rightFuture = std::async(std::launch::async, &KDTree::buildTreeVoxelAligned, this, std::ref(rightPoints), depth + 1, leaf_x, leaf_y, leaf_z);
            node->left = leftFuture.get();
            node->right = rightFuture.get();
        } else {
            node->left = buildTreeVoxelAligned(leftPoints, depth + 1, leaf_x, leaf_y, leaf_z);
            node->right = buildTreeVoxelAligned(rightPoints, depth + 1, leaf_x, leaf_y, leaf_z);
        }

        return node;
    }

    // Helper to calculate global bounding box
    void calculateBoundingBox(const std::vector<Point>& points, Point& minPt, Point& maxPt) {
        float maxF = std::numeric_limits<float>::max();
        float minF = std::numeric_limits<float>::lowest();
        minPt = constructPoint(maxF, maxF, maxF);
        maxPt = constructPoint(minF, minF, minF);

        for (const auto& p : points) {
            if (p.x < minPt.x) minPt.x = p.x;
            if (p.y < minPt.y) minPt.y = p.y;
            if (p.z < minPt.z) minPt.z = p.z;

            if (p.x > maxPt.x) maxPt.x = p.x;
            if (p.y > maxPt.y) maxPt.y = p.y;
            if (p.z > maxPt.z) maxPt.z = p.z;
        }
    }

    //Deprecated function

    // Box/Spatial Split Method (Octree-like logic)
    KDNode* buildTreeBoxed(std::vector<Point>& points, int depth, Point minPt, Point maxPt, float leaf_x, float leaf_y, float leaf_z) {
        if (points.empty()) return nullptr;

        // Leaf Condition: Bucket size reached
        if (points.size() <= maxPointsPerNode) {
            KDNode* node = new KDNode(points[0]); 
            node->bucket = new std::vector<Point>(points);
            return node;
        }

        int axis = depth % 3;
        float minVal = (axis == 0) ? minPt.x : (axis == 1) ? minPt.y : minPt.z;
        float maxVal = (axis == 0) ? maxPt.x : (axis == 1) ? maxPt.y : maxPt.z;
        float leafSize = (axis == 0) ? leaf_x : (axis == 1) ? leaf_y : leaf_z;

        // Calculate Geometric Center
        float midVal = (minVal + maxVal) / 2.0f;
        
        // Voxel Alignment: Snap split to nearest leaf size multiple
        float splitVal = std::round(midVal / leafSize) * leafSize;

        // Fallback: If snapping pushes split outside/to-edge of bounds, revert to pure midpoint
        if (splitVal <= minVal + 0.001f || splitVal >= maxVal - 0.001f) {
            splitVal = midVal;
        }

        // Partition Points (O(N) - Linear Pass, No Sorting)
        auto predicate = [axis, splitVal](const Point& p) {
            float val = (axis == 0) ? p.x : (axis == 1) ? p.y : p.z;
            return val < splitVal;
        };
        
        // std::partition reorders elements: [True Predicate] ... [False Predicate]
        auto splitIt = std::partition(points.begin(), points.end(), predicate);

        // Create Node with Dummy Point containing the split value (for gather_nodes)
        Point nodePoint = constructPoint(0,0,0);
        if (axis == 0) nodePoint.x = splitVal;
        else if (axis == 1) nodePoint.y = splitVal;
        else nodePoint.z = splitVal;

        KDNode* node = new KDNode(nodePoint);

        // Create child vectors
        std::vector<Point> leftPoints(points.begin(), splitIt);
        std::vector<Point> rightPoints(splitIt, points.end());

        // Calculate new bounding boxes for children
        Point leftMax = maxPt;
        if (axis == 0) leftMax.x = splitVal; else if (axis == 1) leftMax.y = splitVal; else leftMax.z = splitVal;

        Point rightMin = minPt;
        if (axis == 0) rightMin.x = splitVal; else if (axis == 1) rightMin.y = splitVal; else rightMin.z = splitVal;

        // Recursive Construction (Multithreaded)
        if (points.size() > 8192) {
            auto leftFuture = std::async(std::launch::async, &KDTree::buildTreeBoxed, this, std::ref(leftPoints), depth + 1, minPt, leftMax, leaf_x, leaf_y, leaf_z);
            auto rightFuture = std::async(std::launch::async, &KDTree::buildTreeBoxed, this, std::ref(rightPoints), depth + 1, rightMin, maxPt, leaf_x, leaf_y, leaf_z);
            node->left = leftFuture.get();
            node->right = rightFuture.get();
        } else {
            node->left = buildTreeBoxed(leftPoints, depth + 1, minPt, leftMax, leaf_x, leaf_y, leaf_z);
            node->right = buildTreeBoxed(rightPoints, depth + 1, rightMin, maxPt, leaf_x, leaf_y, leaf_z);
        }

        return node;
    }

    //Deprecated function

    SpatialNode* buildTreeSpatial(std::vector<Point> points, int depth, Point minPt, Point maxPt, float leaf_x, float leaf_y, float leaf_z) {
        if (points.empty()) return nullptr;

        // 1. Leaf Condition
        if (points.size() <= maxPointsPerNode) {
            SpatialNode* node = new SpatialNode(minPt, maxPt);
            node->bucket = new std::vector<Point>(points);
            return node;
        }

        // 2. Determine Longest Axis based on passed bounding box
        float lenX = maxPt.x - minPt.x;
        float lenY = maxPt.y - minPt.y;
        float lenZ = maxPt.z - minPt.z;

        int axis = 0;
        float maxLen = lenX;
        float leafSize = leaf_x;
        float axisMin = minPt.x;

        if (lenY > maxLen) { axis = 1; maxLen = lenY; leafSize = leaf_y; axisMin = minPt.y; }
        if (lenZ > maxLen) { axis = 2; maxLen = lenZ; leafSize = leaf_z; axisMin = minPt.z; }

        // 3. Calculate Partitions
        // Formula: points / (4096 * 3)
        int target_partitions = points.size() / (maxPointsPerNode * PARTITION_SCALE_FACTOR); 

        target_partitions *= PARTITION_MULTIPLIER;
        
        if (target_partitions < MIN_PARTITIONS) target_partitions = MIN_PARTITIONS;
        if (target_partitions > MAX_PARTITIONS) target_partitions = MAX_PARTITIONS;

        // Calculate Voxel-Aligned Step
        float rawStep = maxLen / target_partitions;
        float step = std::ceil(rawStep / leafSize) * leafSize;
        if (step < leafSize) step = leafSize; // Enforce minimum step

        // Recalculate actual bins
        int num_bins = std::ceil(maxLen / step);
        if (num_bins < 2) { 
            // Force split if geometry is tight but density is high
            step = maxLen / 2.0f;
            num_bins = 2;
        }

        // 4. Bin Points (O(N))
        std::vector<std::vector<Point>> bins(num_bins); // can I reserve space in the bins beforehand?
        // for (const auto& p : points) {
        //     float val = (axis == 0) ? p.x : (axis == 1) ? p.y : p.z; // could this be optimized further, i.e. remove the if statements
        //     int idx = (val - axisMin) / step;
        //     if (idx < 0) idx = 0;
        //     if (idx >= num_bins) idx = num_bins - 1;
        //     bins[idx].push_back(p);
        // }

        // these two optimizations don't seem to make a difference ..



        // Optimization 1: Reserve memory to prevent frequent reallocations
        // Heuristic: Assume roughly uniform distribution + 20% safety buffer
        size_t estimated_points_per_bin = (points.size() / num_bins) * 1.2;
        for(auto& bin : bins) {
            bin.reserve(estimated_points_per_bin);
        }

        // Optimization 2: Use Pointer to Member to remove axis branching inside loop
        float Point::*axisPtr = nullptr;
        if (axis == 0) axisPtr = &Point::x;
        else if (axis == 1) axisPtr = &Point::y;
        else axisPtr = &Point::z;

        for (const auto& p : points) {
            // p.*axisPtr accesses x, y, or z directly without if/else
            int idx = (p.*axisPtr - axisMin) / step;

            // Clamp index to valid range
            if (idx < 0) idx = 0;
            else if (idx >= num_bins) idx = num_bins - 1;

            bins[idx].push_back(p);
        }




        // 5. Create Node and Children
        SpatialNode* node = new SpatialNode(minPt, maxPt);
        
        std::vector<std::future<SpatialNode*>> futures;
        std::vector<SpatialNode*> sequential_nodes;

        for (int i = 0; i < num_bins; ++i) {
            if (bins[i].empty()) continue;

            // Calculate child bounding box (Geometric split)
            Point childMin = minPt;
            Point childMax = maxPt;

            float splitStart = axisMin + (i * step);
            float splitEnd = axisMin + ((i + 1) * step);
            
            if (axis == 0) { childMin.x = splitStart; childMax.x = splitEnd; }
            else if (axis == 1) { childMin.y = splitStart; childMax.y = splitEnd; }
            else { childMin.z = splitStart; childMax.z = splitEnd; }

            // Clamp max to parent max to avoid drifting out of bounds
            if (axis == 0 && childMax.x > maxPt.x) childMax.x = maxPt.x;
            if (axis == 1 && childMax.y > maxPt.y) childMax.y = maxPt.y;
            if (axis == 2 && childMax.z > maxPt.z) childMax.z = maxPt.z;

            // Spawn thread or run sequentially
            if (bins[i].size() > THREAD_SPAWN_THRESHOLD) {
                futures.push_back(std::async(std::launch::async, &KDTree::buildTreeSpatial, this, std::move(bins[i]), depth + 1, childMin, childMax, leaf_x, leaf_y, leaf_z));
            } else {
                SpatialNode* child = buildTreeSpatial(bins[i], depth + 1, childMin, childMax, leaf_x, leaf_y, leaf_z);
                if (child) sequential_nodes.push_back(child);
            }
        }

        // Collect async results
        for (auto& f : futures) {
            SpatialNode* child = f.get();
            if (child) node->children.push_back(child);
        }
        for (auto* child : sequential_nodes) {
            node->children.push_back(child);
        }

        return node;
    }

        // Optimized: Convert Points AND Get Global Bounds in one pass
    void convertAndGetBoundsParallel(const std::vector<Point>& input, 
                                     std::vector<PointCompressed>& output, 
                                     Point& globalMin, Point& globalMax) {
        int count = input.size();
        int chunk_size = (count + GET_BOUNDS_NUM_WORKER_THREADS - 1) / GET_BOUNDS_NUM_WORKER_THREADS;
        std::vector<std::future<std::pair<Point, Point>>> futures;

        for (int i = 0; i < GET_BOUNDS_NUM_WORKER_THREADS; ++i) {
            int start = i * chunk_size;
            int end = std::min(start + chunk_size, count);
            if (start >= end) break;

            futures.push_back(std::async(std::launch::async, [&input, &output, start, end](){
                float maxF = std::numeric_limits<float>::max();
                float minF = std::numeric_limits<float>::lowest();
                Point localMin = constructPoint(maxF, maxF, maxF);
                Point localMax = constructPoint(minF, minF, minF);

                for (int j = start; j < end; ++j) {
                    PointCompressed pc = p2c(input[j]);
                    output[j] = pc;

                    if (pc.x < localMin.x) localMin.x = pc.x;
                    if (pc.y < localMin.y) localMin.y = pc.y;
                    if (pc.z < localMin.z) localMin.z = pc.z;
                    if (pc.x > localMax.x) localMax.x = pc.x;
                    if (pc.y > localMax.y) localMax.y = pc.y;
                    if (pc.z > localMax.z) localMax.z = pc.z;
                }
                return std::make_pair(localMin, localMax);
            }));
        }

        float maxF = std::numeric_limits<float>::max();
        float minF = std::numeric_limits<float>::lowest();
        globalMin = constructPoint(maxF, maxF, maxF);
        globalMax = constructPoint(minF, minF, minF);

        for(auto& f : futures) {
            std::pair<Point, Point> bounds = f.get();
            Point lMin = bounds.first;
            Point lMax = bounds.second;
            
            if (lMin.x < globalMin.x) globalMin.x = lMin.x;
            if (lMin.y < globalMin.y) globalMin.y = lMin.y;
            if (lMin.z < globalMin.z) globalMin.z = lMin.z;
            
            if (lMax.x > globalMax.x) globalMax.x = lMax.x;
            if (lMax.y > globalMax.y) globalMax.y = lMax.y;
            if (lMax.z > globalMax.z) globalMax.z = lMax.z;
        }
    }

    void parallelBinning(const std::vector<PointCompressed>& points, 
                         std::vector<std::vector<PointCompressed>>& global_bins,
                         Point minPt, float invStepX, float invStepY, float invStepZ, 
                         int nx, int ny, int nz) {

        #ifdef ENABLE_DEBUG_TIMING
        auto start_count_pass = std::chrono::high_resolution_clock::now();
        #endif
        
        int num_bins = nx * ny * nz;
        int chunk_size = (points.size() + NUM_WORKER_THREADS - 1) / NUM_WORKER_THREADS;

        // --- OPTIMIZATION: Index Cache ---
        // Store calculated bin indices here to avoid repeating math in the second pass.
        std::vector<int> cached_indices(points.size());

        // --- Step 1: Count Pass (Parallel) ---
        std::vector<std::future<std::vector<int>>> count_futures;

        for (int t = 0; t < NUM_WORKER_THREADS; ++t) {
            int start = t * chunk_size;
            int end = std::min(start + chunk_size, (int)points.size());
            
            // Capture cached_indices by reference
            count_futures.push_back(std::async(std::launch::async, 
                [&points, &cached_indices, start, end, minPt, invStepX, invStepY, invStepZ, nx, ny, nz, num_bins]() {
                    std::vector<int> local_counts(num_bins, 0);
                    if (start >= end) return local_counts;

                    for (int i = start; i < end; ++i) {
                        const auto& p = points[i];
                        
                        // Expensive Math performed ONLY ONCE here
                        int ix = (p.x - minPt.x) * invStepX;
                        int iy = (p.y - minPt.y) * invStepY;
                        int iz = (p.z - minPt.z) * invStepZ;

                        if (ix >= nx) ix = nx - 1; if (ix < 0) ix = 0;
                        if (iy >= ny) iy = ny - 1; if (iy < 0) iy = 0;
                        if (iz >= nz) iz = nz - 1; if (iz < 0) iz = 0;

                        int idx = (iz * ny * nx) + (iy * nx) + ix;
                        
                        // Store result for Step 3
                        cached_indices[i] = idx;
                        local_counts[idx]++;
                    }
                    return local_counts;
                }
            ));
        }

        // Collect histograms
        std::vector<std::vector<int>> thread_histograms;
        for(auto& f : count_futures) thread_histograms.push_back(f.get());

        #ifdef ENABLE_DEBUG_TIMING
        auto end_count_pass = std::chrono::high_resolution_clock::now();
        double elapsed_build = std::chrono::duration_cast<std::chrono::microseconds>(end_count_pass - start_count_pass).count();
        std::cout << ">> Parallel Binning Count Pass Time:  " << elapsed_build / 1000.0 << " ms" << std::endl;
        #endif

        #ifdef ENABLE_DEBUG_TIMING
        auto start_prefix_sum = std::chrono::high_resolution_clock::now();
        #endif

        // --- Step 2: Allocation & Prefix Sum (Optimized: Thread-First Traversal) ---
    
        // 1. Initialize offsets structure
        std::vector<std::vector<int>> thread_offsets(NUM_WORKER_THREADS, std::vector<int>(num_bins, 0));
        
        // 2. Create a "running total" tracker for every bin.
        // This replaces 'total_count' from the inner loop.
        // bin_accumulators[b] will store how many points are currently assigned to bin 'b' 
        // across the threads we have processed so far.
        std::vector<int> bin_accumulators(num_bins, 0);

        // 3. Loop T then B (Cache Friendly!)
        // We process Thread 0 completely, then Thread 1, etc.
        for (int t = 0; t < NUM_WORKER_THREADS; ++t) {
            
            // Optimization: Cache pointers to avoid vector lookups inside the inner loop
            const auto& my_counts = thread_histograms[t];
            auto& my_offsets = thread_offsets[t]; 

            if (my_counts.empty()) continue;

            for (int b = 0; b < num_bins; ++b) {
                int count = my_counts[b];
                
                if (count > 0) {
                    // The offset for *this* thread is the current height of the bin
                    my_offsets[b] = bin_accumulators[b];
                    
                    // Increase the accumulator so the *next* thread knows where to start
                    bin_accumulators[b] += count;
                }
            }
        }


        // 4. Resize Global Bins (Allocation)
        // Now that we have iterated all threads, 'bin_accumulators[b]' holds the grand total.
        for (int b = 0; b < num_bins; ++b) {
            // Only resize if necessary (avoid memory allocation overhead)
            if (global_bins[b].size() != bin_accumulators[b]) {
                global_bins[b].resize(bin_accumulators[b]);
            }
        }
        // // --- Step 2: Allocation & Prefix Sum (Serial) ---
        // std::vector<std::vector<int>> thread_offsets(NUM_WORKER_THREADS, std::vector<int>(num_bins, 0));
        
        // for (int b = 0; b < num_bins; ++b) {
        //     int total_count = 0;
        //     for (int t = 0; t < NUM_WORKER_THREADS; ++t) {
        //         if (thread_histograms[t].empty()) continue;
        //         thread_offsets[t][b] = total_count; 
        //         total_count += thread_histograms[t][b];
        //     }
        //     if (global_bins[b].size() != total_count) global_bins[b].resize(total_count);
        // }

        #ifdef ENABLE_DEBUG_TIMING
        auto end_prefix_sum = std::chrono::high_resolution_clock::now();
        double elapsed_prefix_sum = std::chrono::duration_cast<std::chrono::microseconds>(end_prefix_sum - start_prefix_sum).count();
        std::cout << ">> Parallel Binning Prefix Sum Time:  " << elapsed_prefix_sum / 1000.0 << " ms" << std::endl;
        #endif

        #ifdef ENABLE_DEBUG_TIMING
        auto start_placement_pass = std::chrono::high_resolution_clock::now();
        #endif

        // --- Step 3: Placement Pass (Parallel) ---
        std::vector<std::future<void>> place_futures;

        for (int t = 0; t < NUM_WORKER_THREADS; ++t) {
            int start = t * chunk_size;
            int end = std::min(start + chunk_size, (int)points.size());
            
            std::vector<int> offsets = std::move(thread_offsets[t]); 

            // Capture cached_indices. 
            // Note: We no longer need minPt, steps, or grid dimensions here!
            place_futures.push_back(std::async(std::launch::async, 
                [&points, &global_bins, &cached_indices, offsets, start, end]() mutable {
                    if (start >= end) return;

                    for (int i = start; i < end; ++i) {
                        // Retrieve pre-calculated index (Fast integer read)
                        int idx = cached_indices[i];
                        
                        // Direct write using pre-calculated index and offset
                        global_bins[idx][offsets[idx]++] = points[i];
                    }
                }
            ));
        }

        for(auto& f : place_futures) f.get();

        #ifdef ENABLE_DEBUG_TIMING
        auto end_placement_pass = std::chrono::high_resolution_clock::now();
        double elapsed_placement_pass = std::chrono::duration_cast<std::chrono::microseconds>(end_placement_pass - start_placement_pass).count();
        std::cout << ">> Parallel Binning Placement Pass Time:  " << elapsed_placement_pass / 1000.0 << " ms" << std::endl;
        #endif
    }

    void buildTreeStackBased(std::vector<Point>& input_points, int bucketSize = TARGET_BUCKET_SIZE,
           float leaf_x = 0.2f, float leaf_y = 0.2f, float leaf_z = 0.2f) {

        if (input_points.empty()) return;

        // 1. Convert to PointCompressed AND Get Global Bounds (One Pass, Parallel)

        // preallocate memory
        final_buckets.reserve(input_points.size() * 1.2);

        #ifdef ENABLE_DEBUG_TIMING
        auto start_bounds_calc = std::chrono::high_resolution_clock::now();
        #endif

        std::vector<PointCompressed> all_points(input_points.size());
        Point minPt, maxPt;
        convertAndGetBoundsParallel(input_points, all_points, minPt, maxPt);

        #ifdef ENABLE_DEBUG_TIMING
        auto end_bounds_calc = std::chrono::high_resolution_clock::now();
        double elapsed_build = std::chrono::duration_cast<std::chrono::microseconds>(end_bounds_calc - start_bounds_calc).count();
        std::cout << ">> Convert and Bounds Time:  " << elapsed_build / 1000.0 << " ms" << std::endl;
        #endif

        // function to ensure min values are voxel grid aligned
        //auto getAlignedFloat = [](float input, float leaf) {
        //        float aligned = std::ceil(input / leaf) * leaf;
        //        if (aligned < leaf) aligned = leaf;
        //        return aligned;
        //};

        //minPt.x = getAlignedFloat(minPt.x, leaf_x);
        //minPt.y = getAlignedFloat(minPt.y, leaf_y);
        //minPt.z = getAlignedFloat(minPt.z, leaf_z);

        //maxPt.x = getAlignedFloat(maxPt.x, leaf_x);
        //maxPt.y = getAlignedFloat(maxPt.y, leaf_y);
        //maxPt.z = getAlignedFloat(maxPt.z, leaf_z);

        auto getAlignedMin = [](float input, float leaf) {
                return std::floor(input / leaf) * leaf;
        };
        auto getAlignedMax = [](float input, float leaf) {
                return std::ceil(input / leaf) * leaf;
        };

        minPt.x = getAlignedMin(minPt.x, leaf_x);
        minPt.y = getAlignedMin(minPt.y, leaf_y);
        minPt.z = getAlignedMin(minPt.z, leaf_z);

        maxPt.x = getAlignedMax(maxPt.x, leaf_x);
        maxPt.y = getAlignedMax(maxPt.y, leaf_y);
        maxPt.z = getAlignedMax(maxPt.z, leaf_z);

        // 2. Stack-based Iterative Build
        std::stack<VoxelTask> stack;
        stack.push({std::move(all_points), minPt, maxPt, 0});

        std::vector<std::vector<PointCompressed>> bins; 

        std::vector<PointCompressed> accumulator;
        accumulator.reserve(bucketSize);

        std::vector<PointCompressed> main_accumulator;
        main_accumulator.reserve(bucketSize);

        while (!stack.empty()) {


            VoxelTask task = std::move(stack.top());
            stack.pop();

            //std::cout << "KDTree Stack Size: " << task.points.size() << std::endl;
            //std::cout << "KDTree Stack Details: (min point) " << task.minPt.x << " " << task.minPt.y << " " << task.minPt.z << std::endl;
            //std::cout << "KDTree Stack Details: (max point) " << task.maxPt.x << " " << task.maxPt.y << " " << task.maxPt.z << std::endl;

            if (task.points.empty()) continue;

            // --- LEAF CONDITION ---
            if (task.points.size() <= bucketSize) {
                float maxF = 99999999.0f; // Hardware ignore value
                PointCompressed padding(maxF, maxF, maxF, maxF);
                
                final_buckets.insert(final_buckets.end(), task.points.begin(), task.points.end());
                
                size_t pad_count = bucketSize - task.points.size();
                // for (size_t i = 0; i < pad_count; ++i) {
                //     final_buckets.push_back(padding);
                // }
                final_buckets.insert(final_buckets.end(), pad_count, padding);
                continue;
            }

            // --- PARTITIONING LOGIC (Voxel Aligned) ---
            
            // 1. Calculate Aligned Grid
            float rangeX = task.maxPt.x - task.minPt.x;
            float rangeY = task.maxPt.y - task.minPt.y;
            float rangeZ = task.maxPt.z - task.minPt.z;

            // Heuristic: aim for roughly bucketSize points per cell
            float ratio = (float)task.points.size() / bucketSize;
            //int ideal_parts = std::ceil(std::pow(ratio, 1.0/3.0));
            // Best Parameters: X=/0.5, Y=/16.0, Z=/6.0
            int ideal_parts_x = ratio / 0.5; 
            int ideal_parts_y = ratio / 16.0; 
            int ideal_parts_z = ratio / 6.0; 

            if (ideal_parts_x < 2) ideal_parts_x = 2; 
            if (ideal_parts_y < 2) ideal_parts_y = 2; 
            if (ideal_parts_z < 2) ideal_parts_z = 1; 

            // Function to snap step size to nearest leaf multiple
            auto getAlignedStep = [](float range, int parts, float leaf) {
                float raw = range / parts;
                float aligned = std::ceil(raw / leaf) * leaf;
                if (aligned < leaf) aligned = leaf;
                return aligned;
            };

            float stepX = getAlignedStep(rangeX, ideal_parts_x, leaf_x);
            float stepY = getAlignedStep(rangeY, ideal_parts_y, leaf_y);
            float stepZ = getAlignedStep(rangeZ, ideal_parts_z, leaf_z);

            float invStepX = 1.0f / stepX;  
            float invStepY = 1.0f / stepY;  
            float invStepZ = 1.0f / stepZ;  

            int nx = std::ceil(rangeX * invStepX);
            int ny = std::ceil(rangeY * invStepY);
            int nz = std::ceil(rangeZ * invStepZ);

            // Safety clamp
            if (nx < 1) nx = 1; if (ny < 1) ny = 1; if (nz < 1) nz = 1;

            // If the grid is 1x1x1, we cannot split further spatially.
            // If the points > bucketSize, this would be an infinite loop.
            if (nx == 1 && ny == 1 && nz == 1) {
                
                std::cerr << "\033[1;31mError: Infinite loop detected! Voxel cannot split further but contains " 
                          << task.points.size() << " points (Limit: " << bucketSize << "). Splitting manually.\033[0m" << std::endl;

                // Force split: Chop the vector into chunks of bucketSize
                float maxF = 99999999.0f;
                PointCompressed padding(maxF, maxF, maxF, maxF);

                size_t offset = 0;
                while (offset < task.points.size()) {
                    size_t remaining = task.points.size() - offset;
                    size_t chunk = std::min((size_t)bucketSize, remaining);

                    // Insert real points
                    final_buckets.insert(final_buckets.end(), 
                                         task.points.begin() + offset, 
                                         task.points.begin() + offset + chunk);

                    // Insert padding if needed (for the last chunk)
                    if (chunk < bucketSize) {
                        final_buckets.insert(final_buckets.end(), bucketSize - chunk, padding);
                    }

                    offset += chunk;
                }
                
                // Done with this task, do not perform binning
                continue; 
            }

            // 2. Binning (Multithreaded)
            // std::vector<std::vector<PointCompressed>> bins(nx * ny * nz);
            int needed_bins = nx * ny * nz;
            if (bins.size() < needed_bins) {
                bins.resize(needed_bins);
            }

            for(int i = 0; i < needed_bins; ++i) {
                bins[i].clear(); // This keeps capacity!
            }

            if (task.points.size() > THREAD_MIN_POINTS) {

                #ifdef ENABLE_DEBUG_TIMING
                auto start_binning_calc = std::chrono::high_resolution_clock::now();
                #endif

                parallelBinning(task.points, bins, task.minPt, invStepX, invStepY, invStepZ, nx, ny, nz);

                #ifdef ENABLE_DEBUG_TIMING
                auto end_binning_calc = std::chrono::high_resolution_clock::now();
                double elapsed_build = std::chrono::duration_cast<std::chrono::microseconds>(end_binning_calc - start_binning_calc).count();
                std::cout << ">> Parallel Binning Time:  " << elapsed_build / 1000.0 << " ms" << " for num points: " << task.points.size() << std::endl;
                #endif

            } else {

                #ifdef ENABLE_DEBUG_TIMING
                auto start_binning_calc = std::chrono::high_resolution_clock::now();
                #endif

                for (const auto& p : task.points) {
                    int ix = (p.x - task.minPt.x) * invStepX;
                    int iy = (p.y - task.minPt.y) * invStepY;
                    int iz = (p.z - task.minPt.z) * invStepZ;

                    if (ix >= nx) ix = nx - 1; if (ix < 0) ix = 0;
                    if (iy >= ny) iy = ny - 1; if (iy < 0) iy = 0;
                    if (iz >= nz) iz = nz - 1; if (iz < 0) iz = 0;

                    int idx = (iz * ny * nx) + (iy * nx) + ix;
                    bins[idx].push_back(p);
                }

                #ifdef ENABLE_DEBUG_TIMING
                auto end_binning_calc = std::chrono::high_resolution_clock::now();
                double elapsed_build = std::chrono::duration_cast<std::chrono::microseconds>(end_binning_calc - start_binning_calc).count();
                std::cout << ">> Sequential Binning Time:  " << elapsed_build / 1000.0 << " ms" << " for num points: " << task.points.size() << std::endl;
                #endif

            }

            // 3. Stats Logging
            #ifdef ENABLE_DEBUG_STATS
            std::cout << "--- Partition Depth " << task.depth << " ---" << std::endl;
            std::cout << "Input Points: " << task.points.size() << std::endl;
            std::cout << "Grid: " << nx << "x" << ny << "x" << nz << std::endl;
            
            for (int z = 0; z < nz; ++z) {
                for (int y = 0; y < ny; ++y) {
                    for (int x = 0; x < nx; ++x) {
                        int idx = (z * ny * nx) + (y * nx) + x;
                        if (!bins[idx].empty()) {
                             Point bMin = constructPoint(task.minPt.x + x*stepX, task.minPt.y + y*stepY, task.minPt.z + z*stepZ);
                             Point bMax = constructPoint(task.minPt.x + (x+1)*stepX, task.minPt.y + (y+1)*stepY, task.minPt.z + (z+1)*stepZ);
                             
                             std::cout << "  Bin[" << x << "," << y << "," << z << "] "
                                       << "Count: " << bins[idx].size() << " "
                                       << "Bounds: (" << bMin.x << "," << bMin.y << "," << bMin.z << ") -> "
                                       << "(" << bMax.x << "," << bMax.y << "," << bMax.z << ")" << std::endl;
                        }
                    }
                }
            }
            #endif

            // // 4. Push Children
            // for (int z = 0; z < nz; ++z) {
            //     for (int y = 0; y < ny; ++y) {
            //         for (int x = 0; x < nx; ++x) {
            //             int idx = (z * ny * nx) + (y * nx) + x;
            //             if (bins[idx].empty()) continue;

            //             Point subMin = constructPoint(task.minPt.x + x*stepX, task.minPt.y + y*stepY, task.minPt.z + z*stepZ);
            //             Point subMax = constructPoint(task.minPt.x + (x+1)*stepX, task.minPt.y + (y+1)*stepY, task.minPt.z + (z+1)*stepZ);
                        
            //             stack.push({std::move(bins[idx]), subMin, subMax, task.depth + 1});
            //         }
            //     }
            // }

            // 4. Group Small Bins & Process Children

            #ifdef ENABLE_DEBUG_TIMING
            auto start_accum_calc = std::chrono::high_resolution_clock::now();
            #endif

            if(task.points.size() < 160000){
                accumulator.clear();

                auto flushAccumulator = [&]() {
                    if (accumulator.empty()) return;
                    
                    float maxF = 99999999.0f;
                    PointCompressed padding(maxF, maxF, maxF, maxF);
                    
                    final_buckets.insert(final_buckets.end(), accumulator.begin(), accumulator.end());
                    
                    size_t pad_count = bucketSize - accumulator.size();
                    // for (size_t k = 0; k < pad_count; ++k) {
                    //     final_buckets.push_back(padding);
                    // }
                    final_buckets.insert(final_buckets.end(), pad_count, padding);
                    accumulator.clear();
                };

                for (int z = 0; z < nz; ++z) {
                    for (int y = 0; y < ny; ++y) {
                        for (int x = 0; x < nx; ++x) {
                            int idx = (z * ny * nx) + (y * nx) + x;
                            if (bins[idx].empty()) continue;

                            if (bins[idx].size() > bucketSize) {
                                // Large bin: needs further splitting
                                Point subMin = constructPoint(task.minPt.x + x*stepX, task.minPt.y + y*stepY, task.minPt.z + z*stepZ);
                                Point subMax = constructPoint(task.minPt.x + (x+1)*stepX, task.minPt.y + (y+1)*stepY, task.minPt.z + (z+1)*stepZ);
                                stack.push({std::move(bins[idx]), subMin, subMax, task.depth + 1});
                            } 
                            else {
                                // Small bin: group into accumulator
                                if (accumulator.size() + bins[idx].size() > bucketSize) {
                                    #ifdef ENABLE_DEBUG_STATS
                                    std::cout << "Flush Accumulator: " << int(accumulator.size()) << std::endl;
                                    #endif
                                    flushAccumulator();
                                }
                                accumulator.insert(accumulator.end(), bins[idx].begin(), bins[idx].end());

                                #ifdef ENABLE_DEBUG_STATS
                                std::cout << "Accumulate: " << bins[idx].size() << std::endl;
                                #endif
                            }
                        }
                    }
                }
                flushAccumulator();

                #ifdef ENABLE_DEBUG_TIMING
                auto end_accum_calc = std::chrono::high_resolution_clock::now();
                double elapsed_build = std::chrono::duration_cast<std::chrono::microseconds>(end_accum_calc - start_accum_calc).count();
                std::cout << ">> Sequential Accumulation Time:  " << elapsed_build / 1000.0 << " ms" << std::endl;
                #endif

            } else {

                std::mutex stack_mtx;
                std::mutex final_buckets_mtx;
                std::mutex accum_mtx; 
                
                main_accumulator.clear();

                int total_bins = nx * ny * nz;
                int chunk_size = (total_bins + NUM_ACCUM_THREADS - 1) / NUM_ACCUM_THREADS;
                std::vector<std::future<void>> process_futures;

                for (int t = 0; t < NUM_ACCUM_THREADS; ++t) {
                    int start = t * chunk_size;
                    int end = std::min(start + chunk_size, total_bins);
                    if (start >= end) break;

                    process_futures.push_back(std::async(std::launch::async, 
                        [&, start, end]() { 
                            
                            std::vector<VoxelTask> local_stack_buffer;
                            std::vector<PointCompressed> local_acc;
                            local_acc.reserve(bucketSize); 

                            // Helper: Flush local accumulator to global output with padding
                            auto flushLocal = [&]() {
                                if (local_acc.empty()) return;
                                
                                float maxF = 99999999.0f;
                                PointCompressed padding(maxF, maxF, maxF, maxF);
                                
                                // Create a full bucket locally first
                                std::vector<PointCompressed> bucket = std::move(local_acc);
                                size_t pad = bucketSize - bucket.size();
                                bucket.insert(bucket.end(), pad, padding);
                                
                                {
                                    std::lock_guard<std::mutex> lock(final_buckets_mtx);
                                    final_buckets.insert(final_buckets.end(), bucket.begin(), bucket.end());
                                }
                                
                                // Reset local_acc (it was moved from, so clear/reserve ensures valid state)
                                local_acc.clear();
                                local_acc.reserve(bucketSize);
                            };

                            // Flattened loop over assigned bins
                            for (int idx = start; idx < end; ++idx) {
                                if (bins[idx].empty()) continue;

                                if (bins[idx].size() > bucketSize) {
                                    // Large bin: Push to stack for splitting
                                    // IMPORTANT: If we have pending local points, we don't necessarily need to flush them yet
                                    // unless we want strict ordering. Assuming order of small bins vs large bins doesn't matter.
                                    
                                    int r_iz = idx / (nx * ny);
                                    int rem = idx % (nx * ny);
                                    int r_iy = rem / nx;
                                    int r_ix = rem % nx;

                                    Point subMin = constructPoint(task.minPt.x + r_ix*stepX, task.minPt.y + r_iy*stepY, task.minPt.z + r_iz*stepZ);
                                    Point subMax = constructPoint(task.minPt.x + (r_ix+1)*stepX, task.minPt.y + (r_iy+1)*stepY, task.minPt.z + (r_iz+1)*stepZ);
                                    
                                    local_stack_buffer.push_back({std::move(bins[idx]), subMin, subMax, task.depth + 1});
                                } else {
                                    // Small bin: Attempt to group
                                    // STRICT CHECK: If adding this bin exceeds bucketSize, flush current accumulator first.
                                    if (local_acc.size() + bins[idx].size() > bucketSize) {
                                        flushLocal();
                                    }
                                    // Now safe to add (accumulator is either empty or has space)
                                    local_acc.insert(local_acc.end(), bins[idx].begin(), bins[idx].end());
                                }
                            }

                            // --- Merge Local Results to Global ---
                            
                            // 1. Push Stack Tasks
                            if (!local_stack_buffer.empty()) {
                                std::lock_guard<std::mutex> lock(stack_mtx);
                                for (auto& t : local_stack_buffer) {
                                    stack.push(std::move(t));
                                }
                            }

                            // 2. Merge Remainder Accumulator
                            // Instead of flushing padding immediately, merge with main accumulator to try and fill a bucket
                            if (!local_acc.empty()) {
                                std::lock_guard<std::mutex> lock(accum_mtx);
                                
                                // Same logic: If merging exceeds bucket, flush main, then add local
                                if (main_accumulator.size() + local_acc.size() > bucketSize) {
                                    // Flush Main
                                    float maxF = 99999999.0f;
                                    PointCompressed padding(maxF, maxF, maxF, maxF);
                                    size_t pad = bucketSize - main_accumulator.size();
                                    main_accumulator.insert(main_accumulator.end(), pad, padding);
                                    
                                    {
                                        std::lock_guard<std::mutex> bucket_lock(final_buckets_mtx);
                                        final_buckets.insert(final_buckets.end(), main_accumulator.begin(), main_accumulator.end());
                                    }
                                    main_accumulator.clear();
                                }
                                
                                // Add local to main
                                main_accumulator.insert(main_accumulator.end(), local_acc.begin(), local_acc.end());
                            }
                        }
                    ));
                }

                // Wait for all threads to finish
                for (auto& f : process_futures) f.get();

                // --- Final Flush of the Main Accumulator with Padding ---
                if (!main_accumulator.empty()) {
                    float maxF = 99999999.0f;
                    PointCompressed padding(maxF, maxF, maxF, maxF);
                    
                    size_t pad_count = bucketSize - main_accumulator.size();
                    main_accumulator.insert(main_accumulator.end(), pad_count, padding);
                    
                    final_buckets.insert(final_buckets.end(), main_accumulator.begin(), main_accumulator.end());
                    main_accumulator.clear();
                }

                #ifdef ENABLE_DEBUG_TIMING
                auto end_accum_calc = std::chrono::high_resolution_clock::now();
                double elapsed_build = std::chrono::duration_cast<std::chrono::microseconds>(end_accum_calc - start_accum_calc).count();
                std::cout << ">> Parallel Accumulation Time:  " << elapsed_build / 1000.0 << " ms" << std::endl;
                #endif
            }

        }
    }


public:
    KDTree(std::vector<Point>& points, int bucketSize = 2, bool duplicates = true, 
        bool respectVoxelBoundaries = false, float leaf_x = 0.0, float leaf_y = 0.0, float leaf_z = 0.0) // this line is parameters for voxel grid aligned kdtree
    : maxPointsPerNode(bucketSize), totalPoints(points.size()), allowDuplicates(duplicates), imbalancedTree(!duplicates || respectVoxelBoundaries) {

        //imbalancedTree // indicates tree is expected to be imbalanced, and should not expect tree to be perfect 

        if(respectVoxelBoundaries){
            assert(leaf_x > 0 && leaf_y > 0 && leaf_z > 0);

            //root = buildTreeVoxelAligned_V2(points, 0, leaf_x, leaf_y, leaf_z);

            // Calculate initial global bounding box
            // Point minPt, maxPt;
            // calculateBoundingBox(points, minPt, maxPt);

            //root = buildTreeBoxed(points, 0 /*depth*/, minPt, maxPt, leaf_x, leaf_y, leaf_z);

            // spatial_root = buildTreeSpatial(points, 0 /*depth*/, minPt, maxPt, leaf_x, leaf_y, leaf_z);

            buildTreeStackBased(points, TARGET_BUCKET_SIZE, leaf_x, leaf_y, leaf_z);

            root = nullptr;
            
            spatial_root = nullptr;

        } else {
            spatial_root = nullptr;
            root = buildTree(points, 0 /*depth*/);
        }

        // for testing purposes
        
	//treeNodesArr.clear();
        //treeBucketsArr.clear();
        //gather_nodes_and_buckets(treeNodesArr, treeBucketsArr);
    }

    ~KDTree() {
        if(root){
            destroyTree(root);
        }

        if(spatial_root){
            delete spatial_root;
        }
    }

#ifdef ENABLE_VOXEL_STATS
    // --- FUNCTION TO EXPORT STATS ---
    void exportSplitStats(const std::string& filename) {
        std::ofstream outfile(filename);
        if (!outfile.is_open()) {
            std::cerr << "Failed to open file for stats export: " << filename << std::endl;
            return;
        }

        outfile << "TotalPointsInNode,OffsetFromMedian,Depth\n";
        for (const auto& stat : split_stats) {
            outfile << stat.total_points_in_node << "," 
                    << stat.offset_found << ","
                    << stat.depth << "\n";
        }
        outfile.close();
        std::cout << "Split statistics exported to " << filename << " (" << split_stats.size() << " records)" << std::endl;
    }
    // ------------------------------------
#else
    // Dummy function if stats disabled
    void exportSplitStats(const std::string& filename) {
        // Do nothing
    }
#endif

    void initBuckets(){
	    treeNodesArr.clear();
        treeBucketsArr.clear();
        gather_nodes_and_buckets(treeNodesArr, treeBucketsArr);
    }

    void destroyTree(KDNode* node) {
        if (node != nullptr) {
            destroyTree(node->left);
            destroyTree(node->right);
            if(node->bucket != nullptr){
                delete node->bucket;
            }
            delete node;
        }
    }

    // Function to search for nearest neighbor
    Point findNearestNeighbor(const Point& target) {
        return findNearestNeighbor(root, target, 0).point;
    }

    KDNode findNearestNeighbor(KDNode* node, const Point& target, int depth) {
        if (node == nullptr) {
            return KDNode(constructPoint(INFINITY, INFINITY, INFINITY)); // Return a dummy node if the tree is empty
        }

        if(node-> left == nullptr && node -> right == nullptr){
#ifndef __SYNTHESIS__
            if(node->bucket == nullptr) { throw std::runtime_error("Error: Bucket is nullptr");}
#endif
            
            KDNode best( (*(node->bucket))[0] );
            float bestDist = distance(best.point, target);

            // special case when node is a leaf, search the bucket
            for (const Point& p : *(node->bucket) ){
                if(distance(p, target) < bestDist){
                    best.point = p;
                    bestDist = distance(p, target);
                } 
            }
            return best; 
        }

        int axis = depth % 3; // Assuming 3D points (x, y, z)

        float axisDistance = 0;
        bool boolCompare;

        boolCompare = pointAxis(target, axis) < pointAxis(node->point, axis);
        axisDistance = pointAxis(target, axis) - pointAxis(node->point, axis);

        float axisDistance2 = axisDistance * axisDistance;

        KDNode* nextBranch = nullptr;
        KDNode* otherBranch = nullptr;
        if (boolCompare){
            nextBranch = node->left;
            otherBranch = node->right;
        } else {
            nextBranch = node->right;
            otherBranch = node->left;
        }


        KDNode best = closestPoint(
            node,
            findNearestNeighbor(nextBranch, target, depth + 1),
            target
        );

        if (distance(target, best.point) > axisDistance2 ) {
            best = closestPoint(
                &best,
                findNearestNeighbor(otherBranch, target, depth + 1),
                target
            );
        }

        return best;
    }


    // Function to search for the top 5 nearest neighbors
    std::vector<std::pair<Point, float>> findTop5NearestNeighbors(const Point& target) {

        std::set<std::pair<Point, float>, pointCompare> nearestNeighbors;
        findTop5NearestNeighborsHelper(root, target, 0, nearestNeighbors);

        // Convert the set to a vector for easier access
        return std::vector<std::pair<Point, float>>(nearestNeighbors.begin(), nearestNeighbors.end());
    }

    void findTop5NearestNeighborsHelper(KDNode* node, const Point& target, int depth,
                                  std::set<std::pair<Point, float>, pointCompare>& nearestNeighbors) {
        if (node == nullptr) {
            return;
        }

        int axis = depth % 3; // Assuming 3D points (x, y, z)

        if(node-> left == nullptr && node -> right == nullptr){
#ifndef __SYNTHESIS__
            if(node->bucket == nullptr) { throw std::runtime_error("Error: Bucket is nullptr");}
#endif

            // special case when node is a leaf, search the bucket
            for (const Point& p : *(node->bucket) ){

                float dist = distance(p, target);
                if(nearestNeighbors.size() < 5){
                    nearestNeighbors.insert({p, dist});
                    continue;
                } 
                if(dist < nearestNeighbors.rbegin()->second){

                    nearestNeighbors.insert({p, dist});

                    if (nearestNeighbors.size() > 5) {
                        nearestNeighbors.erase(--nearestNeighbors.end());
                    }
                }
            }
            return; 
        }

        KDNode* nextBranch = nullptr;
        KDNode* otherBranch = nullptr;

        if(pointAxis(target, axis) < pointAxis(node->point, axis)){
            nextBranch = node->left;
            otherBranch = node->right;
        } else {
            nextBranch = node->right;
            otherBranch = node->left;
        }

        float dist = distance(target, node->point);

        nearestNeighbors.insert({node->point, dist});

        float axisDistance = pointAxis(target, axis) - pointAxis(node->point, axis);
        float axisDistance2 = axisDistance * axisDistance;

        findTop5NearestNeighborsHelper(nextBranch, target, depth + 1, nearestNeighbors);

        if (nearestNeighbors.size() < 5 || axisDistance2 < nearestNeighbors.rbegin()->second) {
            findTop5NearestNeighborsHelper(otherBranch, target, depth + 1, nearestNeighbors);
        }

        if (nearestNeighbors.size() > 5) {
            nearestNeighbors.erase(--nearestNeighbors.end());
        }
    }

    std::pair<bool, bool> check5NeighboursInSameBucket(const Point& target){
        std::vector<std::pair<Point, float>> top5Neighbours = findTop5NearestNeighbors(target); 
        
        std::vector<Point> pointsToCheck;
        for(const auto& pair: top5Neighbours){
            pointsToCheck.push_back(pair.first);
        }

        Point top1Neighbour = top5Neighbours[0].first;

        KDNode node = traverseTree(top1Neighbour);
#ifndef __SYNTHESIS__
        if(node.bucket == nullptr) { throw std::runtime_error("Error: Bucket is nullptr");}
#endif

        std::vector<Point> bucket = *(node.bucket);

        bool allElementsPresent = std::all_of(pointsToCheck.begin(), pointsToCheck.end(),
                                [&bucket](Point element){
                                    return std::find(bucket.begin(), bucket.end(), element) != bucket.end();
                                });

        bool allNeighboursSqDisLessThanOne = true;
        for(const std::pair<Point, float>& neighbour: top5Neighbours){
            if(neighbour.second >= 1){
                allNeighboursSqDisLessThanOne = false;
            }
        }
        
        return std::pair<bool, bool> (allElementsPresent, allNeighboursSqDisLessThanOne);
    }

    KDNode traverseTree(const Point& target){
        // traverse tree
        KDNode* ptr = root;
        int depth = 0;        

        //std::cout << "Traverse Tree: " << std::endl;

        while(ptr -> left != nullptr || ptr -> right != nullptr){
            int axis = depth % 3; // Assuming 3D points (x, y, z)
            depth++;

            //std::cout << p2s(ptr->point) << std::endl; // DEBUG

            bool boolCompare;
            boolCompare = pointAxis(target, axis) < pointAxis(ptr->point, axis);

            if (boolCompare){
                ptr = (ptr->left) ? (ptr->left) : (ptr->right); // if left is nullptr, assign to right, both should not be nullptr
            } else {
                ptr = (ptr->right) ? (ptr->right) : (ptr->left);
            }
        }
        return *ptr;
    } 

    // Function to search for the top 5 nearest neighbors in the first bucket (using tree search)
    std::vector<std::pair<Point, float>> findTop5NearestNeighborsApprox(const Point& target) {

        std::set<std::pair<Point, float>, pointCompare> nearestNeighbors;
        KDNode node = traverseTree(target);


        // search the bucket
        //std::cout << "Tree Bucket Display: " << std::endl;
        //std::cout << "Bucket Address: " << node.bucket << std::endl;
        for (const Point& p : *(node.bucket) ){

            //std::cout << p2s(p) << " "; // DEBUG
            float dist = distance(p, target);
            if(nearestNeighbors.size() < 5){
                nearestNeighbors.insert({p, dist});
                continue;
            } 
            if(dist < nearestNeighbors.rbegin()->second){

                nearestNeighbors.insert({p, dist});

                if (nearestNeighbors.size() > 5) {
                    nearestNeighbors.erase(--nearestNeighbors.end());
                }
            }
        }

        // Convert the set to a vector for easier access
        return std::vector<std::pair<Point, float>>(nearestNeighbors.begin(), nearestNeighbors.end());
    }

    std::string print_stats() {
        std::stringstream ss;

        // print tree depth, number of tree total nodes, number of tree leafs, 
        int treeTotalNodes = 0;
        int treeHeight = 0;
        int numTreeLeafs = 0;

        std::queue<KDNode*> nodeQueue;
        std::queue<KDNode*> childQueue;
        assert(root);
        nodeQueue.push(root);
        treeTotalNodes++;

        while(!nodeQueue.empty()){

            treeHeight++;
            while(!nodeQueue.empty()){
                KDNode* node = nodeQueue.front();
                nodeQueue.pop();
                if(node->left){
                    childQueue.push(node->left);
                    treeTotalNodes++;
                }
                if(node->right){
                    childQueue.push(node->right);
                    treeTotalNodes++;
                }
                if(node->left == nullptr && node->right==nullptr){
                    numTreeLeafs++;                    
                }
            }
            nodeQueue = childQueue;
            //clear child queue
            std::queue<KDNode*> emptyQueue;
            childQueue.swap(emptyQueue);
        }
        ss << "Total Points: " << totalPoints << " Tree Nodes: " << treeTotalNodes << " Tree Depth: " << treeHeight - 1 << " Tree Leafs: " << numTreeLeafs << std::endl;

        // assertions for gather_nodes_and_buckets
        int treeDepth = std::ceil(std::log2(totalPoints)) - std::log2(maxPointsPerNode);
	if(treeDepth < 0) {
	  treeDepth = 0;
	}
        assert( treeDepth == treeHeight - 1 );
        assert(1 << treeDepth == numTreeLeafs);

        return ss.str();
    }

    int get_num_buckets(){
        int treeDepth = std::ceil(std::log2(totalPoints)) - std::log2(maxPointsPerNode);
	if(treeDepth < 0) {
	  treeDepth = 0;
	}
        int treeLeafs = 1 << treeDepth; // 2**treeDepth
        return treeLeafs;
    }

    int get_tree_depth(){
        int treeDepth = std::ceil(std::log2(totalPoints)) - std::log2(maxPointsPerNode);
	if(treeDepth < 0) {
	  treeDepth = 0;
	}
        return treeDepth;
    }

    void gather_nodes_and_buckets(std::vector<float>& treeNodes, std::vector<PointCompressed>& treeBuckets) {

        //std::vector<float> treeNodes;
        //std::vector<PointCompressed> treeBuckets;

        std::queue<KDNode*> nodeQueue;
        std::queue<KDNode*> childQueue;
        assert(root);
        nodeQueue.push(root);
        int currDepth = 0;

        bool isLeafs = false; // once we read leaf nodes, all nodes should be leafs now

        //std::cout << "Gather nodes and buckets: " << std::endl;
        int bucket_number = 0; // debug

        while(!nodeQueue.empty()){

            while(!nodeQueue.empty()){
                KDNode* node = nodeQueue.front();

                // push node required axis back
                int axis = currDepth % 3;
                treeNodes.push_back(pointAxis(node->point, axis));              
                //std::cout << p2s(node->point) << " "; // DEBUG

                nodeQueue.pop();
                if(node->left){
                    if(isLeafs && !imbalancedTree){ assert(0); /*should not happen*/}
                    childQueue.push(node->left);
                }
                if(node->right){
                    if(isLeafs && !imbalancedTree){ assert(0); /* should not happen*/}
                    childQueue.push(node->right);
                }
                if(node->left == nullptr && node->right==nullptr){
                    isLeafs = true;
                    // the order of the buckets is implicit from the order of the tree
                    assert(node->bucket);
                    std::vector<Point> bucket = *(node->bucket);
                    // std::cout << "Offset Number: " << treeNodes.size() - 1 << " Bucket number: " << bucket_number++ << " Address: " << node->bucket << " Bucket Size: " << node->bucket->size() << std::endl;

                    for(int i = 0; i < bucket.size(); i++){
                        Point p = bucket[i];
                        PointCompressed pointCom(p.x, p.y, p.z, p.intensity);
                        treeBuckets.push_back(pointCom);
                    }
                    float maxF = 99999999.0;

                    for(int i = 0; i < maxPointsPerNode - bucket.size(); i++){
                        PointCompressed pointCom(maxF, maxF, maxF, maxF);
                        treeBuckets.push_back(pointCom);
                    }

                } else if(node->left == nullptr || node->right==nullptr){
                    // should not happen, either have both children, or none at all
                    if(!imbalancedTree){ // for boxed construction, some nodes can only have 1 child
                        assert(0);
                    }
                }
            }

            currDepth++;
            
            nodeQueue = childQueue;
            //clear child queue
            std::queue<KDNode*> emptyQueue;
            childQueue.swap(emptyQueue);
        }
    }

    void gather_spatial_buckets(std::vector<PointCompressed>& treeBuckets) {
        if (!spatial_root) return;

        std::queue<SpatialNode*> q;
        q.push(spatial_root);

        while (!q.empty()) {
            SpatialNode* curr = q.front();
            q.pop();

            if (curr->bucket != nullptr) {
                std::vector<Point>& bk = *(curr->bucket);
                
                for (const auto& p : bk) {
                    treeBuckets.push_back(p2c(p));
                }

                // Padding
                float maxF = 99999999.0f; 
                PointCompressed padding(maxF, maxF, maxF, maxF);
                for (size_t i = bk.size(); i < maxPointsPerNode; ++i) {
                    treeBuckets.push_back(padding);
                }
            }

            for (SpatialNode* child : curr->children) {
                if (child) q.push(child);
            }
        }
    }

    void gather_stack_based(std::vector<PointCompressed>& treeBuckets) {
        treeBuckets = std::move(final_buckets); 
    }

    // returns the offset into the treeBucketsArr
    int traverseTreeWithArray(const Point& target, bool verbose=false){

        int treeDepth = std::ceil(std::log2(totalPoints)) - std::log2(maxPointsPerNode);
	if(treeDepth < 0) {
	  treeDepth = 0;
	}

        int offset = 0;
        
        /* debug
        std::cout << "treeNodesArr" << std::endl;
        for(int i = 0; i < 20; i++){
            std::cout << treeNodesArr[i] << " ";
        }
        std::cout << std::endl;*/

        //std::cout << "treeNodesTraversal" << std::endl;
        // traverse tree
        for(int depth = 0; depth < treeDepth; depth++){

            int axis = depth % 3;

            //std::cout << treeNodesArr[offset] << std::endl; // DEBUG

            if(treeNodesArr[offset] < pointAxis(target, axis)){
                offset *= 2;
                offset += 2;
            } else {
                offset *= 2;
                offset += 1;
            }
        }

        int treeLayerOffset = offset - ((1 << (int)std::floor(std::log2(offset + 1))) - 1 );

        if(verbose){
            std::cout << "Offset: " << offset;
            std::cout << "treeLayerOffset" << treeLayerOffset << std::endl;
        }

        return treeLayerOffset;
    } 

    // Function to search for the top 5 nearest neighbors in the first bucket, with tree as array
    std::vector<std::pair<Point, float>> findTop5NearestNeighborsApproxArr(const Point& target) {

        std::set<std::pair<Point, float>, pointCompare> nearestNeighbors;
        int treeLayerOffset = (traverseTreeWithArray(target)) * maxPointsPerNode;

        //std::cout << "Arr Bucket Display: " << std::endl;
        for (int i = treeLayerOffset; i < treeLayerOffset + maxPointsPerNode; i++){

            PointCompressed pCom = treeBucketsArr[i];
            Point p(pCom.x, pCom.y, pCom.z, pCom.intensity);
						/*if(std::abs(p.x) < 0.001 || std::abs(p.y) < 0.001 || std::abs(p.z) < 0.001){
            	std::cout << p2s(p) << " "; // DEBUG
						}*/

            float dist = distance(p, target);
            if(nearestNeighbors.size() < 5){
                nearestNeighbors.insert({p, dist});
                continue;
            } 
            if(dist < nearestNeighbors.rbegin()->second){

                nearestNeighbors.insert({p, dist});

                if (nearestNeighbors.size() > 5) {
                    nearestNeighbors.erase(--nearestNeighbors.end());
                }
            }
        }

        // Convert the set to a vector for easier access
        return std::vector<std::pair<Point, float>>(nearestNeighbors.begin(), nearestNeighbors.end());
    }

    static float distance(const Point& p1, const Point& p2) {
        float dx = p1.x - p2.x;
        float dy = p1.y - p2.y;
        float dz = p1.z - p2.z;
				/*if(std::abs(dx * dx + dy * dy + dz * dz) < 0.01 ){
					printf("Distance Calc: %f %f %f\n", dx, dy, dz);
					printf("Point 1: %f %f %f\n", p1.x, p1.y, p1.z);
					printf("Point 2: %f %f %f\n", p2.x, p2.y, p2.z);
				}*/
        return dx * dx + dy * dy + dz * dz;
    }

    static KDNode closestPoint(KDNode* pivot, KDNode candidate1, const Point& target) {
        float distPivot = distance(pivot->point, target);
        float distCandidate = distance(candidate1.point, target);

        return (distPivot < distCandidate) ? *pivot : candidate1;
    }
};
