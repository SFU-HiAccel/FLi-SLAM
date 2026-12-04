#ifndef KDTREE_VOXEL_ANALYZER_H
#define KDTREE_VOXEL_ANALYZER_H

#include <iostream>
#include <vector>
#include <map>
#include <set>
#include <tuple>
#include <cmath>
#include <limits>
#include <algorithm>
#include <iomanip>

#include "lidar_slam.hpp"

// --- Helper for Printing (C++11/14 compatible) ---

// This helper struct recursively prints the elements of a tuple.
template<size_t Index, size_t Size, typename... Args>
struct TuplePrintHelper {
    static void print(std::ostream& os, const std::tuple<Args...>& t) {
        // Print the current element
        os << std::get<Index>(t);
        // If this is not the last element, add a comma and space
        if (Index + 1 < Size) {
            os << ", ";
        }
        // Recurse to the next element
        TuplePrintHelper<Index + 1, Size, Args...>::print(os, t);
    }
};

// This is the base case for the recursion, specialized for when the Index has reached the Size.
// It does nothing, effectively stopping the recursion.
template<size_t Size, typename... Args>
struct TuplePrintHelper<Size, Size, Args...> {
    static void print(std::ostream& os, const std::tuple<Args...>& t) {
        // All elements have been printed.
    }
};

// The main operator<< overload that will be found via Argument-Dependent Lookup (ADL).
namespace std {
    template<typename... Args>
    ostream& operator<<(ostream& os, const tuple<Args...>& t) {
        os << "(";
        // Begin the recursive printing process from the first element (index 0).
        TuplePrintHelper<0, sizeof...(Args), Args...>::print(os, t);
        os << ")";
        return os;
    }
}

/**
 * @brief Analyzes the distribution of KD-tree bucket points across a voxel grid.
 *
 * This function iterates through points from KD-tree buckets, assigns each point to a voxel,
 * and then reports on several key metrics:
 * 1. For each bucket: its bounding box size and the number of voxels it spans.
 * 2. For each voxel: the total number of points it contains.
 * 3. Shared voxels: identifies voxels that contain points from multiple buckets.
 *
 * @param all_bucket_points A flat vector containing all points from all KD-tree leaf buckets, concatenated.
 * @param bucket_size The maximum number of points that a single KD-tree bucket can hold. This is used to determine bucket boundaries in the flat vector.
 * @param leaf_x The size of the voxel grid cells along the X-axis.
 * @param leaf_y The size of the voxel grid cells along the Y-axis.
 * @param leaf_z The size of the voxel grid cells along the Z-axis.
 */
void analyze_kdtree_voxel_distribution(
    const std::vector<PointCompressed>& all_bucket_points,
    size_t bucket_size,
    float leaf_x,
    float leaf_y,
    float leaf_z)
{
    // --- 1. Initial Parameter Validation ---
    if (all_bucket_points.empty() || bucket_size == 0 || leaf_x <= 0.0f || leaf_y <= 0.0f || leaf_z <= 0.0f) {
        std::cerr << "Error: Invalid input parameters. Ensure the point vector is not empty, bucket_size > 0, and leaf dimensions are positive." << std::endl;
        return;
    }

    // --- 2. Global Bounding Box Calculation ---
    // First, find the min/max coordinates across ALL valid points to establish a global frame for voxel indexing.
    PointCompressed min_p_global(maxF, maxF, maxF, 0);
    PointCompressed max_p_global(-maxF, -maxF, -maxF, 0);

    for (const auto& pt : all_bucket_points) {
        // Ignore invalid points used for padding buckets.
        if (pt.x == maxF || pt.y == maxF || pt.z == maxF) {
            continue;
        }
        min_p_global.x = std::min(min_p_global.x, pt.x);
        min_p_global.y = std::min(min_p_global.y, pt.y);
        min_p_global.z = std::min(min_p_global.z, pt.z);
        max_p_global.x = std::max(max_p_global.x, pt.x);
        max_p_global.y = std::max(max_p_global.y, pt.y);
        max_p_global.z = std::max(max_p_global.z, pt.z);
    }

    // If no valid points were found, exit.
    if (min_p_global.x == maxF) {
        std::cout << "No valid points found in the input." << std::endl;
        return;
    }

    // --- 3. Voxel Grid Global Parameters ---
    // Calculate the minimum integer indices for the bounding box. This serves as an origin for all voxel index calculations.
    int min_b[3];
    min_b[0] = static_cast<int>(std::floor(min_p_global.x / leaf_x));
    min_b[1] = static_cast<int>(std::floor(min_p_global.y / leaf_y));
    min_b[2] = static_cast<int>(std::floor(min_p_global.z / leaf_z));

    // --- 4. Data Structures for Analysis ---
    using VoxelIndex = std::tuple<int, int, int>;

    // Per-bucket analysis
    std::map<int, PointCompressed> bucket_min_bounds;
    std::map<int, PointCompressed> bucket_max_bounds;
    std::map<int, std::set<VoxelIndex>> bucket_to_voxels;

    // Global analysis
    std::map<VoxelIndex, std::set<int>> voxel_to_buckets;
    std::map<VoxelIndex, int> voxel_point_counts;

    // --- 5. Main Processing Loop ---
    // Iterate through the flat array, processing one bucket at a time.
    for (size_t i = 0; i < all_bucket_points.size(); ++i) {
        const PointCompressed& pt = all_bucket_points[i];

        // Ignore invalid padding points
        if (pt.x == maxF || pt.y == maxF || pt.z == maxF) {
            continue;
        }

        int bucket_id = i / bucket_size;

        // Initialize bounds for a new bucket if it's the first time we see it.
        if (bucket_min_bounds.find(bucket_id) == bucket_min_bounds.end()) {
            bucket_min_bounds[bucket_id] = PointCompressed(maxF, maxF, maxF, 0);
            bucket_max_bounds[bucket_id] = PointCompressed(-maxF, -maxF, -maxF, 0);
        }

        // Update the specific bucket's bounding box
        bucket_min_bounds[bucket_id].x = std::min(bucket_min_bounds[bucket_id].x, pt.x);
        bucket_min_bounds[bucket_id].y = std::min(bucket_min_bounds[bucket_id].y, pt.y);
        bucket_min_bounds[bucket_id].z = std::min(bucket_min_bounds[bucket_id].z, pt.z);
        bucket_max_bounds[bucket_id].x = std::max(bucket_max_bounds[bucket_id].x, pt.x);
        bucket_max_bounds[bucket_id].y = std::max(bucket_max_bounds[bucket_id].y, pt.y);
        bucket_max_bounds[bucket_id].z = std::max(bucket_max_bounds[bucket_id].z, pt.z);

        // Calculate the point's voxel index relative to the global grid origin.
        int ix = static_cast<int>(std::floor(pt.x / leaf_x)) - min_b[0];
        int iy = static_cast<int>(std::floor(pt.y / leaf_y)) - min_b[1];
        int iz = static_cast<int>(std::floor(pt.z / leaf_z)) - min_b[2];
        VoxelIndex voxel_idx = {ix, iy, iz};

        // Populate the analysis maps
        bucket_to_voxels[bucket_id].insert(voxel_idx);
        voxel_to_buckets[voxel_idx].insert(bucket_id);
        voxel_point_counts[voxel_idx]++;
    }

    // --- 6. Report Generation ---
    std::cout << std::fixed << std::setprecision(4);
    std::cout << "\n--- KD-Tree Bucket Analysis ---\n" << std::endl;

    for (const auto& pair : bucket_to_voxels) {
        int bucket_id = pair.first;
        const auto& min_b = bucket_min_bounds[bucket_id];
        const auto& max_b = bucket_max_bounds[bucket_id];
        float size_x = max_b.x - min_b.x;
        float size_y = max_b.y - min_b.y;
        float size_z = max_b.z - min_b.z;

        std::cout << "Bucket ID: " << bucket_id << std::endl;
        std::cout << "  - Bounding Box Size (x, y, z): (" << size_x << ", " << size_y << ", " << size_z << ")" << std::endl;
        std::cout << "  - Voxel Count: " << pair.second.size() << " unique voxels" << std::endl;
    }

    std::cout << "\n--- Shared Voxel Analysis ---\n" << std::endl;
    int shared_voxel_count = 0;
    for (const auto& pair : voxel_to_buckets) {
        if (pair.second.size() > 1) {
            shared_voxel_count++;
            std::cout << "Voxel " << pair.first << " is shared by Buckets: [ ";
            for (int bucket_id : pair.second) {
                std::cout << bucket_id << " ";
            }
            std::cout << "]" << std::endl;
        }
    }
    if (shared_voxel_count == 0) {
        std::cout << "No voxels are shared between different KD-Tree buckets. Excellent locality!" << std::endl;
    }

    std::cout << "\n--- Voxel Point Count Analysis ---\n" << std::endl;
    for (const auto& pair : voxel_point_counts) {
        std::cout << "Voxel " << pair.first << " contains " << pair.second << " points." << std::endl;
    }

    std::cout << "\n--- Analysis Complete ---\n" << std::endl;
}

#endif // KDTREE_VOXEL_ANALYZER_H
