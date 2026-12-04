#include <cassert>
#include "lidar_slam.hpp"
#include "kdtree.hpp"

#ifndef __SYNTHESIS__
#include <string>
#include <sstream>
#include <iostream>

// Standard library includes needed for the voxel grid implementation
#include <map>
#include <tuple>
#include <cmath> // For std::floor

// Helper structure to store sum of coordinates and point count for a voxel.
// This is used to calculate the centroid of all points falling into the same voxel.
struct VoxelCentroid {
    float sum_x = 0.0f;
    float sum_y = 0.0f;
    float sum_z = 0.0f;
    float sum_intensity = 0.0f;
    int count = 0;
};

static void apply_voxel_grid_filter(
    const PointCompressed InputCloud[],
    size_t input_size,                  
    PointCompressed OutputCloud[],      
    size_t& output_capacity,             
    float leaf_x,                       
    float leaf_y,                       
    float leaf_z);                      

// Function prototype
void lidar_downsample_sw(PointCompressed CornerMapInput[], size_t CMIsize,
                   PointCompressed SurfaceMapInput[], size_t SMIsize,
				   // Voxel leaf dimensions (these define the size of each 3D voxel cell)
				   float cor_leaf_size_x, float cor_leaf_size_y, float cor_leaf_size_z,
				   float sur_leaf_size_x, float sur_leaf_size_y, float sur_leaf_size_z,
                   PointCompressed CornerMapOutput[], size_t& CMOsize,
                   PointCompressed SurfaceMapOutput[], size_t& SMOsize
				   )
{

    // Downsample the Corner Map Input using the voxel grid filter
    apply_voxel_grid_filter(
        CornerMapInput, CMIsize,            // Input corner cloud and its size
        CornerMapOutput, CMOsize,       // Output array for corner cloud and its capacity
        cor_leaf_size_x, cor_leaf_size_y, cor_leaf_size_z // Voxel dimensions
        
    );

    // Downsample the Surface Map Input using the voxel grid filter
    apply_voxel_grid_filter(
        SurfaceMapInput, SMIsize,           // Input surface cloud and its size
        SurfaceMapOutput, SMOsize,      // Output array for surface cloud and its capacity
        sur_leaf_size_x, sur_leaf_size_y, sur_leaf_size_z // Voxel dimensions
    );

}

// Helper function to perform voxel grid downsampling on a single point cloud.
// It takes an input cloud, filters it, and populates an output cloud with centroids.
// This function is kept internal to this file.
static void apply_voxel_grid_filter(
    const PointCompressed InputCloud[], // Pointer to the first element of the input point cloud array
    size_t input_size,                  // Number of points in the InputCloud
    PointCompressed OutputCloud[],      // Pointer to the first element of the output point cloud array
    size_t& output_capacity,             // Maximum capacity of the OutputCloud array
    float leaf_x,                       // Voxel dimension along the X-axis
    float leaf_y,                       // Voxel dimension along the Y-axis
    float leaf_z)                       // Voxel dimension along the Z-axis
{
    size_t actual_output_size = 0; // Initialize actual output size to zero

    // Basic checks for valid input parameters. If any check fails, return early.
    if (input_size == 0 || output_capacity == 0 || leaf_x <= 0.0f || leaf_y <= 0.0f || leaf_z <= 0.0f) {
        std::cout << "Downsample Input Parameter Check Fails!" << std::endl;
        std::cout << "input_size: " << input_size << ", output_capacity: " << output_capacity << ", leaf_x: " << leaf_x << ", leaf_y: " << leaf_y << ", leaf_z: " << leaf_z << std::endl;
        return; // No points to process, no space in output, or invalid leaf dimensions.
    }


    PointCompressed min_p(maxF, maxF, maxF, maxF);
    PointCompressed max_p(-maxF, -maxF, -maxF, -maxF);
    for(size_t i = 0; i < input_size; ++i){
        const PointCompressed& pt = InputCloud[i]; // Current point
        if(pt.x < min_p.x) min_p.x = pt.x;
        if(pt.y < min_p.y) min_p.y = pt.y;
        if(pt.z < min_p.z) min_p.z = pt.z;
        if(pt.intensity < min_p.intensity) min_p.intensity = pt.intensity;

        if(pt.x > max_p.x) max_p.x = pt.x;
        if(pt.y > max_p.y) max_p.y = pt.y;
        if(pt.z > max_p.z) max_p.z = pt.z;
        if(pt.intensity > max_p.intensity) max_p.intensity = pt.intensity;
    }

    int min_b_[3];
    int max_b_[3];
    // Compute the minimum and maximum bounding box values
    min_b_[0] = static_cast<int> (std::floor (min_p.x / leaf_x ));
    max_b_[0] = static_cast<int> (std::floor (max_p.x / leaf_x ));
    min_b_[1] = static_cast<int> (std::floor (min_p.y / leaf_y ));
    max_b_[1] = static_cast<int> (std::floor (max_p.y / leaf_y ));
    min_b_[2] = static_cast<int> (std::floor (min_p.z / leaf_z ));
    max_b_[2] = static_cast<int> (std::floor (max_p.z / leaf_z ));

    int divb_mul_ [3] = { 1, (max_b_[0] - min_b_[0] + 1), (max_b_[0] - min_b_[0] + 1) * (max_b_[1] - min_b_[1] + 1) };

#ifndef __SYNTHESIS__
    std::cout << "min_b_: " << min_b_[0] << ", " << min_b_[1] << ", " << min_b_[2] << std::endl;
    std::cout << "max_b_: " << max_b_[0] << ", " << max_b_[1] << ", " << max_b_[2] << std::endl;
    std::cout << "divb_mul_: " << divb_mul_[0] << ", " << divb_mul_[1] << ", " << divb_mul_[2] << std::endl;
#endif


    // Using std::map to store voxels.
    // Key: A std::tuple of three integers representing the (ix, iy, iz) voxel indices.
    // Value: VoxelCentroid structure, which accumulates sums of coordinates and counts points.
    std::map<int, VoxelCentroid> voxels;

    // Pass 1: Iterate through all input points and assign them to their respective voxels.
    // For each point, calculate its voxel index and update the corresponding VoxelCentroid.
    for (size_t i = 0; i < input_size; ++i) {
        const PointCompressed& pt = InputCloud[i]; // Current point

        // Calculate the integer voxel index for the current point.
        // std::floor is used to ensure correct handling of negative coordinates,
        // assigning them to the appropriate voxel.
        int v_idx_x = static_cast<int>(std::floor(pt.x / leaf_x) - static_cast<float>(min_b_[0]) );
        int v_idx_y = static_cast<int>(std::floor(pt.y / leaf_y) - static_cast<float>(min_b_[1]) );
        int v_idx_z = static_cast<int>(std::floor(pt.z / leaf_z) - static_cast<float>(min_b_[2]) );
        int idx = v_idx_x * divb_mul_[0] + v_idx_y * divb_mul_[1] + v_idx_z * divb_mul_[2];

        // Add the point's contribution to the voxel.
        // If voxel_key is new, std::map will create a default VoxelCentroid (with sums=0, count=0).
        voxels[idx].sum_x += pt.x;
        voxels[idx].sum_y += pt.y;
        voxels[idx].sum_z += pt.z;
        voxels[idx].sum_intensity += pt.intensity;
        // Example for handling an 'intensity' field if present in PointCompressed:
        // if (PointCompressed has intensity field and it should be averaged) {
        //     voxels[voxel_key].sum_intensity += pt.intensity;
        // }
        voxels[idx].count++;
    }

    // Pass 2: Iterate through the populated voxels map.
    // For each voxel, calculate the centroid and add it to the OutputCloud.
    for (const auto& pair : voxels) {
        // Check if the output array has space for more points.
        if (actual_output_size >= output_capacity) {
            break; // Stop if output array is full to prevent buffer overflow.
        }

        const VoxelCentroid& voxel_data = pair.second; // Data for the current voxel

        // The count should always be > 0 if the voxel exists in the map from Pass 1.
        // This check is more of a safeguard.
        if (voxel_data.count > 0) {
            // Calculate centroid coordinates by dividing sums by the point count.
            OutputCloud[actual_output_size].x = voxel_data.sum_x / voxel_data.count;
            OutputCloud[actual_output_size].y = voxel_data.sum_y / voxel_data.count;
            OutputCloud[actual_output_size].z = voxel_data.sum_z / voxel_data.count;
            OutputCloud[actual_output_size].intensity = voxel_data.sum_intensity / voxel_data.count;

            actual_output_size++; // Increment the count of points written to the output cloud.
        }
    }
    output_capacity = actual_output_size;
}

#endif // __SYNTHESIS__
