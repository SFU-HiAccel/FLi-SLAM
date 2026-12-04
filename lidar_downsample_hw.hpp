#include "lidar_slam.hpp"

// Standard library includes needed for the voxel grid implementation
#include <cmath> // For std::floor

//#include <map>

// Define the bitwidth for each coordinate. This can be easily changed.
const int BS_BITWIDTH = BIT_SPLICE_BITWIDTH;

// Helper structure to store sum of coordinates and point count for a voxel.
// This is used to calculate the centroid of all points falling into the same voxel.
struct VoxelCentroid {
    float sum_x;
    float sum_y;
    float sum_z;
    float sum_intensity;
    int count; // this bitwidth can be reduced, does not need to be 32 bit

    // Assignment operator
    VoxelCentroid& operator=(const VoxelCentroid& other) {
        sum_x = other.sum_x;
        sum_y = other.sum_y;
        sum_z = other.sum_z;
        sum_intensity = other.sum_intensity;
        count = other.count;

        // Return a reference to the current object:
        return *this;
    }
};

#ifndef __SYNTHESIS__
std::ostream& operator<<(std::ostream& os, const VoxelCentroid& v) {
    os << "( " << v.sum_x << ", " << v.sum_y << ", " << v.sum_z << ", " 
       << v.sum_intensity << ", " << v.count << " )";
    return os;
}
#endif

struct HashEntry {
    ap_uint<3 * BS_BITWIDTH> key;
    VoxelCentroid value;
    ap_uint<1> valid;

    HashEntry& operator=(const HashEntry& other) {
        key = other.key;
        value = other.value;
        valid = other.valid;
        return *this;
    }
};

inline float hls_floor(float val) {
    // Truncate the floating point value by casting to an integer.
    // This effectively removes the fractional part.
    // e.g., 3.7 becomes 3, and -3.7 becomes -3.
    int truncated_val = (int)val;

    // Convert the truncated integer back to a float.
    float floor_val = (float)truncated_val;

    // If the truncated value is greater than the original value, it means
    // the original number was negative and had a fractional part (e.g., val = -3.7).
    // In this case, we need to subtract 1.0 to get the correct floor.
    if (floor_val > val) {
        return floor_val - 1.0f;
    }

    // Otherwise, for positive numbers or exact integers, the truncated
    // value is the correct floor.
    return floor_val;
}

static void apply_voxel_grid_filter(
    INTERFACE_t InputCloud[DownsamplingInputMaxSize],
    const size_t input_size,                  
    INTERFACE_t OutputCloud[DownsamplingInputMaxSize],      
    size_t& output_capacity,             
    const float leaf_x,                       
    const float leaf_y,                       
    const float leaf_z,
    INTERFACE_t DebugPort[DownsamplingInputMaxSize]);                      


// Function prototype
void lidar_downsample_hw(INTERFACE_t CornerMapInput[DownsamplingInputMaxSize], const size_t CMIsize,
                   INTERFACE_t SurfaceMapInput[DownsamplingInputMaxSize], const size_t SMIsize,
                   // Voxel leaf dimensions (these define the size of each 3D voxel cell)
                   const float cor_leaf_size_x, const float cor_leaf_size_y, const float cor_leaf_size_z,
                   const float sur_leaf_size_x, const float sur_leaf_size_y, const float sur_leaf_size_z,
                   INTERFACE_t CornerMapOutput[DownsamplingInputMaxSize], size_t& CMOsize,
                   INTERFACE_t SurfaceMapOutput[DownsamplingInputMaxSize], size_t& SMOsize
                   )
{
    #pragma HLS inline off
    // set input and output to the same array for now

    #pragma HLS allocation function instances=apply_voxel_grid_filter limit=1

    // // Downsample the Corner Map Input using the voxel grid filter
    // apply_voxel_grid_filter(
    //     stop_parallel, // input the same to both calls to prevent parallel execution
    //     CornerMapInput, CMIsize,            // Input corner cloud and its size
    //     CornerMapOutput, CMOsize,       // Output array for corner cloud and its capacity
    //     cor_leaf_size_x, cor_leaf_size_y, cor_leaf_size_z // Voxel dimensions
        
    // );


    // Downsample the Surface Map Input using the voxel grid filter
    apply_voxel_grid_filter(
        SurfaceMapInput, SMIsize,           // Input surface cloud and its size
        SurfaceMapOutput, SMOsize,      // Output array for surface cloud and its capacity
        sur_leaf_size_x, sur_leaf_size_y, sur_leaf_size_z, // Voxel dimensions
        CornerMapInput // debug port
    );

}

// --- MurmurHash3 Constants ---
// These are the "magic" constants from the Murmur3 algorithm
#define MURMUR_C1 0xcc9e2d51
#define MURMUR_C2 0x1b873593

// rotl32: A 32-bit rotate left operation, essential for MurmurHash3's mixing properties.
template<typename T>
T rotl32(T x, int8_t r) {
    #pragma HLS INLINE
    return (x << r) | (x >> (32 - r));
}

// fmix32: Finalization mix. This function ensures the final hash value is well-distributed.
// It applies a series of multiplications and bit shifts to avalanche the bits.
uint32_t fmix32(uint32_t h) {
    #pragma HLS INLINE
    h ^= h >> 16;
    h *= 0x85ebca6b;
    h ^= h >> 13;
    h *= 0xc2b2ae35;
    h ^= h >> 16;
    return h;
}

template<int KEY_BITS>
uint32_t murmurhash3_hls(ap_uint<KEY_BITS> key, const uint32_t seed = 0) {
    #pragma HLS INLINE

    // The length of the key in bytes.
    constexpr int len = KEY_BITS / 8;

    // The number of full 32-bit (4-byte) blocks in the key.
    constexpr int nblocks = len / 4;

    uint32_t h1 = seed;

    // --- Process full 32-bit blocks ---
    // This loop is designed to be fully unrolled by HLS, creating parallel hardware
    // for each block's computation.
    unroll_nblocks: for (int i = 0; i < nblocks; i++) {
        #pragma HLS UNROLL
        
        // Extract a 32-bit block from the key.
        uint32_t k1 = key.range(i * 32 + 31, i * 32);

        // Murmur3 mixing algorithm
        k1 *= MURMUR_C1;
        k1 = rotl32(k1, 15);
        k1 *= MURMUR_C2;

        h1 ^= k1;
        h1 = rotl32(h1, 13);
        h1 = h1 * 5 + 0xe6546b64;
    }

    // --- Process the remaining tail bits (if key size is not a multiple of 32) ---
    const int tail_start_bit = nblocks * 32;
    uint32_t k1 = 0;

    // Note to self, this code either needs to be optimized out or combined, there is no need for a switch statement here
    //
    switch (len & 3) { // len % 4
        case 3: k1 ^= (uint8_t)key.range(tail_start_bit + 23, tail_start_bit + 16) << 16;
        // Fallthrough
        case 2: k1 ^= (uint8_t)key.range(tail_start_bit + 15, tail_start_bit + 8) << 8;
        // Fallthrough
        case 1: k1 ^= (uint8_t)key.range(tail_start_bit + 7, tail_start_bit);
            k1 *= MURMUR_C1;
            k1 = rotl32(k1, 15);
            k1 *= MURMUR_C2;
            h1 ^= k1;
    };

    // --- Finalization ---
    h1 ^= len;
    h1 = fmix32(h1);

    return h1;
}

// This function now hashes only the lowest 32 bits of the input key.
uint32_t hash_function(ap_uint<3 * BS_BITWIDTH> key, const uint32_t seed = 0) {
    #pragma HLS INLINE
    
    // 1. Define the new, smaller key size.
    const int bits_to_hash = 32;

    // 2. Extract the lowest 32 bits from the input key using .range().
    ap_uint<bits_to_hash> smaller_key = key.range(bits_to_hash - 1, 0);

    // 3. Call the HLS hash function with the smaller key and updated template parameter.
    uint32_t hash_index = murmurhash3_hls<bits_to_hash>(smaller_key, seed);
    
    return hash_index;
}

void load_bucket_function(const INTERFACE_t InputCloud[DownsamplingInputMaxSize], const int bkt, const int stop_par_value, PointCompressed point_bucket[BUCKET_SIZE]){
    #pragma HLS inline off

#ifndef __SYNTHESIS__
    // std::cout << "Inside load bucket function " << std::endl;
#endif

    ds_load_bucket_loop: for (size_t b_i = 0; b_i < BUCKET_SIZE; b_i++){
        #pragma HLS pipeline II = 1
        // this should be AXI burst access
        int i = bkt + b_i + stop_par_value; // make HLS think stop_par_value is useful, thus prevent parallel execution
        INTERFACE_t temp = InputCloud[i];

        PointCompressed pt = *(PointCompressed*)(&temp);


        point_bucket[b_i] = pt; // cast into point compressed format

#ifndef __SYNTHESIS__
        //debug 
        // std::cout << "Load Pt " << i << " : " << pt << std::endl;
#endif
    }
}

void process_points(const int bkt, const int stop_par_value, const size_t input_size, PointCompressed point_bucket[BUCKET_SIZE], 
            const float leaf_x, const float leaf_y, const float leaf_z, HashEntry hash_voxels[NUM_TABLES][MAX_VOXELS_PER_BUCKET], HashEntry voxels_CAM[VOXEL_CAM_SIZE],
            int& filled_CAM_slots, HashEntry voxels_List[VOXEL_LIST_SIZE], int& filled_List_slots, int& collision_count, int& lost_points

#if DS_HW_DEBUG_OUTPUT
            , INTERFACE_t DebugPort[DownsamplingInputMaxSize], int& debug_port_index 
#endif
            ){
    #pragma HLS inline off

#ifndef __SYNTHESIS__
    // std::cout << "Inside process points function: bucket index " << bkt << std::endl;
#endif

    // accumulation distance
    const int II_Distance = 15;

    int num_points_to_process = BUCKET_SIZE;

    int reinserted_points = 0;

    int iteration_count = 0;

    const ap_uint<3 * BS_BITWIDTH> MAX_INDICES_VAL = ~ap_uint<3 * BS_BITWIDTH>(0);

#ifndef __SYNTHESIS__
    // std::cout << "max indices val definition " << MAX_INDICES_VAL << std::endl;
#endif

    // a list of previously encountered indices
    ap_uint<3 * BS_BITWIDTH> prev_indices[II_Distance] = {MAX_INDICES_VAL};
    //#pragma HLS array_partition variable=prev_indices type=complete dim=0 


    // 6 is pretty safe
    const int RAW_hazard_dis = 6; 

    struct TabRecord {
        int hash_index;
        int tab;

        TabRecord& operator=(const TabRecord& other) {
            hash_index = other.hash_index;
            tab = other.tab;
            return *this;
        }
    };
    // a list of recently initialized hash voxels
    TabRecord recent_init[RAW_hazard_dis] = {0};

// --- START OF ADDED CSIM DEBUG FILE HANDLER ---
#ifndef __SYNTHESIS__
        // Static variables to keep file open and write header only once
        static std::ofstream csim_debug_file("csim_debug_analysis.txt");
        static bool csim_header_written = false;
        static int csim_packet_count = 0; // Global packet counter for csim

        if (!csim_header_written) {
            std::string header = (
                "Pkt    | Stall | Op    | Table | Idx (hex) | "
                "Free | Match | IdxMap (T0,T1,T2,T3) | sum_x     "
            );
            csim_debug_file << header << std::endl;
            // 93 chars: 6+3+5+3+5+3+5+3+9+3+4+3+5+3+20+3+10
            csim_debug_file << std::string(header.length(), '-') << std::endl;
            csim_header_written = true;
        }
#endif
    // --- END OF ADDED CSIM DEBUG FILE HANDLER ---


    repeat_hashes_loop: while(num_points_to_process > 0){
    #pragma HLS loop_tripcount min=9 max=9 // just an estimate

#ifndef __SYNTHESIS__
        // if(bkt > 80000){
        //     std::cout << "repeat hashes loop: num_points_to_process " << num_points_to_process << std::endl;
        // }
#endif
        ds_points_loop: for (size_t index = 0; index < num_points_to_process; ++index) {
            #pragma HLS loop_tripcount min=502 max=502

            #pragma HLS pipeline II = 1

            int i = bkt + index + stop_par_value; // make HLS think stop_par_value is useful, thus prevent parallel execution

            PointCompressed pt = point_bucket[index]; // Current point

            if(i >= input_size){
                // discard this point, reading past valid data
                pt.x = 0; pt.y = 0; pt.z = 0; pt.intensity = 0;
                continue;
            }

            if((pt.x == maxF) && (pt.y == maxF) && (pt.z == maxF)){
                // continue, ignore this point generated by kdtree, TODO, redo kdtree generation for this example
                continue;
            }

    #ifndef __SYNTHESIS__
            //std::cout << "After remove maxF Pt: (x, y, z, intensity): " << pt.x << " " << pt.y << " " << pt.z << " " << pt.intensity << std::endl;
    #endif
            int v_idx_x = static_cast<int>(hls_floor(pt.x / leaf_x) );
            int v_idx_y = static_cast<int>(hls_floor(pt.y / leaf_y) );
            int v_idx_z = static_cast<int>(hls_floor(pt.z / leaf_z) );
            // int v_idx_x = static_cast<int>(std::floor(pt.x / leaf_x) );
            // int v_idx_y = static_cast<int>(std::floor(pt.y / leaf_y) );
            // int v_idx_z = static_cast<int>(std::floor(pt.z / leaf_z) );

    #ifndef __SYNTHESIS__
            // This block is for simulation-time checking and is excluded from hardware synthesis.

            // Calculate the valid range for a signed integer of BS_BITWIDTH.
            // The range is from -(2^(BS_BITWIDTH-1)) to (2^(BS_BITWIDTH-1) - 1).
            const int min_signed = -(1 << (BS_BITWIDTH - 1));
            const int max_signed = (1 << (BS_BITWIDTH - 1)) - 1;

            // Check if any of the input values are outside the representable range.
            if (v_idx_x < min_signed || v_idx_x > max_signed ||
                v_idx_y < min_signed || v_idx_y > max_signed ||
                v_idx_z < min_signed || v_idx_z > max_signed) {
                    
                std::cout << "Voxel Index Out of " << BS_BITWIDTH << "-Bit Range!" << std::endl;
                std::cout << "v_idx_x: " << v_idx_x 
                        << ", v_idx_y: " << v_idx_y 
                        << ", v_idx_z: " << v_idx_z << std::endl;
                std::cout << "Valid range is [" << min_signed << ", " 
                        << max_signed << "]" << std::endl;
            }
    #endif
            // Create a mask for the lower BS_BITWIDTH bits at compile time.
            // For BS_BITWIDTH = 12, this will be 4095 (0xFFF).
            constexpr int MASK = (1 << BS_BITWIDTH) - 1;

            // The final index will hold 3 * BS_BITWIDTH bits.
            ap_uint<3 * BS_BITWIDTH> idx;

            // Explicitly mask the lower bits from the standard integer types before assignment.
            // This makes the truncation behavior clear to the compiler and to the reader.
            ap_uint<BS_BITWIDTH> x_bits = v_idx_x & MASK;
            ap_uint<BS_BITWIDTH> y_bits = v_idx_y & MASK;
            ap_uint<BS_BITWIDTH> z_bits = v_idx_z & MASK;

            // Splice the bits together using bit shifting into the final 36-bit container.
            // The final structure is [ 12 bits of z | 12 bits of y | 12 bits of x ]
            // idx = (ap_uint<3 * BS_BITWIDTH>(z_bits) << (2 * BS_BITWIDTH)) |
            //     (ap_uint<3 * BS_BITWIDTH>(y_bits) << BS_BITWIDTH)     |
            //     (ap_uint<3 * BS_BITWIDTH>(x_bits));

            idx = (z_bits, y_bits, x_bits);

#if DS_HW_DEBUG_OUTPUT
            // 2. Pack data into 128-bit packet
            INTERFACE_t debug_packet = 0;

#endif

#ifndef __SYNTHESIS__
            // if(bkt > 80000 && num_points_to_process == 1){
            //     std::cout << "debug: index: " << idx << " point (" << pt.x << ", " << pt.y << ", " << pt.z << ")" << std::endl;
            // }
#endif

            // hash_and_update(idx, pt, hash_voxels, voxels_CAM, filled_CAM_slots, voxels_List, filled_List_slots, collision_count, lost_points, need_stall);

            int array_index[NUM_TABLES];
            #pragma HLS array_partition variable=array_index type=complete dim=0

            HashEntry entries[NUM_TABLES];
            #pragma HLS array_partition variable=entries type=complete dim=0

            // HASH TABLE FINDING LOGIC -------

            HashEntry entry;

            int selected_table = 0;

            int hash_value = 0;

            calculate_hash: for(int tab = 0; tab < NUM_TABLES; tab++){
                #pragma HLS unroll

                int hash_output = hash_function(idx, DS_random_seeds[tab]); // random seed etc

                hash_output = hls::abs(hash_output) % MAX_VOXELS_PER_BUCKET; // this may be unnecessary if the hash returns a small index

                array_index[tab] = hash_output;
            }

#if DS_HW_DEBUG_OUTPUT
            // Bits 89:50 : array_index (4 * 10 = 40 bits)
            debug_packet(59, 50) = array_index[0];
            debug_packet(69, 60) = array_index[1];
            debug_packet(79, 70) = array_index[2];
            debug_packet(89, 80) = array_index[3];
#endif

            get_entry: for(int tab = 0; tab < NUM_TABLES; tab++){
                #pragma HLS unroll

                int hash_output = array_index[tab];

                HashEntry temp_entry = hash_voxels[tab][hash_output]; // get the hash entry for this table

                entries[tab] = temp_entry;
            }

            // Initialize to default values (e.g., -1 or 0)
            ap_uint<1> is_match[NUM_TABLES] = {0};
            #pragma HLS array_partition variable=is_match type=complete dim=0
            ap_uint<1> is_free[NUM_TABLES] = {0};
            #pragma HLS array_partition variable=is_free type=complete dim=0
            ap_uint<1> found_match = 0;

            find_correct_table: for(int tab = 0; tab < NUM_TABLES; tab++){
                #pragma HLS unroll
                is_match[tab] = (entries[tab].valid && idx == entries[tab].key);
                is_free[tab] = !entries[tab].valid;
            }

            is_there_match: for(int tab = 0; tab < NUM_TABLES; tab++){
                #pragma HLS unroll
                found_match |= is_match[tab];
            }

            int match_table = 0;
            int free_table = 0;

            find_match_table: for(int tab = 0; tab < NUM_TABLES; tab++){
                #pragma HLS unroll
                if (is_match[tab]) {
                    match_table += tab;
                }
            }

            find_free_table: for(int tab = 0; tab < NUM_TABLES; tab++){
                #pragma HLS unroll
                int var = ((idx + tab) % NUM_TABLES); // make the first priority free table slightly random. Hopefully can get HLS to fix the bug here.
        #ifndef __SYNTHESIS__
                //std::cout << "var: " << var << std::endl;
        #endif

                if (is_free[var]) {
                    free_table = var;
                    break;
                }
            }

            if(found_match){
                selected_table = match_table;
            } else {
                selected_table = free_table;
            }

            entry = entries[selected_table];
            hash_value = array_index[selected_table];

            // hazard detection and mitigation
            ap_uint<1> need_stall = 0;

            for(int z = 0; z < II_Distance; z++){
                #pragma HLS unroll
                if(idx == prev_indices[z]){
                    need_stall = 1; 
                }
            }

            ap_uint<1> need_raw_stall = 0;

            for(int z = 0; z < RAW_hazard_dis; z++){
            #pragma HLS unroll
                for(int tab = 0; tab < NUM_TABLES; tab++){
                #pragma HLS unroll

                    TabRecord temp = recent_init[z];
                    if(temp.tab == tab && temp.hash_index == array_index[tab]){
                        need_raw_stall = 1;
#ifndef __SYNTHESIS__
                        // std::cout << "RAW Hazard Stall!" << std::endl;
#endif
                    }
                }
            }

#ifndef __SYNTHESIS__
            // if(bkt > 80000 && num_points_to_process == 1){
            //     std::cout << "need_stall: " << need_stall << " need_raw_stall: " << need_raw_stall << std::endl;
            // }
#endif

            need_stall |= need_raw_stall;


    #ifndef __SYNTHESIS__
            // std::cout << "Index List: " ;
            // for(int z = 0; z < II_Distance; z++){
            //     std::cout << prev_indices[z] << ", ";
            // }
            // std::cout << std::endl;
            // if(need_stall){
            //     std::cout << "Stalling, throw away point!" << std::endl;
            // }
            // std::cout << "Hazard List: " ;
            // for(int z = 0; z < RAW_hazard_dis; z++){
            //     std::cout << recent_init[z].tab << " " << recent_init[z].hash_index << ", ";
            // }
            // std::cout << std::endl;
    #endif

            // The loop below is the shift operation
            for (int z = 0; z < II_Distance-1; ++z){
                //#pragma HLS unroll
                prev_indices[z] = prev_indices[z+1];
            }

            for (int z = 0; z < RAW_hazard_dis-1; ++z){
                //#pragma HLS unroll
                recent_init[z] = recent_init[z+1];
            }

            ap_uint<3 * BS_BITWIDTH> keep_mask = 0 - !need_stall;
            //idx = idx & keep_mask;

            prev_indices[II_Distance - 1] = idx & keep_mask;

            // temporary write, will be overwritten later if hash init
            TabRecord temp_record = {-1, -1};
            recent_init[RAW_hazard_dis - 1] = temp_record;

            if(need_stall){

                point_bucket[reinserted_points] = pt;
                #pragma HLS dependence variable=point_bucket inter false 
                reinserted_points++;
                
            }

        #ifndef __SYNTHESIS__
            // std::cout << "Array Index: ";
            // for(int tab = 0; tab < NUM_TABLES; tab++){
            //     std::cout << array_index[tab] << " ";
            // }
            // std::cout << std::endl;

            // std::cout << "Free Tables: ";
            // for(int tab = 0; tab < NUM_TABLES; tab++){
            //     std::cout << is_free[tab] << " ";
            // }
            // std::cout << "Selected Index: " << free_table;
            // std::cout << std::endl;
            // std::cout << "Match Tables: ";
            // for(int tab = 0; tab < NUM_TABLES; tab++){
            //     std::cout << is_match[tab] << " ";
            // }
            // std::cout << "Selected Index: " << match_table << " Found Match: " << found_match;
            // std::cout << std::endl;

            // std::cout << "Debug: stall: " << need_stall << " index " << index << " Point " << pt << " Hash Value: " << hash_value << " Table: " << selected_table  << " filled_list slots " << filled_List_slots<< std::endl;
        #endif

            if( entry.valid && idx == entry.key && !need_stall){
                // found correct entry, can update centroid

                entry.value.sum_x += pt.x;
                entry.value.sum_y += pt.y;
                entry.value.sum_z += pt.z;
                entry.value.sum_intensity += pt.intensity;
                entry.value.count++;

                hash_voxels[selected_table][ hash_value ] = entry;
                #pragma HLS dependence variable=hash_voxels inter false

            }

            else if ( !entry.valid && !need_stall) {
        #ifndef __SYNTHESIS__
                //  std::cout << "Hash Initialization!" << std::endl;
        #endif
                // first instance, instantiate centroid
                entry.valid = 1;
                entry.key = idx;

                VoxelCentroid temp;
                temp.sum_x = pt.x;
                temp.sum_y = pt.y;
                temp.sum_z = pt.z;
                temp.sum_intensity = pt.intensity;
                temp.count = 1;

                entry.value = temp;

                hash_voxels[selected_table][ hash_value ] = entry;

                // keep record of recent init
                TabRecord temp_record;
                temp_record.tab = selected_table; 
                temp_record.hash_index = hash_value;

                recent_init[RAW_hazard_dis - 1] = temp_record;
            }

            else if (entry.valid && (idx != entry.key) && !need_stall){ // write the value into the list
        #ifndef __SYNTHESIS__
                //  std::cout << "Hash Collision!" << std::endl;
        #endif

                HashEntry temp_entry; // in reality, only the voxel centroid needs to be stored here, can change later on

                temp_entry.valid = 1;
                temp_entry.key = idx;

                VoxelCentroid temp;
                temp.sum_x = pt.x;
                temp.sum_y = pt.y;
                temp.sum_z = pt.z;
                temp.sum_intensity = pt.intensity;
                temp.count = 1;

                temp_entry.value = temp;

                if(filled_List_slots < VOXEL_LIST_SIZE){
                    voxels_List[filled_List_slots] = temp_entry;
                    filled_List_slots++;
        #ifndef __SYNTHESIS__
                    // std::cout << "Write Voxel List!" << std::endl;
        #endif
                }
        #ifndef __SYNTHESIS__

                else {
                    // std::cout << "VOXEL LIST FULL!" << std::endl;
                }

        #endif

            }
#if DS_HW_DEBUG_OUTPUT

// write debug information to the debug port here

// --- START OF ADDED DEBUG CODE ---

        // 1. Determine operation type and the relevant sum_x
        ap_uint<3> op_type = 0; // 0=none/filtered, 1=accum, 2=init, 3=list, 4=stall
        float debug_sum_x = 0.0f;

        if (need_stall) {
            op_type = 4;
        } else if (entry.valid && idx == entry.key) {
            op_type = 1; // Accumulation
            debug_sum_x = entry.value.sum_x; // 'entry' var was updated in the block above
        } else if (!entry.valid) {
            op_type = 2; // Initialization
            debug_sum_x = entry.value.sum_x; // 'entry' var was updated in the block above
        } else if (entry.valid && (idx != entry.key)) {
            op_type = 3; // Collision -> Voxel List
            debug_sum_x = pt.x; // 'entry' is not modified, use the original point's x
        }

        // Bits 0:0 : need_stall (1 bit)
        debug_packet(0, 0) = need_stall;

        // Bits 2:1 : selected_table (2 bits)
        debug_packet(2, 1) = selected_table;

        // Bits 5:3 : op_type (3 bits)
        debug_packet(5, 3) = op_type;

        // Bits 41:6 : idx (36 bits)
        debug_packet(41, 6) = idx;

        // Bits 45:42 : is_free (4 bits)
        debug_packet(45, 42) = (is_free[3], is_free[2], is_free[1], is_free[0]);

        // Bits 49:46 : is_match (4 bits)
        debug_packet(49, 46) = (is_match[3], is_match[2], is_match[1], is_match[0]);

        // Bits 89:50 : array_index (4 * 10 = 40 bits)
//         debug_packet(59, 50) = array_index[0];
//         debug_packet(69, 60) = array_index[1];
//         debug_packet(79, 70) = array_index[2];
//         debug_packet(89, 80) = array_index[3];

        // HLS-friendly way to get float bits
        union {
            float f;
            unsigned int i;
        } f_conv;
        f_conv.f = debug_sum_x;

        // Bits 121:90 : debug_sum_x (32-bit float)
        debug_packet(121, 90) = f_conv.i;

        // 3. Write to DebugPort
        // Use 'i' as it's the unique index for the input point
        DebugPort[debug_port_index] = debug_packet;
        debug_port_index++;

        // --- START OF CSIM-ONLY FILE LOGGING ---
        #ifndef __SYNTHESIS__
        { // Braces to scope C++-only variables
            csim_packet_count++;

            // Format op_type
            std::string op_type_str = "NONE";
            if (op_type == 1) op_type_str = "ACCUM";
            else if (op_type == 2) op_type_str = "INIT";
            else if (op_type == 3) op_type_str = "LIST";
            else if (op_type == 4) op_type_str = "STALL";

            // Format is_free / is_match
            ap_uint<4> is_free_bits = (is_free[3], is_free[2], is_free[1], is_free[0]);
            ap_uint<4> is_match_bits = (is_match[3], is_match[2], is_match[1], is_match[0]);
            std::bitset<4> free_bs(is_free_bits.to_uint());
            std::bitset<4> match_bs(is_match_bits.to_uint());

            // Format IdxMap
            std::stringstream idx_map_ss;
            idx_map_ss << "[" << array_index[0] << ", " << array_index[1] << ", "
                       << array_index[2] << ", " << array_index[3] << "]";

            // Write the formatted line to the file
            csim_debug_file << std::left
                   << std::setw(6) << csim_packet_count << " | "
                   << std::setw(5) << (int)need_stall << " | "
                   << std::setw(5) << op_type_str << " | "
                   << std::setw(5) << selected_table << " | "
                   << std::setw(9) << std::hex << idx.to_uint64() << " | " << std::dec // Switch to hex, then back to dec
                   << std::setw(4) << free_bs.to_string() << " | "
                   << std::setw(5) << match_bs.to_string() << " | "
                   << std::setw(20) << idx_map_ss.str() << " | "
                   << std::setw(10) << std::fixed << std::setprecision(4) << debug_sum_x
                   << std::endl;
        }
        #endif
        // --- END OF CSIM-ONLY FILE LOGGING ---

    // --- END OF ADDED DEBUG CODE ---
#endif

        }

        num_points_to_process = reinserted_points;

        reinserted_points = 0;

        iteration_count++;

        // reset prev indices
        reset_prev_indices: for (int z = 0; z < II_Distance; ++z){
            //#pragma HLS unroll
            prev_indices[z] = MAX_INDICES_VAL;
        }

        TabRecord temp_record = {-1, -1};
        reset_recent_init: for(int z = 0; z < RAW_hazard_dis; ++z){
            //#pragma HLS unroll
            recent_init[z] = temp_record;
        }

#ifndef __SYNTHESIS__
        // std::cout << "iteration " <<  iteration_count <<  " leftover points to hash due to accumulate hazards: " << num_points_to_process << std::endl;
#endif

    }
}

void process_hash_table(HashEntry hash_voxels[NUM_TABLES][MAX_VOXELS_PER_BUCKET], 
    INTERFACE_t output_array[NUM_TABLES * MAX_VOXELS_PER_BUCKET], int& hash_valid_count){
    #pragma HLS inline off

    // First, process the main hash table
    ds_gather_buckets_outer_loop: for(int outer = 0; outer < NUM_TABLES; outer++){
        ds_gather_hash_voxels: for (int i = 0; i < MAX_VOXELS_PER_BUCKET; ++i) {
            #pragma HLS pipeline II=1


            if (hash_voxels[outer][i].valid) {


                const VoxelCentroid voxel_data = hash_voxels[outer][i].value;

                if (voxel_data.count > 0) {

                    PointCompressed pt;
                    pt.x = voxel_data.sum_x / voxel_data.count;
                    pt.y = voxel_data.sum_y / voxel_data.count;
                    pt.z = voxel_data.sum_z / voxel_data.count;
                    pt.intensity = voxel_data.sum_intensity / voxel_data.count;

#ifndef __SYNTHESIS__
                    //std::cout << " Write Hash Voxels Pt: (x, y, z, intensity): " << pt.x << " " << pt.y << " " << pt.z << " " << pt.intensity << std::endl;
#endif

                    INTERFACE_t temp = *(INTERFACE_t*)(&pt); 

                    //OutputCloud[actual_output_size] = temp;
                    output_array[hash_valid_count] = temp;
#ifndef __SYNTHESIS__
                    //std::cout << " Write Hash Voxels Output Array: " << output_array[hash_valid_count] << std::endl;
#endif
                    hash_valid_count++; // hash table size increment


                }

                // reset the table
                hash_voxels[outer][i].valid = 0;
                hash_voxels[outer][i].key = 0;
                hash_voxels[outer][i].value.sum_x = 0;
                hash_voxels[outer][i].value.sum_y = 0;
                hash_voxels[outer][i].value.sum_z = 0;
                hash_voxels[outer][i].value.sum_intensity = 0;
                hash_voxels[outer][i].value.count = 0;

            }
        }
    }

}

void process_voxel_list(int& filled_List_slots, HashEntry voxels_List[VOXEL_LIST_SIZE], INTERFACE_t output_array_for_list[VOXEL_LIST_SIZE], int& List_valid_count){
    #pragma HLS inline off

#ifndef __SYNTHESIS__
    // std::cout << "Voxel List: " << std::endl;
    // for(int i = 0; i < filled_List_slots; i++){
    //     std::cout << "Key " << voxels_List[i].key << " " << voxels_List[i].value << std::endl;

    // }
#endif


    calculate_centroids: while(filled_List_slots > 0){
        #pragma HLS loop_tripcount min=VOXEL_CAM_SIZE max=VOXEL_CAM_SIZE // assume there are not more than 16 uniques voxels in the list

        // find voxel to accumulate
        ap_uint<3 * BS_BITWIDTH> target_key = voxels_List[0].key;

#ifndef __SYNTHESIS__
        // std::cout << "Target Key: " << target_key << std::endl;
#endif

        const int II_Distance = 9; // need to accumulate N values apart, otherwise will have II issues

        int num_voxels_transfered = 0;
        VoxelCentroid target_voxel[II_Distance];
        #pragma HLS array_partition variable=target_voxel type=complete dim=0 

        initialize_targt_voxel: for(int i = 0; i < II_Distance; i++){
            #pragma HLS unroll
            target_voxel[i].sum_x = 0;
            target_voxel[i].sum_y = 0;
            target_voxel[i].sum_z = 0;
            target_voxel[i].sum_intensity = 0;
            target_voxel[i].count = 0;
        }

        HashEntry targets_List[VOXEL_LIST_SIZE];
        int num_targets = 0;

        int a_i = 0;

        constexpr int half_list_size = VOXEL_LIST_SIZE/2;
        constexpr int quarter_list_size = VOXEL_LIST_SIZE/4;

        // accumulate target voxel
        find_all_target_voxels: for(int i = 0; i < filled_List_slots; i++){
            #pragma HLS pipeline II=1
            #pragma HLS loop_tripcount min=half_list_size max=half_list_size // just an estimate

            if(voxels_List[i].key == target_key){

                targets_List[num_targets] = voxels_List[i];
                num_targets++;

#ifndef __SYNTHESIS__
                // std::cout << "Found Target " << voxels_List[i].key << " " << voxels_List[i].value << std::endl;
#endif

            } else {
                // add element back to list in different place, shrinking everything
                voxels_List[num_voxels_transfered] = voxels_List[i];
                #pragma HLS dependence variable=voxels_List inter false
                num_voxels_transfered++;
            }

        }


        VoxelCentroid accumulated_voxel = {};
        //accumulate each II slot
        accumulate_voxels: for(int i = 0; i < num_targets; i++){
            #pragma HLS pipeline II = 1 // likely is value of 8 or 9 for fadd
            #pragma HLS loop_tripcount min=4 max=4 // just an estimate
            accumulated_voxel.sum_x += targets_List[i].value.sum_x;
            accumulated_voxel.sum_y += targets_List[i].value.sum_y;
            accumulated_voxel.sum_z += targets_List[i].value.sum_z;
            accumulated_voxel.sum_intensity += targets_List[i].value.sum_intensity;
            accumulated_voxel.count += targets_List[i].value.count;

#ifndef __SYNTHESIS__
            //std::cout << "Accumulation Result " << accumulated_voxel << std::endl;
#endif
        }

        // perform the division

        if (accumulated_voxel.count > 0) {
            PointCompressed pt;

            pt.x = accumulated_voxel.sum_x / accumulated_voxel.count;
            pt.y = accumulated_voxel.sum_y / accumulated_voxel.count;
            pt.z = accumulated_voxel.sum_z / accumulated_voxel.count;
            pt.intensity = accumulated_voxel.sum_intensity / accumulated_voxel.count;

#ifndef __SYNTHESIS__
            // std::cout << "Output Point: " << pt << std::endl;
#endif

            

            INTERFACE_t temp = *(INTERFACE_t*)(&pt); 

            //OutputCloud[actual_output_size] = temp;
            output_array_for_list[List_valid_count] = temp;
            List_valid_count++; // CAM table size increment
        }

        // change the filled list slots with the counted number of elements
        filled_List_slots = num_voxels_transfered;

    }

}

void store_centroids(HashEntry hash_voxels[NUM_TABLES][MAX_VOXELS_PER_BUCKET], INTERFACE_t OutputCloud[DownsamplingInputMaxSize], 
        size_t& actual_output_size, HashEntry voxels_CAM[VOXEL_CAM_SIZE], int& filled_CAM_slots, HashEntry voxels_List[VOXEL_LIST_SIZE], int& filled_List_slots){
    #pragma HLS inline off 
    // Pass 2: Iterate through the populated hash table and CAM.
    // For each valid entry, calculate the centroid and add it to the OutputCloud.

#ifndef __SYNTHESIS__
    // std::cout << "Inside store centroids function " << std::endl;
#endif

    // have an array to gather hash table values so that the writing out can be burst
    INTERFACE_t output_array[NUM_TABLES * MAX_VOXELS_PER_BUCKET];
    int hash_valid_count = 0;

    INTERFACE_t output_array_for_list[VOXEL_LIST_SIZE];

    process_hash_table(hash_voxels, output_array, hash_valid_count);

    // use previous array to gather List values so that the writing out can be burst
    int List_valid_count = 0; 

    process_voxel_list(filled_List_slots, voxels_List, output_array_for_list, List_valid_count);

    const int write_buckets_trip = MAX_VOXELS_PER_BUCKET;
    ds_write_buckets_outer_loop: for(int i = 0; i < hash_valid_count; i++){
        #pragma HLS pipeline II=1
        #pragma HLS loop_tripcount min=write_buckets_trip max=write_buckets_trip

        // if (actual_output_size >= output_capacity) {
        //     break; // Stop if output array is full. EDIT: Assume cannot get full. Valid assumption because we write to where we read, and downsampling always reduces number of points
        // }

        OutputCloud[actual_output_size] = output_array[i];
        actual_output_size++; // total output size increment

#ifndef __SYNTHESIS__

        PointCompressed pt = *(PointCompressed*)(&OutputCloud[i]);

        // for debug
        //  std::cout << "Hash Voxels " << "Num " << actual_output_size << " Output: "  << pt << std::endl;

        if((pt.x == maxF) && (pt.y == maxF) && (pt.z == maxF)){
            // continue, ignore this point generated by kdtree, TODO, redo kdtree generation for this example
            std::cout << "Hash Voxels: Error maxF Point in output!!" << std::endl;
            std::cout << " Output Hash Voxels Pt: (x, y, z, intensity): " << pt.x << " " << pt.y << " " << pt.z << " " << pt.intensity << std::endl;
        }

#endif
    }

    ds_write_voxel_list: for(int i = 0; i < List_valid_count; i++){
        #pragma HLS pipeline II=1
        #pragma HLS loop_tripcount min=VOXEL_LIST_SIZE max=VOXEL_LIST_SIZE

        OutputCloud[actual_output_size] = output_array_for_list[i];
        actual_output_size++; // total output size increment

#ifndef __SYNTHESIS__

        PointCompressed pt = *(PointCompressed*)(&OutputCloud[i + hash_valid_count]);

        // debug output
        // std::cout << "Voxel List Output: " << pt << std::endl;

        if((pt.x == maxF) && (pt.y == maxF) && (pt.z == maxF)){
            // continue, ignore this point generated by kdtree, TODO, redo kdtree generation for this example
            std::cout << "Voxel CAM: Error maxF Point in output!!" << std::endl;
            std::cout << " Output Hash Voxels Pt: (x, y, z, intensity): " << pt.x << " " << pt.y << " " << pt.z << " " << pt.intensity << std::endl;
        }
#endif
    }

}


void apply_voxel_grid_filter( 
    INTERFACE_t InputCloud[DownsamplingInputMaxSize], // Pointer to the first element of the input point cloud array
    const size_t input_size,                  // Number of points in the InputCloud
    INTERFACE_t OutputCloud[DownsamplingInputMaxSize],      // Pointer to the first element of the output point cloud array
    size_t& output_capacity,             // Maximum capacity of the OutputCloud array -- EDIT: change meaning to output size instead 
    const float leaf_x,                       // Voxel dimension along the X-axis
    const float leaf_y,                       // Voxel dimension along the Y-axis
    const float leaf_z,                       // Voxel dimension along the Z-axis
    INTERFACE_t DebugPort[DownsamplingInputMaxSize] // Debug Port
    )
{
    #pragma HLS inline off

    int stop_par_value = 0;

    size_t actual_output_size = 0; // Initialize actual output size to zero

    int debug_port_index = 0;

    int collision_count = 0;
    int lost_points = 0;

    // Basic checks for valid input parameters. If any check fails, return early.
    if (input_size == 0 || leaf_x <= 0.0f || leaf_y <= 0.0f || leaf_z <= 0.0f) {

#ifndef __SYNTHESIS__
        std::cout << "Downsample Input Parameter Check Fails!" << std::endl;
        std::cout << "input_size: " << input_size << ", output_capacity: " << output_capacity << ", leaf_x: " << leaf_x << ", leaf_y: " << leaf_y << ", leaf_z: " << leaf_z << std::endl;
#endif
        return; // No points to process, no space in output, or invalid leaf dimensions.
    }

#ifndef __SYNTHESIS__
        // std::cout << "input_size: " << input_size << ", output_capacity: " << output_capacity << ", leaf_x: " << leaf_x << ", leaf_y: " << leaf_y << ", leaf_z: " << leaf_z << std::endl;
#endif

    HashEntry hash_voxels_A[NUM_TABLES][MAX_VOXELS_PER_BUCKET];
    HashEntry hash_voxels_B[NUM_TABLES][MAX_VOXELS_PER_BUCKET];
    #pragma HLS array_partition variable=hash_voxels_A type=complete dim=1
    #pragma HLS array_partition variable=hash_voxels_B type=complete dim=1

    init_zero_tab: for(int tab = 0; tab < NUM_TABLES; tab++){
        #pragma HLS unroll
        init_zero_voxels: for(int vox = 0; vox < MAX_VOXELS_PER_BUCKET; vox++){
            #pragma HLS pipeline II = 1
            hash_voxels_A[tab][vox].valid = 0;
            hash_voxels_A[tab][vox].key = 0;
            hash_voxels_B[tab][vox].valid = 0;
            hash_voxels_B[tab][vox].key = 0;
        }

    }

    int filled_CAM_slots_A = 0;
    int filled_CAM_slots_B = 0;
    HashEntry voxels_CAM_A[VOXEL_CAM_SIZE];
    HashEntry voxels_CAM_B[VOXEL_CAM_SIZE];
    #pragma HLS array_partition variable=voxels_CAM_A type=complete dim=0
    #pragma HLS array_partition variable=voxels_CAM_B type=complete dim=0

    init_zero_voxels_cam: for(int vox = 0; vox < VOXEL_CAM_SIZE; vox++){
        #pragma HLS unroll
        voxels_CAM_A[vox].valid = 0;
        voxels_CAM_A[vox].key = 0;
        voxels_CAM_B[vox].valid = 0;
        voxels_CAM_B[vox].key = 0;
    }

    int filled_List_slots_A = 0;
    int filled_List_slots_B = 0;
    HashEntry voxels_List_A[VOXEL_LIST_SIZE];
    HashEntry voxels_List_B[VOXEL_LIST_SIZE];

    init_zero_voxels_list: for(int vox = 0; vox < VOXEL_LIST_SIZE; vox++){
        #pragma HLS pipeline II = 1
        voxels_List_A[vox].valid = 0;
        voxels_List_A[vox].key = 0;
        voxels_List_B[vox].valid = 0;
        voxels_List_B[vox].key = 0;
    }


    PointCompressed point_bucket_A[BUCKET_SIZE];
    PointCompressed point_bucket_B[BUCKET_SIZE];

    // Iterate through input points in each bucket and assign them to their respective voxels.
    // For each point, calculate its voxel index and update the corresponding VoxelCentroid.

    constexpr int outer_loop_trip = 303000/4096;
    
    int pingpong = 0;

    load_bucket_function(InputCloud, 0 /*bkt*/, stop_par_value, point_bucket_A);


    load_bucket_function(InputCloud, BUCKET_SIZE /*bkt*/, stop_par_value, point_bucket_B);
    process_points(0 /*bkt*/, stop_par_value, input_size, point_bucket_A, 
        leaf_x, leaf_y, leaf_z, hash_voxels_A, voxels_CAM_A, filled_CAM_slots_A, voxels_List_A, filled_List_slots_A, collision_count, lost_points
#if DS_HW_DEBUG_OUTPUT
        , DebugPort , debug_port_index 
 #endif
        );

    int prev_bkt = BUCKET_SIZE;


    ds_bucket_outer_loop: for(int bkt = BUCKET_SIZE*2; bkt < input_size; bkt+= BUCKET_SIZE){
        #pragma HLS loop_tripcount min=outer_loop_trip max=outer_loop_trip
        if(pingpong == 0){

            load_bucket_function(InputCloud, bkt, stop_par_value, point_bucket_A);

            process_points(prev_bkt, stop_par_value, input_size, point_bucket_B, 
                leaf_x, leaf_y, leaf_z, hash_voxels_B, voxels_CAM_B, filled_CAM_slots_B, voxels_List_B, filled_List_slots_B, collision_count, lost_points
#if DS_HW_DEBUG_OUTPUT
                , DebugPort , debug_port_index 
 #endif
                );

            store_centroids(hash_voxels_A, OutputCloud, actual_output_size, voxels_CAM_A, filled_CAM_slots_A, voxels_List_A, filled_List_slots_A);

            prev_bkt = bkt;
            pingpong = 1;

        } else { 
            // pingpong == 1
            load_bucket_function(InputCloud, bkt, stop_par_value, point_bucket_B);

            process_points(prev_bkt, stop_par_value, input_size, point_bucket_A, 
                leaf_x, leaf_y, leaf_z, hash_voxels_A, voxels_CAM_A, filled_CAM_slots_A, voxels_List_A, filled_List_slots_A, collision_count, lost_points
#if DS_HW_DEBUG_OUTPUT
                , DebugPort , debug_port_index 
 #endif
                );

            store_centroids(hash_voxels_B, OutputCloud, actual_output_size, voxels_CAM_B, filled_CAM_slots_B, voxels_List_B, filled_List_slots_B);

            prev_bkt = bkt;
            pingpong = 0;
        }
    }
    if(pingpong == 0){

        process_points(prev_bkt, stop_par_value, input_size, point_bucket_B, 
            leaf_x, leaf_y, leaf_z, hash_voxels_B, voxels_CAM_B, filled_CAM_slots_B, voxels_List_B, filled_List_slots_B, collision_count, lost_points
#if DS_HW_DEBUG_OUTPUT
                , DebugPort , debug_port_index 
 #endif
                );
        store_centroids(hash_voxels_A, OutputCloud, actual_output_size, voxels_CAM_A, filled_CAM_slots_A, voxels_List_A, filled_List_slots_A);

        store_centroids(hash_voxels_B, OutputCloud, actual_output_size, voxels_CAM_B, filled_CAM_slots_B, voxels_List_B, filled_List_slots_B);
    } else {
        // pingpong == 1

        process_points(prev_bkt, stop_par_value, input_size, point_bucket_A, 
            leaf_x, leaf_y, leaf_z, hash_voxels_A, voxels_CAM_A, filled_CAM_slots_A, voxels_List_A, filled_List_slots_A, collision_count, lost_points
#if DS_HW_DEBUG_OUTPUT
                , DebugPort , debug_port_index 
 #endif
                );
        store_centroids(hash_voxels_B, OutputCloud, actual_output_size, voxels_CAM_B, filled_CAM_slots_B, voxels_List_B, filled_List_slots_B);

        store_centroids(hash_voxels_A, OutputCloud, actual_output_size, voxels_CAM_A, filled_CAM_slots_A, voxels_List_A, filled_List_slots_A);
    }




// #ifndef __SYNTHESIS__ // put this code after store centroid for it to work
//         if(0){
//             std::cout << std::endl << "Writing voxel outputs out for this bucket!" << std::endl;

//             // calculate the percent occupancy of the hash table
//             int count[NUM_TABLES] = {0};
//             for (int outer = 0; outer < NUM_TABLES; outer++){
//                 for(int iter = 0; iter < MAX_VOXELS_PER_BUCKET; iter++){
//                     if(hash_voxels[outer][iter].valid){
//                         count[outer]++;
//                     } 
//                 }
//             }
//             for (int outer = 0; outer < NUM_TABLES; outer++){
//                 std::cout << "Hash table occupancy rate: " << count[outer] << " / " << MAX_VOXELS_PER_BUCKET << std::endl; 
//             }

//             // calculate the percent occupancy of the CAM
//             int CAM_count = 0;
//             for(int iter = 0; iter < VOXEL_CAM_SIZE; iter++){
//                 if(voxels_CAM[iter].valid){
//                     CAM_count++;
//                 } 
//             }
//             std::cout << "CAM occupancy rate: " << CAM_count << " / " << VOXEL_CAM_SIZE << std::endl; 

//             std::cout << "Collision Count: " << collision_count << " Lost Points: " << lost_points << std::endl;

//             collision_count = 0;
//             lost_points = 0;
//         }
// #endif



    // Update the output size to reflect the number of points after downsampling.
    output_capacity = actual_output_size;

}
