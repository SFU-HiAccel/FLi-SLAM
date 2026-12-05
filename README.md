# FLi-SLAM

### <u>F</u>PGA-based algorithm/hardware codesign for the entire point-to-feature based iterative closest point (ICP) registration process in 3D <u>Li</u>DAR <u>SLAM</u>


FLi-SLAM is an <b>F</b>PGA-based algorithm and hardware codesign for the complete point-to-feature based iterative closest point (ICP) registration process used in 3D <b>Li</b>DAR <b>SLAM</b>. To overcome major performance bottlenecks, this project implements a fully pipelined approximate KDTree on chip with delayed processing to maximize data reuse, an accuracy-preserving KNN pruning algorithm, and a high-throughput exact KNN hardware design. It also optimizes the point-to-feature calculations by introducing a specialized hardware codesign for the complex QR and Eigen decomposition modules.

Evaluated using the open-source LIO-SAM LiDAR datasets on the AMD/Xilinx ZCU102 embedded FPGA board, FLi-SLAM achieves a 56.4x speedup over a quad-core ARM A53 CPU and a 22.9x speedup over an NVIDIA Jetson Orin Nano GPU.

Additionally, to alleviate the point cloud downsampling pre-processing bottleneck, we couple FLi-SLAM with a dedicated voxel grid downsampling accelerator featuring a novel tiling strategy on the CPU and stall-free cuckoo hashing on the FPGA. For the downsampling stage specifically, our heterogeneous architecture achieves up to a 3.2x speedup over the software baseline.

<div align="center">
<img src="./Assets/fli-slam-overall.png" alt="FLi-SLAM Diagram" width="500">
</div>
<div align="center">

### FLi-SLAM Overall Diagram

</div>

<div align="center">
<img src="./Assets/Downsampling Diagram.png" alt="Downsampling Diagram" width="500">
</div>
<div align="center">

### FLi-SLAM Downsampling Module

</div>

## System Requirements


- **AMD/Xilinx Tools**: FLi-SLAM is designed to be built with Vitis & Vivado 2023.2 and run on a ZCU102 FPGA (xczu9eg-ffvb1156-2-e). 
- **Pynq**: FLi-SLAM has been extensively tested with [Pynq](https://www.pynq.io/) 2.5.
- **OS**: FLi-SLAM was designed on 64-bit Ubuntu 18.04.2 LTS. 
- **SLAM Framework**: Design can be integrated with [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM) (commit hash: 0be1fbe)

## File Structure

The basic file structure of this repo is as follows. [lidar_slam_hw.cpp](lidar_slam_hw.cpp) contains the top level HLS file for this project. [lidar_downsample_hw.hpp](lidar_downsample_hw.hpp) contains the downsampling module. The majority of the HLS code for each module is contained in [hls_code](hls_code). The [QR_algo](QR_algo), [LM_Opt_MM](LM_Opt_MM), [Eigen_Decomp_algo](Eigen_Decomp_algo), [linear_least_squares](linear_least_squares) and [Backsub_algo](Backsub_algo) are independent folders that each solve a linear algebra kernel, and they come with their own testbench.

## 🚀 How to Build & Run

Instructions to test design and run place and route.

### For registration testing:

1. `git clone https://github.com/SFU-HiAccel/FLi-SLAM.git`
2. in [lidar_slam.hpp](lidar_slam.hpp) change line 48 to:
    * `#define TB_DOWNSAMPLE_ONLY 0`
3. in [testbench.cpp](testbench.cpp) change line 553 to:
    * `const std::string DEFAULT_PATH = "dataset/";` -> the full/absoluate path to FLi-SLAM/dataset/
4. in [run_hls.tcl](run_hls.tcl) line 28:
    * `set sim_opt 0` -> to run csim
    * `set sim_opt 2` -> to run csynth
    * `set sim_opt 3` -> to run cosim
    * `set sim_opt 4` -> to run full place and route for bitstream
5. If running cosim:
    * in [cosim_en.hpp](cosim_en.hpp) change line 3 to `#define COSIM 1`
    * the output waveform can be found at `build_project_files.prj/solution1/sim/verilog/lidar_slam_hw.wdb`
6. Run `vitis_hls -f run_hls.tcl`


### For downsampling testing:

1. in [lidar_slam.hpp](lidar_slam.hpp) change line 48 to:
    * `#define TB_DOWNSAMPLE_ONLY 1`
2. in [testbench.cpp](testbench.cpp) change line 218 to:
    * `const std::string DEFAULT_DS_PATH = "dataset/downsampling/";` -> the full/absolute path to FLi-SLAM/dataset/downsampling/
3. Set `sim_opt` in the relevant Tcl file.
    * `set sim_opt 0` in [run_hls.tcl](run_hls.tcl) -> to run csim
    * `set sim_opt 2` in [ds_run_hls.tcl](ds_run_hls.tcl) -> to run csynth
4. If running cosim:
    * in [cosim_en.hpp](cosim_en.hpp) change line 3 to `#define COSIM 1`
    * use the run_hls.tcl file with sim_opt 3, with TB_DOWNSAMPLE_ONLY 1 set properly 
5. Run `vitis_hls -f run_hls.tcl` for csim or cosim, or `vitis_hls -f ds_run_hls.tcl` for csynth.

Use the registration flow to generate the bitstream. The inclusion of the downsampling module can be configured in the lidar_slam.hpp file.

After the bitstream generation is complete, a folder with the vivado project will be generated in the [vivado_builds](vivado_builds) folder. An example of such path is provided below.  

```
vivado_builds/20260328_144904_4096_4_28_2_1_1_6_8_250MHz_b234914/lidar_slam_hls
```
Note that the date, build configurations and git hash may vary with your build. Inside the above folder, you may rerun this bitstream packaging script to see resource utilization information.

```
sh wrap_bitstream_file.sh 
```
The final bitstream is located within a zip file. Copy and extract this zip file on the ZCU102. To do a basic bitstream test on the ZCU102 for registration, change the `bit_path_curr` in [pynq_testbench/testbench.py](pynq_testbench/testbench.py) to point to your bitstream *.bit file, then execute the program with `python3 testbench.py` from `pynq_testbench/`

For downsampling, in [pynq_testbench/downsample_tb.py](pynq_testbench/downsample_tb.py) modify `bit_path_curr` to point to your bitstream. Then change `folder_path` in the main execution block to point to the absolute path to `pynq_testbench/Downsample_Inputs/single_sample_garden_ds780/`. Then run `python3 downsample_tb.py`. Note for the downsample_tb, two mismatches for surface points are expected, and only the surface or corner points will be downsampled during each run.


## Bitstream

A 250MHz bitstream (registration + downsampling) can be found in the [bitstream](bitstream) folder.

## Configuration

The parallelism and data precision can be tuned in the [lidar_slam.hpp](lidar_slam.hpp) file.

Registration Parameters

- **BUCKET_SIZE**: size of KNN search buckets
- **CorKNNqPointSize**: corner points KNN parallelism
- **SurKNNqPointSize**: surface points KNN parallelism
- **SP_SEP**: surface pruning separation, i.e. number of pruning bounding boxes in surface processor, SP_SEP needs to be factor of SurKNNqPointSize 
- **CorKNN_II**: II of corner KNN module
- **SurKNN_II**: II of surface KNN module
- **CORNER_PRUNE_PAR_FACTOR**: hardware parallelism in KNN pruning for corner points
- **SURFACE_PRUNE_PAR_FACTOR**: hardware parallelism in KNN pruning for surface points 
- **knn_dist_t**: precision of KNN distance computation (default: half)
- **KNN_INT_COMPARE_t**: bitwidth of KNN distance computation, needs to match precision bitwidth (default: 16)
- **corner_opt_t**: precision of corner coefficient calculation (default: float)
- **surface_opt_t**: precision of surface coefficient calculation (default: float)

Downsampling Parameters

- **INCLUDE_DOWNSAMPLING**: flag to include downsampling module
- **NUM_TABLES**: number of hash tables for cuckoo hashing
- **BIT_SPLICE_BITWIDTH**: number of bits to use from (x, y, z) to use in hash input
- **MAX_VOXELS_PER_BUCKET**: number of elements in each hash table
- **VOXEL_LIST_SIZE**: size of overflow list for hash module


The inclusion of the downsampling module is optional, and utilizes about 8-10% of total FPGA resources (depending on PnR strategy). If excluded, the registration kernel can be implemented with slightly higher parallelism and/or frequency.

Using half precision computation for the KNN distance calculation can save about 6-7% resources (LUT & FFs) with negligible accuracy loss in the end to end SLAM. Quantized distance computation essentially saves enough resources to add the downsampling module for free.

## Integrate and Run in LIO-SAM for ZCU102

To integrate FLi-SLAM into LIO-SAM and run it on the ZCU102 (with installed Pynq 2.5 image), first clone [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM) and this repository onto the ZCU102.
Then copy the contents of the [Integration](Integration) folder (binaryFileHandler.h, hw_driver.hpp, kdtree.hpp, points.hpp and mapOptmization.cpp) into the src directory of LIO-SAM. Recompile LIO-SAM with `catkin_make -j1`. The overwritten mapOptmization.cpp will contain functions to call the FPGA kernel.

Inside the mapOptmization.cpp constructor configure whether the registration or downsampling FPGA kernel should be utilized.

```
useFPGA = true;
```
Modify the this (above line) whether to use the FPGA kernel or the CPU for registration.

```
useFPGA_DS= true;
```

Modify the this (above line) whether to use the FPGA kernel or the CPU for downsampling.

Before running LIO-SAM, load the bitstream and wait for the FPGA execute instructions with the [polling_hw.py](pynq_testbench/polling_hw.py) program. Create `/dev/shm/binary_inputs` as the user running LIO-SAM with `mkdir -p /dev/shm/binary_inputs`.

First configure variable "bit_path_curr" inside polling_hw.py to point to the compiled bitstream (.bit file). Then in a separate terminal window (keep this running whilst running LIO-SAM) run the program:

```
python3 polling_hw.py
```

Finally, run LIO-SAM with their instructions. Note, to save output trajectory in TUM format, set `saveTrajectory` to `true` and `saveTrajectoryResult` to the output path under `lio_sam` in LIO-SAM's `config/params.yaml`. The integration already incorporates the TUM export changes from [this LVI-SAM pull request](https://github.com/TixiaoShan/LVI-SAM/pull/58/changes/50b2803671986760a5916c44560cae6ad68fc03b).




# Publication

If you use FLi-SLAM or find our work helpful in your research, please consider citing our work. The citation is as follows:

```
@inproceedings{xue2026flislam,
  author    = {Xue, Zhong Jia and Lu, Alec and Fang, Zhenman},
  title     = {{FLi-SLAM}: Algorithm Hardware Codesign for Iterative Closest Point Registration in {3D} {LiDAR} {SLAM}},
  booktitle = {2026 International Conference on Field-Programmable Technology (FPT)},
  year      = {2026},
  address   = {Honolulu, HI, USA},
  note      = {Accepted for publication}
}
```

Also please consider citing LIO-SAM, as our work is based on their work:

```
@inproceedings{liosam2020shan,
  title={LIO-SAM: Tightly-coupled Lidar Inertial Odometry via Smoothing and Mapping},
  author={Shan, Tixiao and Englot, Brendan and Meyers, Drew and Wang, Wei and Ratti, Carlo and Rus Daniela},
  booktitle={IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)},
  pages={5135-5142},
  year={2020},
  organization={IEEE}
}
```


