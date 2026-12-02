# Code repository for KLPJOA002 UCT final year project
## File Structure

**FILE STRUCTURE**

## Capture

The capture pipeline uses the intel realsense SDK to capture RGB and Depth recordings from an Intel RealSense D456. It is run using the given run script. The capture stage also recordes positions and IDs of decoded April Tags.

usage: 
**DESCRIBE USAGE HERE**

Outputs:
**DESCRIBE WHAT IS OUTPUT**

## Processing
### Crop
The cropping stage is built up using python
The cropping stage reads in pointclouds produced by the capture stage, and automatically crops each point cloud to the region bounded by four detected April tags.

usage: 
**DESCRIBE USAGE HERE**

Outputs:
**DESCRIBE WHAT IS OUTPUT**

### Fusion

The fusion stage is built up using c++
This stage combines the cropped point clouds and alignes them, then fuses them into a single point cloud. This stage uses FPFH+RANSAC, Camera tilting mechanism geometry, April tag location and IMU gravity vector for coarse alignemgnt, and then point to plane ICP for refignment.
Fusion works by weighting each point, applying a cridded height field or voxel grid, averaging points, outlier removal and then smoothing.

usage: 
**DESCRIBE USAGE HERE**

Outputs:
**DESCRIBE WHAT IS OUTPUT**

### Rugosity Evaluation

The evaluation stage uses python to evaluate the resulting rugosity.
This stage accepts a point cloud, performs detrending and then evaluates the resulting variation in the spread of the heights to determine the rugosity. It also reports other metrics including spectral analysis and othrs

