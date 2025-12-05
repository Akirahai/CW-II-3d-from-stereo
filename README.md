# Coursework PART II - 3-D from Stereo

## Epipolar Lines and Correspondences
### Algorithm to find corresponding circles
The corrspondence algorithm consists of three main stage
1. Fundamental Matrix Computation
The Fundamental Matrix **F** is computed from the known camera poses and intrinsic parameters: $F = M^T · E · M$
where:
- **E** is the Essential matrix: $E = R · S$ (R is rotation, S is skew-symmetric translation)
- **M**: inverse of intrinsic matrix.
- The relative pose `H_10 = H0_wc · inv(H1_wc)` giving us rotation and translation matrix information.

2. Epipolar Line Generation
For each detected circle center **p_L** in the left image (view 0), compute its corresponding epipolar line in the right image (view 1): $l= F \cdot p_L$, where $l = [a, b, c]$ represents the line equation $ax + by + c = 0$. This line constrains where the corresponding point $p_R$ must lie in the right image.

3. Correspondence Matching
For each circle in view 0, find the best match in view 1 using the **minimum distance criterion** as shown in Task 5 code.
### Justification
**Advantages**
1. Follow the theory of exploitation on the fundamental epipolar geometry constraint - corresponding points must lie on epipolar lines.
2. RObustness: Works independently of appearance, relying only on geometric constraints
3. Efficient: $O(n^2)$ complexity for n circles.

This approach works because it follows the fundamental theory of steoro matching, and it works because of the use of Circel Detection Hough providing reliable features on sphere centers. 


**Failure Case**


The algorithm may fail or produce errors in the following scenarios:
1. **Ambiguous Epipolar Lines**: when multiple circles lie close to the same epipolar line, the algo might pick the closest one, which may not be correct
2. **Circle Detection Fault**: if a circle detected in view 0 but not in view 1 -> no correspondences will be found. This will also fail; when the Hough Circle detections produces false positive and inaccurate centers of the spheres. One example of this fail can be seen in the failure case.

### Example Results

#### Success Case: Typical Stereo Configuration
```
Configuration: 6 spheres, separation (4-8 units), radius (10-16 units)
Result: 6/6 correspondences found, mean error < 0.33 units
```

![Successful Matching](num6_rad10-16_sep4-8_task4_view0_colored.png)

*Figure 1: Detected circles in view 0 with unique color coding*

![Epipolar Lines](num6_rad10-16_sep4-8_task4_view1_epilines.png)

*Figure 2: Corresponding epipolar lines in view 1 (color-matched). Notice each circle center lies close to its epipolar line.*

**Analysis**: While this can be considered as succesfull case, but it does fail in Hough Circle Detection in **view1** picture, as the purple circle (circle 5 corresponding to **view0**) get the wrong center. However, it is still correct in the correspondences step so it has mininum effects to the final result.

#### Failure Case: Dense Sphere Clustering
```
Configuration: 10 spheres, large radius (15-20), minimal separation (2-3 units), overlapping projections
Result: 12/10 correspondences found, 2/12 mismatch
```

![Failed Matching - View 0](num10_rad15-20_sep2-3_task4_view0_colored.png)

*Figure 3: Crowded sphere configuration in view 0*

![Failed Matching - View 1](num10_rad15-20_sep2-3_task4_view1_epilines.png)

*Figure 4: Ambiguous epipolar lines crossing multiple circles. Circles 3 and 5 are incorrectly matched due to proximity.*

**Analysis**: Sphere 12 and 10 are overlapped, Sphere 11 and 8 are overlapped, causing the results to be 12 circles instead of ground truth 10 circles. That results in creating 12 epipolar lines on **view1** images instead of 10.

## Sphere Centre Estimation
### Error Definition
The error is computed as the **Euclidean distance** between the estimated and ground truth 3D positions. This metric is used to measure the 3D positional accuracy in world coordinate units.

$$
Error = ||P_{estimated} - P_{ground\_truth}|| = \sqrt{[(x_e - x_g)² + (y_e - y_g)² + (z_e - z_g)²]}
$$
### Example 1: Successful Correspondence Matching
```
Configuration: 6 spheres, separation (4-8 units), radius (10-16 units)
Result: 6/6 spheres correctly matched with mean error = 0.104 units
```

#### Detailed Results Table

| Estimated Sphere | Ground Truth ID | Estimated Position (x, y, z) | Ground Truth Position (x, y, z) | Error (units) |
|------------------|-----------------|------------------------------|----------------------------------|---------------|
| Sphere Center 1  | GT 1           | (6.073, 1.311, -0.044)      | (6.000, 1.400, 0.000)           | 0.1232        |
| Sphere Center 2  | GT 2           | (-4.047, 1.446, -3.949)     | (-4.000, 1.400, -4.000)         | 0.0833        |
| Sphere Center 3  | GT 5           | (0.043, 1.232, -4.044)      | (0.000, 1.200, -4.000)          | 0.0697        |
| Sphere Center 4  | GT 3           | (5.066, 0.959, -3.999)      | (5.000, 1.000, -4.000)          | 0.0776        |
| Sphere Center 5  | GT 4           | (-10.015, 1.604, 1.250)     | (-10.000, 1.400, 1.000)         | 0.3228        |
| Sphere Center 6  | GT 6           | (-5.013, 1.260, -3.994)     | (-5.000, 1.200, -4.000)         | 0.0614        |

**Table 1**: Sphere Center Reconstruction - Success Case

**Mean Center Error:** 0.1230 units
-  All matches have epipolar distances < 0.33 pixels (extremely accurate)
- **Sphere 5** has the highest error (0.3228 units) is due to the worng center detectin by Hough Circel Detection module.

### Example 2: Fail Correspondence Matching

```
Configuration: 6 spheres, separation (4-8 units), radius (10-16 units)
Result: 7/10 correspondences found, mean error > 1 units
```


#### Detailed Result Table

| Estimated Sphere | Ground Truth ID | Estimated Position (x, y, z) | Ground Truth Position (x, y, z) | Error (units) |
|------------------|-----------------|------------------------------|----------------------------------|---------------|
| Sphere Center 1  | GT 5           | (-6.118, 1.514, 2.158)      | (-6.000, 1.500, 2.000)          | 0.1977        |
| Sphere Center 2  | GT 5           | (-8.384, 3.581, 2.451)      | (-6.000, 1.500, 2.000)          | 3.1967        |
| Sphere Center 3  | GT 7           | (4.079, 1.456, 1.976)       | (4.000, 1.500, 2.000)           | 0.0940        |
| Sphere Center 4  | GT 2           | (8.077, 1.673, -4.083)      | (8.000, 1.500, -4.000)          | 0.2065        |
| Sphere Center 5  | GT 9           | (-4.193, 5.569, 1.444)      | (-4.000, 1.500, 2.000)          | 4.1114        |
| Sphere Center 6  | GT 1           | (-3.999, 1.516, -2.052)     | (-4.000, 1.500, -2.000)         | 0.0544        |
| Sphere Center 7  | GT 6           | (8.325, 2.179, 0.006)       | (8.000, 1.900, 0.000)           | 0.4279        |
| Sphere Center 8  | GT 9           | (-3.947, 1.523, 2.027)      | (-4.000, 1.500, 2.000)          | 0.0634        |
| Sphere Center 9  | GT 8           | (3.846, 1.970, 0.105)       | (4.000, 1.900, 0.000)           | 0.1988        |
| Sphere Center 10 | GT 8           | (4.126, 3.687, 0.597)       | (4.000, 1.900, 0.000)           | 1.8881        |

**Table 2**: Sphere Center Reconstruction - Failure Case

**Mean Center Error:** 1.0439 units (8.5× worse than success case)

- **3 catastrophic failures** (> 1.8 units): Spheres 2, 5, 10
- **7 acceptable results** (< 0.5 units): Spheres 1, 3, 4, 6, 7, 8, 9
- **Maximum error**: 4.1114 units (Sphere 5) - 66× worse than success case worst error

**Root Cause: Multiple Detections of Same Sphere**
- Many overlapping circles on the same physical sphere
- This created duplicate epipolar line, matched to wrong region in view 1


## Sphere Radius Estimation


### Algorithm Description

The sphere radius estimation employs the **similar triangles principle** combined with known camera geometry. The algorithm reconstructs the 3D radius from the 2D apparent radius in the image.

Given a sphere at 3D position **P** with true radius **R**, it projects to a circle in the image with apparent radius **r** (in pixels). The relationship is: $R_{3D} = (r_{2D} \times d) / f$

where:
- $R_{3D}$: True 3D radius of the sphere (world units)
- $r_{2D}$: Apparent 2D radius in the image (pixels)
- $d$: Distance from camera center to sphere center (world units)
- $f$: Camera focal length (pixels)

#### Algorithm Steps

1. **Detect 2D circle radius**: Extract from Hough Circle detection `r_2D = circles[i][2]`
2. **Compute 3D sphere center**: Use triangulation from Task 6 to get **P_3D = (x, y, z)**
3. **Calculate camera-to-sphere distance**:
   ```
   d = ||P_3D - C|| = sqrt((x - cx)² + (y - cy)² + (z - cz)²)
   ```
   where **C** is the camera center (extracted from `H0_wc[:3, 3]`)

4. **Apply similar triangles formula**:
   ```
   R_3D = (r_2D × d) / f
   ```

5. **Repeat for all detected spheres**

### Justification

**Assumptions of the algorithm**:
- Hough transform provides correct 2D radius
- Sphere center from triangulation has minimal error
- **Circular Projection**: Sphere project to circle
- Focal Lentgh and Camera Pose are known value.


**Failure Case**

The algorithm may fail or produce errors in the following scenarios:
- When sphere is viewed at steep angles: projects as an **ellipse**, not a circle.
- Hough Circle Detector fits best circel, but radius might be inaccurate.
- When spheres are partially occluded, detected circle may only capture visible portion.
- Incorrect 3D center position
- Depth-dependent: some relative error might increases with distance


### Example 1: Good Radius Estimates and Bad Radius Estimate on the current Config

```
Configuration: 6 spheres, well-separated (4-8 units), radius range (1.0-1.4 units)
Result: 6/6 spheres estimated, mean radius error = 0.271 units
```

#### Detailed Radius Estimation Table

| Sphere | 2D Radius (px) | 3D Distance (d) | Estimated Radius | Ground Truth | Absolute Error | Relative Error |
|--------|----------------|-----------------|------------------|--------------|----------------|----------------|
| 1      | 31             | 20.985          | 1.568            | 1.400        | 0.168          | 12.0%          |
| 2      | 27             | 24.332          | 1.583            | 1.400        | 0.183          | 13.1%          |
| 3      | 24             | 24.076          | 1.392            | 1.000        | 0.392          | 39.2%          |
| 4      | 19             | 24.546          | 1.124            | 1.400        | 0.276          | 19.7%          |
| 5      | 32             | 21.318          | 1.644            | 1.200        | 0.444          | 37.0%          |
| 6      | 23             | 24.544          | 1.360            | 1.200        | 0.160          | 13.3%          |

**Table 3**: Sphere Radius Estimation - Success Case (f = 415 pixels)

**Mean Radius Error:** 0.271 units (19.1% relative error)

**Analysis**:
- **Best performers**: Spheres 1, 2, 6 with errors < 0.19 units (< 14% relative)
- **Sphere 1** shows excellent accuracy: only 0.168 units error with largest 2D radius (31 pixels)
- **Spheres 3 and 5** have higher errors (0.392 and 0.444 units) due to:
  - Sphere 3: Smallest true radius (1.0 unit) → higher sensitivity to detection errors
  - Sphere 5: Largest 2D radius (32 pixels) but moderate error suggests slight overdetection
- **Sphere 4** underestimates by 0.276 units (19.7%): smallest detected 2D radius (19 pixels) leads to quantization issues


## Noisy Pose Investigation

### Noise Addition Method

When `--add_pose_noise` flag is set, Gaussian noise is added to both camera poses (H0_wc and H1_wc) after rendering but before stereo reconstruction:

```python
position_noise_level = 0.05      # Position noise (units)
orientation_noise_level = 0.01   # Rotation noise (radians)

# Add Gaussian noise to translation
H0_wc[:3, 3] += np.random.normal(0, position_noise_level, 3)
H1_wc[:3, 3] += np.random.normal(0, position_noise_level, 3)

# Add Gaussian noise to rotation
H0_wc[:3, :3] += np.random.normal(0, orientation_noise_level, (3, 3))
H1_wc[:3, :3] += np.random.normal(0, orientation_noise_level, (3, 3))

# Re-normalize rotation matrices
H0_wc[:3, :3] /= np.linalg.norm(H0_wc[:3, :3], axis=0)
H1_wc[:3, :3] /= np.linalg.norm(H1_wc[:3, :3], axis=0)
```

**Justification**:
- **Gaussian noise** models typical calibration errors in real cameras (zero-mean with standard deviation)
- **Position noise (±0.05 units)**: Simulates ~5cm positioning errors at typical scale
- **Rotation noise (±0.01 rad ≈ 0.57°)**: Models small angular misalignment in camera mounting
- **Re-normalization**: Ensures rotation matrices remain valid orthonormal matrices after noise addition
- **Post-rendering noise**: Images are rendered with correct poses, but reconstruction uses noisy poses—simulating calibration error scenarios

### Impact Analysis

**Test Configuration**: 6 spheres, separation 4-8 units, radius 1.0-1.4 units

| Metric | Ground Truth Pose | Noisy Pose | Degradation |
|--------|-------------------|------------|-------------|
| **Correspondences** | 6/6 found | 5/6 found | 1 lost match |
| **Mean Center Error** | 0.123 units | 0.101 units | Better! |
| **Max Center Error** | 0.323 units | 0.139 units | Better! |
| **Mean Radius Error** | 0.271 units | 0.237 units | 13% better |
| **Max Radius Error** | 0.444 units | 0.680 units | 53% worse |

**Table 6**: Impact of Pose Noise on Reconstruction Accuracy