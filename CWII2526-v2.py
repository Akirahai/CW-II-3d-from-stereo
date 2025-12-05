'''
Department of Computer Science, University of Bristol
COMS30030: Image Processing and Computer Vision

3-D from Stereo: Coursework Part 2
3-D simulator

Andrew Calway andrew@cs.bris.ac.uk
'''

import cv2
import open3d as o3d
import matplotlib.pyplot as plt
import numpy as np
import math
import random
import argparse
import os

'''
Interaction menu:
P  : Take a screen capture.
D  : Take a depth capture.

Official doc on visualisation interactions:
http://www.open3d.org/docs/latest/tutorial/Basic/visualization.html
'''

def transform_points(points, H):
    '''
    transform list of 3-D points using 4x4 coordinate transformation matrix H
    converts points to homogeneous coordinates prior to matrix multiplication
    
    input:
      points: Nx3 matrix with each row being a 3-D point
      H: 4x4 transformation matrix
    
    return:
      new_points: Nx3 matrix with each row being a 3-D point
    '''
    # compute pt_w = H * pt_c
    n,m = points.shape
    if m == 4:
        new_points = points
    else:
        new_points = np.concatenate([points, np.ones((n,1))], axis=1)
    new_points = H.dot(new_points.transpose())
    new_points = new_points / new_points[3,:]
    new_points = new_points[:3,:].transpose()
    return new_points

def check_dup_locations(y, z, loc_list):
    for (loc_y, loc_z) in loc_list:
        if loc_y == y and loc_z == z:
            return True


# print("here", flush=True)
if __name__ == '__main__': 

    ####################################
    ### Take command line arguments ####
    ####################################

    parser = argparse.ArgumentParser()
    parser.add_argument('--num', dest='num', type=int, default=6, 
                        help='number of spheres')    
    parser.add_argument('--sph_rad_min', dest='sph_rad_min', type=int, default=10, 
                        help='min sphere  radius x10')
    parser.add_argument('--sph_rad_max', dest='sph_rad_max', type=int, default=16, 
                        help='max sphere  radius x10')
    parser.add_argument('--sph_sep_min', dest='sph_sep_min', type=int, default=4, 
                       help='min sphere  separation')
    parser.add_argument('--sph_sep_max', dest='sph_sep_max', type=int, default=8, 
                       help='max sphere  separation')
    parser.add_argument('--display_centre', dest='bCentre', action='store_true',
                        help='open up another visualiser to visualise centres')
    parser.add_argument('--coords', dest='bCoords', action='store_true')
    parser.add_argument('--add_pose_noise', dest='bPoseNoise', action='store_true', 
                        help='add noise to camera poses for Task 10')

    args = parser.parse_args()

    if args.num<=0:
        print('invalidnumber of spheres')
        exit()

    if args.sph_rad_min>=args.sph_rad_max or args.sph_rad_min<=0:
        print('invalid max and min sphere radii')
        exit()
    	
    if args.sph_sep_min>=args.sph_sep_max or args.sph_sep_min<=0:
        print('invalid max and min sphere separation')
        exit()

    prefix_str = f'num{args.num}_rad{args.sph_rad_min}-{args.sph_rad_max}_sep{args.sph_sep_min}-{args.sph_sep_max}'
	
    if args.bPoseNoise:
        prefix_str = 'posenoise/' + prefix_str
        os.makedirs('posenoise', exist_ok=True)
    ####################################
    #### Setup objects in the scene ####
    ####################################

    # create plane to hold all spheres
    h, w = 24, 12
    # place the support plane on the x-z plane
    box_mesh=o3d.geometry.TriangleMesh.create_box(width=h,height=0.05,depth=w)
    box_H=np.array(
                 [[1, 0, 0, -h/2],
                  [0, 1, 0, -0.05],
                  [0, 0, 1, -w/2],
                  [0, 0, 0, 1]]
                )
    box_rgb = [0.7, 0.7, 0.7]
    name_list = ['plane']
    mesh_list, H_list, RGB_list = [box_mesh], [box_H], [box_rgb]

    # create spheres
    prev_loc = []
    GT_cents, GT_rads = [], []
    for i in range(args.num):
        # add sphere name
        name_list.append(f'sphere_{i}')

        # create sphere with random radius
        size = random.randrange(args.sph_rad_min, args.sph_rad_max, 2)/10
        sph_mesh=o3d.geometry.TriangleMesh.create_sphere(radius=size)
        mesh_list.append(sph_mesh)
        RGB_list.append([0., 0.5, 0.5])

        # create random sphere location
        step = random.randrange(int(args.sph_sep_min),int(args.sph_sep_max),1)
        x = random.randrange(int(-h/2+2), int(h/2-2), step)
        z = random.randrange(int(-w/2+2), int(w/2-2), step)
        while check_dup_locations(x, z, prev_loc):
            x = random.randrange(int(-h/2+2), int(h/2-2), step)
            z = random.randrange(int(-w/2+2), int(w/2-2), step)
        prev_loc.append((x, z))

        GT_cents.append(np.array([x, size, z, 1.]))
        GT_rads.append(size)
        sph_H = np.array(
                    [[1, 0, 0, x],
                     [0, 1, 0, size],
                     [0, 0, 1, z],
                     [0, 0, 0, 1]]
                )
        H_list.append(sph_H)

    # arrange plane and sphere in the space
    obj_meshes = []
    for (mesh, H, rgb) in zip(mesh_list, H_list, RGB_list):
        # apply location
        mesh.vertices = o3d.utility.Vector3dVector(
            transform_points(np.asarray(mesh.vertices), H)
        )
        # paint meshes in uniform colours here
        mesh.paint_uniform_color(rgb)
        mesh.compute_vertex_normals()
        obj_meshes.append(mesh)

    # add optional coordinate system
    if args.bCoords:
        coord_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=1., origin=[0, 0, 0])
        obj_meshes = obj_meshes+[coord_frame]
        RGB_list.append([1., 1., 1.])
        name_list.append('coords')


    ###################################
    #### Setup camera orientations ####
    ###################################

    # set camera pose (world to camera)
    # # camera init 
    # # placed at the world origin, and looking at z-positive direction, 
    # # x-positive to right, y-positive to down
    # H_init = np.eye(4)      
    # print(H_init)

    # camera_0 (world to camera)
    theta = np.pi * (45*5+random.uniform(-5, 5))/180.
    H0_wc = np.array(
                [[1,            0,              0,  0],
                [0, np.cos(theta), -np.sin(theta),  0], 
                [0, np.sin(theta),  np.cos(theta), 20], 
                [0, 0, 0, 1]]
            )

    # camera_1 (world to camera)
    theta = np.pi * (80+random.uniform(-10, 10))/180.
    H1_0 = np.array(
                [[np.cos(theta),  0, np.sin(theta), 0],
                 [0,              1, 0,             0],
                 [-np.sin(theta), 0, np.cos(theta), 0],
                 [0, 0, 0, 1]]
            )
    theta = np.pi * (45*5+random.uniform(-5, 5))/180.
    H1_1 = np.array(
                [[1, 0,            0,              0],
                [0, np.cos(theta), -np.sin(theta), -4],
                [0, np.sin(theta), np.cos(theta),  20],
                [0, 0, 0, 1]]
            )
    H1_wc = np.matmul(H1_1, H1_0)
    render_list = [(H0_wc, f'{prefix_str}_view0.png', f'{prefix_str}_depth0.png'), 
                   (H1_wc, f'{prefix_str}_view1.png', f'{prefix_str}_depth1.png')]

#####################################################
    # NOTE: This section relates to rendering scenes in Open3D, details are not
    # critical to understanding the lab, but feel free to read Open3D docs
    # to understand how it works.
    
    # set up camera intrinsic matrix needed for rendering in Open3D
    img_width=640
    img_height=480
    f=415 # focal length
    # image centre in pixel coordinates
    ox=img_width/2-0.5 
    oy=img_height/2-0.5
    K = o3d.camera.PinholeCameraIntrinsic(img_width,img_height,f,f,ox,oy)

    # Rendering RGB-D frames given camera poses
    # create visualiser and get rendered views
    cam = o3d.camera.PinholeCameraParameters()
    cam.intrinsic = K
    vis = o3d.visualization.Visualizer()
    vis.create_window(width=img_width, height=img_height, left=0, top=0)
    for m in obj_meshes:
        vis.add_geometry(m)
    ctr = vis.get_view_control()
    for (H_wc, name, dname) in render_list:
        cam.extrinsic = H_wc
        ctr.convert_from_pinhole_camera_parameters(cam,True)
        vis.poll_events()
        vis.update_renderer()
        vis.capture_screen_image(name, True)
        vis.capture_depth_image(dname, True)
    # vis.run()
    vis.destroy_window()
##################################################

    # load in the images for post processings
    img0 = cv2.imread(f'{prefix_str}_view0.png', -1)
    dep0 = cv2.imread(f'{prefix_str}_depth0.png', -1)
    img1 = cv2.imread(f'{prefix_str}_view1.png', -1)
    dep1 = cv2.imread(f'{prefix_str}_depth1.png', -1)

    # visualise sphere centres
    pcd_GTcents = o3d.geometry.PointCloud()
    pcd_GTcents.points = o3d.utility.Vector3dVector(np.array(GT_cents)[:, :3])
    pcd_GTcents.paint_uniform_color([1., 0., 0.])
    if args.bCentre:
        vis = o3d.visualization.Visualizer()
        vis.create_window(width=640, height=480, left=0, top=0)
        for m in [obj_meshes[0], pcd_GTcents]:
            vis.add_geometry(m)
        # vis.run()
        vis.destroy_window()

    ###################################
    '''
    Task 10: Investigate impact of noise added to relative pose

    Write your code here:
    '''
    ###################################

    # Implement Task 10 here to add noise to images if args.bNoise is set
    if args.bPoseNoise:
        # Add noise to position and orientation in H0_wc and H1_wc
        position_noise_level = 0.05  # Adjust position noise level as needed
        orientation_noise_level = 0.01  # Adjust orientation noise level as needed
        translation_noise0 = np.random.normal(0, position_noise_level, 3)
        translation_noise1 = np.random.normal(0, position_noise_level, 3)
        rotation_noise0 = np.random.normal(0, orientation_noise_level, (3, 3))
        rotation_noise1 = np.random.normal(0, orientation_noise_level, (3, 3))

        H0_wc[:3, 3] += translation_noise0
        H1_wc[:3, 3] += translation_noise1
        H0_wc[:3, :3] += rotation_noise0
        H1_wc[:3, :3] += rotation_noise1

        # Re-normalize rotation matrices to ensure they remain valid
        H0_wc[:3, :3] /= np.linalg.norm(H0_wc[:3, :3], axis=0)
        H1_wc[:3, :3] /= np.linalg.norm(H1_wc[:3, :3], axis=0)

    ###################################
    '''
    Task 3: Circle detection
    Hint: use cv2.HoughCircles() for circle detection.
    https://docs.opencv.org/4.x/dd/d1a/group__imgproc__feature.html#ga47849c3be0d0406ad3ca45db65a25d2d

    Write your code here
    '''
    ###################################
    def detect_circles(
        img_bgr,
        minDist=15,
        minRadius=10,
        maxRadius=40,
    ):
        """
        Run Hough Circle Transform on a single image (BGR).
        Returns: circles (N x 3) as float [[x, y, r], ...] or None; also the preprocessed image.
        """
        gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
        # Gaussian blur to reduce noise and improve circle detection
        gray_blur = cv2.GaussianBlur(gray, (9, 9), 2)

        circles = cv2.HoughCircles(
            gray_blur,
            cv2.HOUGH_GRADIENT,
            dp=1.5,
            minDist=minDist,
            param1=100,
            param2=30,
            minRadius=minRadius,
            maxRadius=maxRadius
        )
        if circles is not None:
            circles = np.uint16(np.around(circles[0]))
        return circles
    
    circles0 = detect_circles(img0)
    circles1 = detect_circles(img1)
    centers_matrix0 = []
    centers_matrix1 = []

    if circles0 is not None:
        circles0 = np.uint16(np.around(circles0))
        for i in range(len(circles0)):
            cv2.circle(img0, (circles0[i][0], circles0[i][1]), circles0[i][2], (0, 255, 0), 2)
            cv2.circle(img0, (circles0[i][0], circles0[i][1]), 2, (0, 0, 255), 3)
            centers_matrix0.append([circles0[i][0], circles0[i][1], 1])

    if circles1 is not None:
        circles1 = np.uint16(np.around(circles1))
        for i in range(len(circles1)):
            cv2.circle(img1, (circles1[i][0], circles1[i][1]), circles1[i][2], (0, 255, 0), 2)
            cv2.circle(img1, (circles1[i][0], circles1[i][1]), 2, (0, 0, 255), 3)
            centers_matrix1.append([circles1[i][0], circles1[i][1], 1])

    cv2.imwrite(f'{prefix_str}_task3_view0_circles.png', img0)
    cv2.imwrite(f'{prefix_str}_task3_view1_circles.png', img1)
    ###################################
    '''
    Task 4: Epipolar line
    Hint: Compute Essential & Fundamental Matrix
          Draw lines with cv2.line() function
    https://docs.opencv.org/4.x/d6/d6e/group__imgproc__draw.html#ga7078a9fae8c7e7d13d24dac2520ae4a2
    
    Write your code here
    '''
    ###################################
    
    def compute_fundamental_matrix(H0_wc, H1_wc, K_intrinsic):
        """
        Compute Fundamental Matrix from camera poses.
        
        Args:
            H0_wc: Camera 0 world-to-camera transformation (4x4)
            H1_wc: Camera 1 world-to-camera transformation (4x4)
            K_intrinsic: Camera intrinsic matrix (3x3)
        
        Returns:
            F: Fundamental matrix (3x3)
            E: Essential matrix (3x3)
        """
        # Get inverse of intrinsic matrix
        Mpi = np.linalg.inv(K_intrinsic)
        
        # Compute relative pose: H_10 = H0_wc @ inv(H1_wc)
        # This gives P0 = R10*P1 + T10, hence P1 = R10^T(P0 - T10)
        H_10 = np.matmul(H0_wc, np.linalg.inv(H1_wc))
        
        R = H_10[:3, :3].T  # R10^T
        T = H_10[:3, 3]      # T10

        # Form the skew-symmetric cross product matrix S from T
        S = np.array([
            [0, -T[2], T[1]],
            [T[2], 0, -T[0]],
            [-T[1], T[0], 0]
        ])

        # Essential matrix: E = R @ S
        E = np.matmul(R, S)
        
        # Fundamental matrix: F = Mpi^T @ E @ Mpi
        F = np.matmul(np.matmul(Mpi.T, E), Mpi)

        return F, E

    def draw_epipolar_line(img, line_coeffs, color=(255, 0, 0), thickness=1):
        """
        Draw a single epipolar line on an image.
        Line equation: ax + by + c = 0
        
        Args:
            img: Image to draw on
            line_coeffs: [a, b, c] coefficients of the line
            color: Line color (BGR)
            thickness: Line thickness
        
        Returns:
            img: Image with line drawn
        """
        a, b, c = line_coeffs
        h, w = img.shape[:2]
        
        # Compute line endpoints at image borders
        # y = -(ax + c) / b
        if abs(b) > 1e-6:  # Not vertical
            m = -a / b
            c_intercept = -c / b
            p0 = np.array([0, int(m * 0 + c_intercept)])
            p1 = np.array([w, int(m * w + c_intercept)])
        else:  # Vertical line
            x = int(-c / a)
            p0 = np.array([x, 0])
            p1 = np.array([x, h])
        
        cv2.line(img, tuple(p0), tuple(p1), color, thickness)
        return img
    
    
    # Detect circles in both views
    print("\n" + "="*60)
    print("Task 4: Epipolar Line Computation")
    print("="*60)
    
   
    if circles0 is not None:
        print(f"\nDetected {len(circles0)} circles in view 0:")
        for i, (x, y, r) in enumerate(circles0):
            print(f"  Circle {i+1}: center=({x}, {y}), radius={r}")
    else:
        print("\nNo circles detected in view 0!")
    
    if circles1 is not None:
        print(f"\nDetected {len(circles1)} circles in view 1:")
        for i, (x, y, r) in enumerate(circles1):
            print(f"  Circle {i+1}: center=({x}, {y}), radius={r}")
    else:
        print("\nNo circles detected in view 1!")
    
    # Compute Fundamental Matrix
    print("\nComputing Fundamental Matrix...")
    F, E = compute_fundamental_matrix(H0_wc, H1_wc, K.intrinsic_matrix)
    
    print("\nEssential Matrix E:")
    print(E)
    print("\nFundamental Matrix F:")
    print(F)
    
    # Draw epipolar lines in view 1 according to each circle center in view 0
    img0_colored = img0.copy()
    img1_epilines = img1.copy()
    epipolar_lines = []
    
    # Color palette for different circles
    colors = [
        (165, 255, 0),    # Light Blue
        (255, 0, 0),      # Blue
        (0, 0, 255),      # Red
        (255, 255, 0),    # Cyan
        (255, 0, 255),    # Magenta
        (0, 255, 255),    # Yellow
        (128, 0, 128),    # Purple
        (255, 165, 0),    # Orange
        (0, 128, 128),    # Teal
        (128, 128, 0),    # Olive
    ]
    
    print("\nDrawing epipolar lines:")
    for idx, pt_img0 in enumerate(centers_matrix0):
        color = colors[idx % len(colors)]
        
        # Calculate corresponding epipolar line in view 1
        # l = F @ p
        line_coeffs = np.matmul(F, pt_img0)
        epipolar_lines.append(line_coeffs)
        
        # Draw the circle in view 0 with colored center and label
        cv2.circle(img0_colored, (pt_img0[0], pt_img0[1]), 5, color, -1)
        cv2.putText(img0_colored, f"{idx+1}", (pt_img0[0]+10, pt_img0[1]-10),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
        
        # Draw the epipolar line in view 1 with matching color
        img1_epilines = draw_epipolar_line(img1_epilines, line_coeffs, color=color, thickness=2)
        
        print(f"  Circle {idx+1} at ({pt_img0[0]}, {pt_img0[1]}) → Line: [{line_coeffs[0]:.4f}x + {line_coeffs[1]:.4f}y + {line_coeffs[2]:.4f} = 0]")
    
    cv2.imwrite(f'{prefix_str}_task4_view0_colored.png', img0_colored)
    cv2.imwrite(f'{prefix_str}_task4_view1_epilines.png', img1_epilines)
    print(f"\n Saved: {prefix_str}_task4_view0_colored.png (circles with colored labels)")
    print(f"Saved: {prefix_str}_task4_view1_epilines.png (epipolar lines with matching colors)")
    print("="*60 + "\n")


    ###################################
    '''
    Task 5: Find correspondences

    Write your code here
    '''
    ###################################

    def point_line_distance(line_coeffs, point):
        """
        Compute perpendicular distance from a point to a line ax + by + c = 0.
        Args:
            line_coeffs: [a, b, c] coefficients
            point: [x, y] or [x, y, 1] point coordinates
        Returns:
            distance: Perpendicular distance from point to line
        """
        a, b, c = line_coeffs
        x, y = point[0], point[1]
        denom = np.sqrt(a*a + b*b)
        if denom < 1e-9:
            return np.inf
        return abs(a*x + b*y + c) / denom


    def find_correspondences(F, circles0, circles1, max_dist=10.0):
        """
        Find corresponding circles between two views using epipolar constraint.
        For each circle in view 0, find the closest circle in view 1 to its epipolar line.
        Args:
            F: Fundamental matrix
            circles0: Circles detected in view 0 [[x, y, r], ...]
            circles1: Circles detected in view 1 [[x, y, r], ...]
            max_dist: Maximum distance threshold for valid correspondence
        Returns:
            correspondences: List of tuples (index0, index1, distance)
        """
        correspondences = []

        for i0, (x0, y0, r0) in enumerate(circles0):
            # Point in homogeneous coordinates
            p0 = np.array([x0, y0, 1.0])

            # Compute epipolar line in view 1: l = F @ p0
            line = F @ p0

            best_j = None
            best_d = float('inf')

            # Find closest circle in view 1 to this epipolar line
            for j1, (x1, y1, r1) in enumerate(circles1):
                d = point_line_distance(line, [x1, y1])

                if d < best_d:
                    best_d = d
                    best_j = j1

            # Only accept if distance is below threshold
            if best_j is not None and best_d < max_dist:
                correspondences.append((i0, best_j, best_d))
                print(f"Match: View0 Circle {i0+1} ({x0}, {y0}): View1 Circle {best_j+1}, distance={best_d:.3f} px")
            else:
                print(f"View0 Circle {i0+1}: No valid match (min dist={best_d:.3f} px)")

        return correspondences
    
    
    print("\n" + "="*60)
    print("Task 5: Find Correspondences")
    print("="*60)

    correspondences = find_correspondences(F, circles0, circles1, max_dist=10.0)

    print(f"\n Found {len(correspondences)} correspondences")
    print("="*60 + "\n")

    ###################################
    '''
    Task 6: 3-D locations of sphere centres

    Write your code here
    '''
    ###################################
    
    def reconstruct_3d_point(pL, pR, H0_wc, H1_wc, K_matrix):
        """
        3D Reconstruction from corresponding 2D points in two views.
        
        Method Ideas From 3D Reconstruction Lecture - Find a,b,c to satisfy
        - Convert pixel coordinates to normalized camera coordinates
        - Set up linear system: A*x = b where x = [a, b, c]^T
        - Solve for 3D point: bR^TpR + T = a*pL - c*(pL x R^T*pR)
        - Transform from camera 0 coordinates to world coordinates
        
        Args:
            pL: Point in left image [x, y, 1]
            pR: Point in right image [x, y, 1]
            H0_wc: Camera 0 world-to-camera transformation (4x4)
            H1_wc: Camera 1 world-to-camera transformation (4x4)
            K_matrix: Camera intrinsic matrix (3x3)
        
        Returns:
            X_world: 3D point in world coordinates [x, y, z]
        """
        # Relative pose from camera 0 to camera 1
        H_10 = np.matmul(H0_wc, np.linalg.inv(H1_wc))
        R = H_10[:3, :3].T  # R10^T (transpose)
        T = H_10[:3, 3]      # T10
        T = -T  # Negate for correct direction (reference->view to view->reference)
        
        # Pixel coordinates -> normalized camera coordinates
        # pL_n and pR_n are rays from camera centers through the image points
        pL_n = np.linalg.inv(K_matrix) @ np.array([pL[0], pL[1], 1])
        pR_n = np.linalg.inv(K_matrix) @ np.array([pR[0], pR[1], 1])
        
        # Cross product term pL x (R^T * pR)
        pL_cross_pR = np.cross(pL_n, np.matmul(R.T, pR_n))
        
        # Form linear system: A*x = b
        # where x = [a, b, c]^T are the coefficients for reconstruction
        # X = a*pL_n + b*(R^T*pR_n) + T
        # We can also write: X = a*pL_n - c*pL_cross_pR
        A = np.column_stack([pL_n, -np.matmul(R.T, pR_n), -pL_cross_pR])
        b = -T
        
        # Solve the linear system using least squares
        x, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
        a, b_coef, c = x.flatten()
        
        # Reconstruct the 3D point in camera 0 coordinates
        X_cam0 = a * pL_n - c * pL_cross_pR
        
        # Convert from camera 0 coordinates to world coordinates
        X_cam0_homogeneous = np.append(X_cam0, 1)
        X_world_homogeneous = np.dot(np.linalg.inv(H0_wc), X_cam0_homogeneous)
        X_world = X_world_homogeneous[:3]
        
        return X_world
    
    
    print("\n" + "="*60)
    print("Task 6: 3-D Reconstruction of Sphere Centres")
    print("="*60)
    
    # Extract intrinsic matrix from Open3D object
    K_matrix = np.array(K.intrinsic_matrix).reshape((3, 3))
    
    # Reconstruct 3D centers for each correspondence
    reconstructed_centers = []
    
    print("\nReconstructing 3D sphere centers:")
    for idx, (i0, i1, dist) in enumerate(correspondences):
        # Get corresponding points from both views
        pL = circles0[i0][:2]  # [x, y] from view 0
        pR = circles1[i1][:2]  # [x, y] from view 1
        
        # Convert to homogeneous coordinates for reconstruction
        pL_homo = np.array([pL[0], pL[1], 1])
        pR_homo = np.array([pR[0], pR[1], 1])
        
        # Reconstruct 3D point
        X_world = reconstruct_3d_point(pL_homo, pR_homo, H0_wc, H1_wc, K_matrix)
        reconstructed_centers.append(X_world)
        
        print(f" Sphere {idx+1}: View0({pL[0]}, {pL[1]}):  View1({pR[0]}, {pR[1]}) -> 3D: ({X_world[0]:.3f}, {X_world[1]:.3f}, {X_world[2]:.3f})")
    
    print(f"\nReconstructed {len(reconstructed_centers)} 3D sphere centers")
    print("="*60 + "\n")


    ###################################
    '''
    Task 7: Evaluate and Display the centres

    Write your code here
    '''
    ###################################
    
    def compute_center_errors(reconstructed_centers, GT_cents):
        """
        Compute errors between estimated and ground truth sphere centers.
        For each estimated center, find the closest ground truth center and
        compute the Euclidean distance (error).
        
        Args:
            reconstructed_centers: List of estimated 3D centers [[x, y, z], ...]
            GT_cents: List of ground truth centers [[x, y, z, 1], ...]
 
        Returns:
            errors: List of errors (distances) for each estimated center
            matched_pairs: List of tuples (est_idx, gt_idx, error)
        """
        errors = []
        matched_pairs = []
        
        for est_idx, est_center in enumerate(reconstructed_centers):
            # Find the closest ground truth center
            min_error = float('inf')
            closest_gt_idx = -1
            
            for gt_idx, gt_center in enumerate(GT_cents):
                # Compute Euclidean distance (only use first 3 coordinates of GT)
                error = np.linalg.norm(np.array(gt_center[:3]) - np.array(est_center))
                
                if error < min_error:
                    min_error = error
                    closest_gt_idx = gt_idx
            
            errors.append(min_error)
            matched_pairs.append((est_idx, closest_gt_idx, min_error))
        
        return errors, matched_pairs
    
    
    print("\n" + "="*60)
    print("Task 7: Evaluate and Display Centres")
    print("="*60)
    
    # Errors Computation between reconstructed and ground truth centers
    errors, matched_pairs = compute_center_errors(reconstructed_centers, GT_cents)
    
    print("\nError Analysis:")
    print(f"{'Estimated':<12} {'Ground Truth':<15} {'Error (units)':<15}")
    print("-" * 45)
    
    for est_idx, gt_idx, error in matched_pairs:
        est_center = reconstructed_centers[est_idx]
        gt_center = GT_cents[gt_idx]
        print(f"Sphere Center {est_idx+1:<5}: GT {gt_idx+1:<8} {error:>10.4f}")
        print(f"  Estimated: ({est_center[0]:.3f}, {est_center[1]:.3f}, {est_center[2]:.3f})")
        print(f"  Ground Truth: ({gt_center[0]:.3f}, {gt_center[1]:.3f}, {gt_center[2]:.3f})\n")
    
    mean_error = np.mean(errors) if errors else 0.0
    print(f"\nMean Center Error: {mean_error:.4f} units")

    # Create point clouds for visualization
    pcd_estimated_cents = o3d.geometry.PointCloud()
    pcd_estimated_cents.points = o3d.utility.Vector3dVector(np.array(reconstructed_centers))
    pcd_estimated_cents.paint_uniform_color([0., 0., 1.])  # Blue for estimated centers
    
    # Display both ground truth and estimated centers
    print("Displaying ground truth (red) and estimated (blue) sphere centers...")
    vis = o3d.visualization.Visualizer()
    vis.create_window(width=640, height=480, left=0, top=0)
    
    # Add plane, ground truth centers (red), and estimated centers (blue)
    # Use pcd_GTcents from code above
    for m in [obj_meshes[0], pcd_GTcents, pcd_estimated_cents]:
        vis.add_geometry(m)
    
    vis.run()
    vis.destroy_window()
    
    print(f"\nCompleted evaluation of {len(reconstructed_centers)} sphere centers")
    print("="*60 + "\n")


    ###################################
    '''
    Task 8: 3-D radius of spheres

    Write your code here
    '''
    ###################################
    def estimate_sphere_radius(reconstructed_center, circle_2d, H_wc, K_matrix):
        """
        Estimate sphere radius from 2D circle radius and reconstructed 3D center.
        
        Args:
            reconstructed_center: Estimated 3D center [x, y, z]
            circle_2d: Detected 2D circle [x, y, r]
            H_wc: Camera world-to-camera transformation (4x4)
            K_matrix: Camera intrinsic matrix (3x3)
        Returns:
            estimated_radius: Estimated sphere radius
        """

        estimated_radius = []
        for i in range(len(reconstructed_center)):
            # Find distance from camera to the sphere center
            d_3d = np.linalg.norm(reconstructed_center[i] - H_wc[:3, 3])

            print("d_3d:", d_3d)
            print('circles0:', circle_2d)
            R_2d = circle_2d[i][2]  # 2D radius of the circle in circle_2d
            R_3d = R_2d * d_3d / f # Estimated 3D radius
            estimated_radius.append(R_3d)

        return estimated_radius
    
    print("\n" + "="*60)
    print("Task 8: Estimate Sphere Radii")
    print("="*60)
    estimated_radii = estimate_sphere_radius(reconstructed_centers, circles0, H0_wc, K_matrix)
    for i in range(len(estimated_radii)):
        print(f" Sphere {i+1}: Estimated Radius = {estimated_radii[i]:.3f}, Ground Truth Radius = {GT_rads[i]:.3f}")

    ###################################
    '''
    Task 9: Display the spheres

    Write your code here:
    '''
    ###################################

    # Radius Error
    def compute_radius_errors(estimated_radii, GT_rads):
        """
        Compute errors between estimated and ground truth sphere radii.
        
        Args:
            estimated_radii: List of estimated sphere radii
            GT_rads: List of ground truth sphere radii
        
        Returns:
            errors: List of radius errors
        """
        errors = []
        for est_rad, gt_rad in zip(estimated_radii, GT_rads):
            error = abs(est_rad - gt_rad)
            errors.append(error)
        return errors
    print("\n" + "="*60)
    print("Task 9: Evaluate and Display Sphere Radii")
    radius_errors = compute_radius_errors(estimated_radii, GT_rads)
    for i, error in enumerate(radius_errors):
        print(f" Sphere {i+1}: Radius Error = {error:.3f}")
    
    mean_radius_error = np.mean(radius_errors) if radius_errors else 0.0
    print(f"\nMean Radius Error: {mean_radius_error:.4f} units")


    # Visualisation of spheres with estimated radiuse
    gt_spheres = []
    est_spheres = []

    for gt_center, gt_rad, est_center, est_rad in zip(GT_cents, GT_rads, reconstructed_centers, estimated_radii):
        # Ground truth sphere
        gt_sph_mesh = o3d.geometry.TriangleMesh.create_sphere(radius=gt_rad)
        gt_sph_mesh.translate(gt_center[:3])
        gt_sph_mesh.paint_uniform_color([1., 0., 0.])  # Red for ground truth
        gt_spheres.append(gt_sph_mesh)

        # Estimated sphere
        est_sph_mesh = o3d.geometry.TriangleMesh.create_sphere(radius=est_rad)
        est_sph_mesh.translate(est_center)
        est_sph_mesh.paint_uniform_color([0., 1., 0.])  # Green for estimated
        est_spheres.append(est_sph_mesh)

    vis = o3d.visualization.Visualizer()
    vis.create_window(width=640, height=480, left=0, top=0)
    for s in gt_spheres + est_spheres:
        vis.add_geometry(s)
    vis.run()
    vis.destroy_window()




    ###################################
    '''
    Task 10: Investigate impact of noise added to relative pose

    Write your code here:
    '''
    ###################################
