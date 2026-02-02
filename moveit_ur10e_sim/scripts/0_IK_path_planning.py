import robodk
from robodk import robolink, robomath  # RoboDK API
from robodk.robomath import Mat
import numpy as np  # Numpy for numerical calculations

# Function to distribute points on a hemisphere
def distribute_points_on_hemisphere(radius, num_latitudes, num_points_per_latitude, center):
    points = []
    for i in range(num_latitudes // 2):  # Use only half of the latitudes for the hemisphere
        phi = np.pi * (i + 0.5) / num_latitudes  # Latitude angle
        for j in range(num_points_per_latitude):
            theta = 2 * np.pi * j / num_points_per_latitude  # Longitude angle
            x = center[0] + radius * np.sin(phi) * np.cos(theta)
            y = center[1] + radius * np.sin(phi) * np.sin(theta)
            z = center[2] + radius * np.cos(phi)
            points.append((x, y, z))
    return np.array(points)


def distribute_points_on_hemisphere_stohastic(radius, num_latitudes, num_points_per_latitude, center, std_dev=0.1, seed = None):
    np.random.seed(seed)
    points = []
    for i in range(num_latitudes // 2):  # Use only half of the latitudes for the hemisphere
        phi = np.pi * (i + 0.5) / num_latitudes  # Latitude angle
        for j in range(num_points_per_latitude):
            theta = 2 * np.pi * j / num_points_per_latitude  # Longitude angle
            x_mean = center[0] + radius * np.sin(phi) * np.cos(theta)
            y_mean = center[1] + radius * np.sin(phi) * np.sin(theta)
            z_mean = center[2] + radius * np.cos(phi)
            # Generate random offsets from mean values based on normal distribution
            x_offset = np.random.normal(0, std_dev)
            y_offset = np.random.normal(0, std_dev)
            z_offset = np.random.normal(0, std_dev)
            x = x_mean + x_offset
            y = y_mean + y_offset
            z = z_mean + z_offset
            points.append((x, y, z))
    return np.array(points)


def distribute_points_on_cylinder(radius, height, num_circles, num_points_per_circle, center):
    points = []
    for i in range(num_circles):  
        phi = 2 * np.pi * i / num_circles  # Angle for the circle
        for j in range(num_points_per_circle):
            theta = 2 * np.pi * j / num_points_per_circle  # Angle for the point around the circle
            x = center[0] + radius * np.cos(theta)  # x-coordinate
            y = center[1] + radius * np.sin(theta)  # y-coordinate
            z = center[2] + height * (i / num_circles)  # z-coordinate
            points.append((x, y, z))
    return np.array(points) 

def distribute_points_on_cylinder_stohastic(radius, height, num_circles, num_points_per_circle, center, std_dev=0.1, seed = None):
    np.random.seed(seed)
    points = []
    for i in range(num_circles):  
        phi = 2 * np.pi * i / num_circles  # Angle for the circle
        for j in range(num_points_per_circle):
            theta = 2 * np.pi * j / num_points_per_circle  # Angle for the point around the circle
            x_mean = center[0] + radius * np.cos(theta)  # x-coordinate
            y_mean = center[1] + radius * np.sin(theta)  # y-coordinate
            z_mean = center[2] + height * (i / num_circles)  # z-coordinate
            x_offset = np.random.normal(0, std_dev)
            y_offset = np.random.normal(0, std_dev)
            z_offset = np.random.normal(0, std_dev)
            x = x_mean + x_offset
            y = y_mean + y_offset
            z = z_mean + z_offset
            points.append((x, y, z))
    return np.array(points) 

# Fuction to distribute points on a part of a sphere denpendent on the start and end angles
def distribute_points_on_part_sphere(N_points, radius, lat_start, lat_end, lon_start, lon_end, center):
    points = []
    N_calc = 0
    a = (np.cos(lat_start)-np.cos(lat_end))*(lon_end-lon_start)/N_points
    M_lat = int(np.round((lat_end-lat_start)/np.sqrt(a)))
    d_lat = (lat_end-lat_start)/M_lat
    d_lon = a/d_lat
    
    for m in range(M_lat):
        lat = lat_start+(lat_end-lat_start)*(m+0.5)/(M_lat)
        M_lon = int(np.round((lon_end-lon_start)*np.sin(lat)/d_lon))
        
        for n in range(M_lon):
            lon = lon_start+(lon_end-lon_start)*n/M_lon
            # calculate 3D coordinates of point p = [x,y,z]
            x=center[0]+ radius *np.sin(lat)*np.cos(lon)
            y=center[1]+ radius *np.sin(lat)*np.sin(lon)
            z=center[2] +radius *np.cos(lat)
            N_calc = N_calc+1
            points.append((x, y, z))
    return np.array(points)

def distribute_points_on_part_sphere_stohastic(N_points, radius, lat_start, lat_end, lon_start, lon_end, center, std_dev=0.1, seed = None ):
    np.random.seed(seed)
    points = []
    a = (np.cos(lat_start)-np.cos(lat_end))*(lon_end-lon_start)/N_points
    M_lat = int(np.round((lat_end-lat_start)/np.sqrt(a)))
    d_lat = (lat_end-lat_start)/M_lat
    d_lon = a/d_lat
    
    for m in range(M_lat):
        lat = lat_start+(lat_end-lat_start)*(m+0.5)/(M_lat)
        M_lon = int(np.round((lon_end-lon_start)*np.sin(lat)/d_lon))
        
        for n in range(M_lon):
            lon = lon_start+(lon_end-lon_start)*n/M_lon
            # calculate 3D coordinates of point p = [x,y,z]
            x_mean=center[0]+ radius *np.sin(lat)*np.cos(lon)
            y_mean=center[1]+ radius *np.sin(lat)*np.sin(lon)
            z_mean=center[2]+ radius *np.cos(lat)
            x_offset = np.random.normal(0, std_dev)
            y_offset = np.random.normal(0, std_dev)
            z_offset = np.random.normal(0, std_dev)
            x = x_mean + x_offset
            y = y_mean + y_offset
            z = z_mean + z_offset
            points.append((x, y, z))
    return np.array(points)

def distribute_points_fibonacci_lattice(N, radius, center):
    points = []
    #P is the number of points which are plotted: #P = 2*N +1 
    phi = (1 + 5**0.5)/2
    
    #for i in range(-N, N + 1):     # Print the whole sphere
    for i in range(-N, 1):          # Print only half sphere
        lat = -np.arcsin(2*i/(2*N+1))  # Minus sign for start plotting on the top
        #lon = 2*np.pi*i/phi # Starting on the complementery spiral of the golden angle
        lon = -2*np.pi*i/phi**2 # Starting with the golden angle (red spiral in paper)

        #calculate 3D coordinates of point p = [x,y,z]
        #howerver we need the spherical coordinates with r, co-latitude and azimuth = lon  
        x = center[0] + radius * np.cos(lat) * np.cos(lon)
        y = center[1] + radius * np.cos(lat) * np.sin(lon)
        z = center[2] + radius * np.sin(lat)
        
        #if lat <= np.pi/2:
        #    points.append((x, y, z)) # Print only upper half of the sphere
        #if lat <= 90:
         #   points.append((x, y, z)) # Print only upper half of the sphere
        #if lon > 90:
         #   points.append((x, y, z))
        points.append((x, y, z))
        
    return np.array(points)

def distribute_points_fibonacci_lattice_stohastic(N, radius, center, std_dev=0.1, seed = None):
    np.random.seed(seed)
    points = []
    #P is the number of points which are plotted: #P = 2*N +1 
    phi = (1 + 5**0.5)/2
    
    #for i in range(-N, N + 1):     # Print the whole sphere
    for i in range(-N, 1):          # Print only half sphere
        lat = -np.arcsin(2*i/(2*N+1))  # Minus sign for start plotting on the top
        #lon = 2*np.pi*i/phi # Starting on the complementery spiral of the golden angle
        lon = -2*np.pi*i/phi**2 # Starting with the golden angle (red spiral in paper)

        #calculate 3D coordinates of point p = [x,y,z]
        #howerver we need the spherical coordinates with r, co-latitude and azimuth = lon  
        x_mean = center[0] + radius * np.cos(lat) * np.cos(lon)
        y_mean = center[1] + radius * np.cos(lat) * np.sin(lon)
        z_mean = center[2] + radius * np.sin(lat)
        
        x_offset = np.random.normal(0, std_dev)
        y_offset = np.random.normal(0, std_dev)
        z_offset = np.random.normal(0, std_dev)
        
        x = x_mean + x_offset
        y = y_mean + y_offset
        z = z_mean + z_offset
        
        points.append((x, y, z))
        
    return np.array(points)
            
# Ploting a plane in corresponding direction with equdistant sampled points depending on the half length of the plane
def distribute_points_on_plane(npx, npy, half_length, normal_vector, distance_from_origin,center):
    points = []
    A, B, C = normal_vector
    x_min, x_max = -half_length, half_length   # Make symmetrical distribution
    y_min, y_max = -half_length, half_length

    dx = (x_max - x_min) / (npx - 1) # distance between points to be added
    dy = (y_max - y_min) / (npy - 1)
    # Cover all cases from the explicit plane equation z = (-a*x - b*y +d)/ c
    if C == 0:
        if A == 0 and B == 0:
            raise ValueError("Normal vector cannot be zero.")

        # Plot the plane parallel to the (yz-plane global) but xz-plane in workspace of the robot 
        if A!= 0 and B==0:
            for i in range(npx):
                for j in range(npy):
                    z = x_min + i * dx
                    y = y_min + j * dy
                    x = np.full_like(z,distance_from_origin/A)
                    points.append((x + center[0], y + center[1], z + center[2]))

        # Plot the plane parallel to the xz-plane
        elif B!= 0 and  A==0:
            for i in range(npx):
                for j in range(npy):
                    x = x_min + i * dx
                    z = y_min + j * dy
                    y = np.full_like(z,distance_from_origin/B)
                    points.append((x + center[0], y + center[1], z + center[2]))

            yy = np.full_like(z,distance_from_origin/B)
        # Plot    
        elif A!=0 and B != 0:
            for i in range(npx):
                for j in range(npy):
                    z = x_min + i * dx
                    y = y_min + j * dy
                    x = (-B/A)*y - np.full_like(z, distance_from_origin/A)
                    points.append((x + center[0], y + center[1], z + center[2]))
                    
    else:
        # Fill the arrays using nested for-loops
        for i in range(npx):
            for j in range(npy):
                x = x_min + i * dx 
                y = y_min + j * dy
                z = (-A * x - B * y + distance_from_origin) / C
                points.append((x + center[0], y + center[1], z + center[2]))     
        
    return np.array(points)

def distribute_points_on_plane_stohastic(npx, npy, half_length, normal_vector, distance_from_origin,center, std_dev=0.1, seed = None):
    np.random.seed(seed)

    points = []
    A, B, C = normal_vector
    x_min, x_max = -half_length, half_length   # Make symmetrical distribution
    y_min, y_max = -half_length, half_length

    dx = (x_max - x_min) / (npx - 1) # distance between points to be added
    dy = (y_max - y_min) / (npy - 1)
    # Cover all cases from the explicit plane equation z = (-a*x - b*y +d)/ c
    if C == 0:
        if A == 0 and B == 0:
            raise ValueError("Normal vector cannot be zero.")

        # Plot the plane parallel to the (yz-plane global) but xz-plane in workspace of the robot 
        if A!= 0 and B==0:
            for i in range(npx):
                for j in range(npy):
                    z = x_min + i * dx + np.random.normal(0, std_dev)
                    y = y_min + j * dy + np.random.normal(0, std_dev)
                    x = np.full_like(z,distance_from_origin/A) + np.random.normal(0, std_dev)
                    points.append((x + center[0], y + center[1], z + center[2]))

        # Plot the plane parallel to the xz-plane
        elif B!= 0 and  A==0:
            for i in range(npx):
                for j in range(npy):
                    x = x_min + i * dx + np.random.normal(0, std_dev)
                    z = y_min + j * dy + np.random.normal(0, std_dev)
                    y = np.full_like(z,distance_from_origin/B) + np.random.normal(0, std_dev)
                    points.append((x + center[0], y + center[1], z + center[2])) 

            yy = np.full_like(z,distance_from_origin/B)
        # Plot    
        elif A!=0 and B != 0:
            for i in range(npx):
                for j in range(npy):
                    z = x_min + i * dx + np.random.normal(0, std_dev)
                    y = y_min + j * dy + np.random.normal(0, std_dev)
                    x = (-B/A)*y - np.full_like(z, distance_from_origin/A) + np.random.normal(0, std_dev)
                    points.append((x + center[0], y + center[1], z + center[2]))
                    
    else:
        # Fill the arrays using nested for-loops
        for i in range(npx):
            for j in range(npy):
                x = x_min + i * dx + np.random.normal(0, std_dev)
                y = y_min + j * dy + np.random.normal(0, std_dev)
                z = ((-A * x - B * y + distance_from_origin) / C) + np.random.normal(0, std_dev)
                points.append((x + center[0], y + center[1], z + center[2]))     
        
    return np.array(points)


def z_aligned_rot_mat(target_position, reference_frame_position):
    # Calculate the direction vector (normalized)
    direction = - np.array(target_position) + np.array(reference_frame_position)
    z_axis = direction / np.linalg.norm(direction)

    # Define an arbitrary X-axis (not parallel to Z)
    x_axis = np.array([1, 0, 0])
    
    # If the Z-axis is almost parallel to the X-axis, choose a different arbitrary X-axis
    if abs(np.dot(z_axis, x_axis)) > 0.9:
        x_axis = np.array([0, 1, 0])

    # Compute the Y-axis perpendicular to Z and X
    y_axis = np.cross(z_axis, x_axis)
    y_axis /= np.linalg.norm(y_axis)

    # Recompute the X-axis to be perpendicular to Z and Y
    x_axis = np.cross(y_axis, z_axis)
    x_axis /= np.linalg.norm(x_axis)

    # Create the rotation matrix
    rotation_matrix = np.array([x_axis, y_axis, z_axis])
    rotation_matrix = rotation_matrix.T  # Transpose to match the conventional format
    
    return rotation_matrix

# Function to add targets to RoboDK
def add_targets_to_robodk(robot, points, reference_frame):
    
    # Iterate through the points and add targets
    for i, point in enumerate(points):
        
        target_name = f'Target_{i + 1}' #f'Target_{i + 1}'
        
        
        # Set the target position (example positions)
        target_position = np.array([point[0], point[1], point[2]])
        
        # Calculate the orientation matrix
        target_orientation = z_aligned_rot_mat(target_position, reference_frame_position)
        print(target_position)
        print(target_orientation)
        
        # Construct the homogeneous transformation matrix
        # The rotation part aligns the frame's Z-axis with the vector pointing to 
        # the target point, and the translation part is set to the frame's origin.
        target_pose = np.eye(4)
        target_pose[:3, :3] = target_orientation
        target_pose[:3, 3] = target_position  # Set the translation part
        
        
        target = RDK.AddTarget(target_name)
        #target.setAsCartesianTarget()
        #target.setAsJointTarget()
        print(target_pose)
        
        target.setPose(target_pose)       
        
    return target_pose

    

###############################################################################
###############################################################################
# Start the RoboDK API
RDK = robolink.Robolink()

############################################
############ Setup Robot Components ##########
############################################
# Load the robot by name
robot_name = 'UR10e'
robot = RDK.Item(robot_name, robolink.ITEM_TYPE_ROBOT)
base_frame = RDK.Item('UR10e Base', robolink.ITEM_TYPE_FRAME)

# Check if the robot item was successfully retrieved
if not robot.Valid():
    raise Exception(f"Robot '{robot_name}' not found in the station.")

# Get the reference frame by name
frame_name = 'visual_target_frame'
#frame_name = 'UR10e Base'
reference_frame = RDK.Item(frame_name, robolink.ITEM_TYPE_FRAME)

# Check if the reference frame item was successfully retrieved
if not reference_frame.Valid():
    raise Exception(f"Reference frame '{frame_name}' not found in the station.")
    
# set active frame    
robot.setPoseFrame(reference_frame)
#robot.setPoseFrame(base_frame)

# Retrieve the frame's position
#reference_frame_position = reference_frame.Pose().Pos()

# Point of alignment of vector for Z-axis 
reference_frame_position = [0.0, 0.0, 0.0]

'''
###############################################################################
###############################################################################
##############                     HEMISPHERE                 #################
###############################################################################
# Parameters for a hemisphere
radius = 350 # Radius of the hemisphere
num_latitudes = 10 # Number of latitudes 18
num_points_per_latitude = 10  # Number of points per latitude (longitudes) 20
center = [0.0, 0.0, 500.0] # position of the center of the hemisphere within the reference frame
std_dev = 0.5
seed = 42
# Distribute points over a hemisphere with center as the reference frame
#points = distribute_points_on_hemisphere(radius, num_latitudes, num_points_per_latitude, center)
#points = distribute_points_on_hemisphere_stohastic(radius, num_latitudes, num_points_per_latitude, center, std_dev, seed)


# Add targets to RoboDK
add_targets_to_robodk(robot, points, reference_frame)

'''    
#delete_targets_within_frame('visual_target_frame')

###################################################
#                                                 #
#  After addding the checkerboard, set it with    #
#  these coordinates in order to centralize it    #
#           ( 100, -100, 0, 0, 0, 90 )            #
#                                                 #
###################################################
###############################################################################
# Parameters for a hemisphere

N = 200
radius = 250 # Radius of the hemisphere
lat_st = 0* np.pi/4
lat_end = np.pi/2
lon_st = np.pi
lon_end = np.pi*2
center = [0.0, 0.0, 400.0] # position of the center of the hemisphere within the reference frame

npx, npy = 10, 10
normal_vector = [0, -0.2, 1]
distance_from_origin = 0
half_length_plane = 150
std_dev = 2.5
seed = 42


#points = distribute_points_on_part_sphere(N,radius,lat_st,lat_end,lon_st,lon_end, center)
#points = distribute_points_on_part_sphere_stohastic(N,radius,lat_st,lat_end,lon_st,lon_end, center, std_dev, seed)

#points = distribute_points_fibonacci_lattice(N,radius, center)
points = distribute_points_fibonacci_lattice_stohastic(N, radius , center, std_dev, seed)

#points = distribute_points_on_plane(npx, npy, half_length_plane, normal_vector, distance_from_origin, center)
#points = distribute_points_on_plane_stohastic(npx, npy, half_length_plane, normal_vector, distance_from_origin, center, std_dev, seed)
add_targets_to_robodk(robot, points, reference_frame)
#delete_targets_within_frame('visual_target_frame')
'''
###############################################################################
##############                     CYLINDER                   #################
###############################################################################
# Parameters
radius = 300  # Radius of the cylinder
height = 300  # Height of the cylinder
num_circles = 6  # Number of circles around the cylinder
num_points_per_circle = 20  # Number of points per circle
center = [0.0, 0.0, 500.0]  # Center of the cylinder
std_dev = 3.5
seed = 42

# Generate points
#points = distribute_points_on_cylinder(radius, height, num_circles, num_points_per_circle, center)
points = distribute_points_on_cylinder_stohastic(radius, height, num_circles, num_points_per_circle, center,std_dev,seed)

# Add targets to RoboDK
add_targets_to_robodk(robot, points, reference_frame)
'''






