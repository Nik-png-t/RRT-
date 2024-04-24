This is a sample of 3D RRT* algorithm used saved map. It can realize path for any flying robots. Result will be saved on file (any name).txt. 
Format including map is a file.txt containing [size.x size.y size.z (data(1 - obstacle, 0 - empty, 2 - any)) 0 0 0 1 0 1 0 1 0 ]
Format path is a file.txt containing [size x0 y0 z0 x1 y1 z1 ... xN yN zN]

That example give start position(topic), end position(topic) and map obstacle(file).It send on topic need position.

(Succesfully working) 
Plan: 
1. Recoding 2D RRT* to 3D RRT*                          
2. Connect algorithm to ROS
3. Show data on Gazebo                                  
4. Global voxel size refactoring sending data to Gazebo and connect import data map coordinates to global coordinates 
5. Do function, who take quadrocopter position and position next point, output change point to next point and ending the programm, when quadrocopter be at last point.
6. Can reboot, resend message with new start or end position


End position send with topic

GLOBAL COORDINATES (from -infinity to infinity)
rostopic pub /vehicle/rrt_end_position geometry_msgs/PoseStamped "header:
  seq: 0
  stamp:
    secs: 0
    nsecs: 0
  frame_id: ''
pose:
  position:
    x: 0.0
    y: 12.0
    z: 1.0
  orientation:
    x: 0.0
    y: 0.0
    z: 0.0
    w: 0.0" 

