This is a sample of 3D RRT* algorithm used saved map. It can realize path for any flying robots. Result will be saved on file (any name).txt. 
Format including map is a file.txt containing [size.x size.y size.z (data(1 - obstacle, 0 - empty)) 0 0 0 1 0 1 0 1 0 ]

Plan: 
1. Recoding 2D RRT* to 3D RRT*
2. Connect algorithm to ROS
3. Do function, who take quadrocopter position and position next point, output change point to next point and ending the programm, when quadrocopter be at last point.
