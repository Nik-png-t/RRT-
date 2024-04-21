#pragma once
#include <iostream>
#include <fstream>
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <visualization_msgs/Marker.h>
#include <pcl/point_types.h>

using namespace pcl;
using namespace std;

class RRT{ 
        PointXYZ                            map_size, start_point, end_point, random_point,
                                            near_random_point, new_point;
        vector<vector<vector<int>>>         map_obstacle;
        vector<PointXYZ>                    points, neighborhood_points;
        map<int, int>                       point_links;
        map<int, double>                    point_costs;
        int                                 max_point_radius, end_point_radius, times, neighborhood_radius;
        ros::NodeHandle                     n;
        ros::Publisher                      desired_position_pub, visualization_pub;
        ros::Subscriber                     local_position_sub, end_position_sub;
        visualization_msgs::Marker          markers;
        void                                rosNodeInit();
        void                                local_position_callback(const geometry_msgs::PoseStamped::ConstPtr& msg);
        void                                end_position_callback(const geometry_msgs::PoseStamped::ConstPtr& msg);
    public:
        RRT(ros::NodeHandle nh);
        void                                update();
        void                                show_result();
        void                                show_obstacle();
        void                                show_road();
        bool                                is_obstacle_on_road(const PointXYZ & main_point, const PointXYZ & point);
        void                                algorithm();
        void                                read_map_from_file(string name);
        void                                nearest_point(const PointXYZ &main_point, PointXYZ &returned_nearest_point);
        void                                find_neighborhood_point(const PointXYZ &point, vector<PointXYZ> &neighborhood_points);
};