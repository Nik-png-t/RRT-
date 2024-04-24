#pragma once
#include <iostream>
#include <fstream>
#include <thread>
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <visualization_msgs/Marker.h>
#include <pcl/point_types.h>

using namespace pcl;
using namespace std;

class RRT{ 
        geometry_msgs::Point                            map_size, start_point, end_point, random_point,
                                            near_random_point, new_point;
        vector<vector<vector<int>>>         map_obstacle;
        vector<geometry_msgs::Point>                    points, neighborhood_points;
        map<int, int>                       point_links;
        map<int, double>                    point_costs;
        int                                 max_point_radius, end_point_radius, times, neighborhood_radius,
                                            voxel_global_size, fly_point_radius;
        ros::NodeHandle                     n;
        ros::Publisher                      desired_position_pub, visualization_pub;
        ros::Subscriber                     local_position_sub, end_position_sub;
        visualization_msgs::Marker          markers;
        void                                rosNodeInit();
        void                                fly_to_point();
        void                                local_position_callback(const geometry_msgs::PoseStamped::ConstPtr& msg);
        void                                end_position_callback(const geometry_msgs::PoseStamped::ConstPtr& msg);
        vector<geometry_msgs::Point>                    road_between_two_point(int a, int b);
        bool                                is_fly_to_point;
    public:
        RRT(ros::NodeHandle nh);
        void                                update();
        void                                show_result();
        void                                show_obstacle();
        void                                show_road();
        bool                                is_obstacle_on_road(const geometry_msgs::Point & main_point, const geometry_msgs::Point & point);
        void                                algorithm();
        void                                read_map_from_file(string name);
        void                                nearest_point(const geometry_msgs::Point &main_point, geometry_msgs::Point &returned_nearest_point);
        void                                find_neighborhood_point(const geometry_msgs::Point &point, vector<geometry_msgs::Point> &neighborhood_points);
};