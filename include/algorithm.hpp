#pragma once
#include <iostream>
#include <fstream>
#include <ros/ros.h>

#include <pcl/point_types.h>

using namespace pcl;
using namespace std;

class RRT{ 
        PointXYZ                    map_size, start_point, end_point, random_point,
                                    near_random_point, new_point;
        vector<vector<int>>         map_obstacle;
        vector<PointXYZ>            points, neighborhood_points;
        map<int, int>               point_links;
        map<int, double>            point_costs;
        int                         max_point_radius, end_point_radius, times, neighborhood_radius;

    public:
        RRT();
        void                        show_result();
        void                        show_obstacle();
        void                        show_road();
        bool                        is_obstacle_on_road(const PointXYZ & main_point, const PointXYZ & point);
        void                        first_edition();
        void                        second_edition();
        void                        read_map_from_file(string name);
        void                        draw_map(const vector<vector<int>> &map);
        void                        nearest_point(const PointXYZ &main_point, PointXYZ &returned_nearest_point);
        void                        find_neighborhood_point(const PointXYZ &point, vector<PointXYZ> &neighborhood_points);
};