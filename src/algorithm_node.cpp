#include <algorithm.hpp>
#include <ros/ros.h>


int main(int argc, char **argv){
    ros::init(argc, argv, "rrt");
    ros::NodeHandle n;
    ros::Rate rate(60);
    RRT rrt = RRT(n);
    while (ros::ok()){
        ros::spinOnce();
        rate.sleep();
    }
    return 0;
}