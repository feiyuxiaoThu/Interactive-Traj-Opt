#include "multi_car_manager.h"
#include <ros/ros.h>

int main(int argc, char** argv) {
    ros::init(argc, argv, "multi_car_manager");
    ros::NodeHandle nh("~");
    MultiCarManager manager(nh);
    manager.run();
    return 0;
}