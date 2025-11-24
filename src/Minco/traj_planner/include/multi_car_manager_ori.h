#pragma once
#include <vector>
#include <ros/ros.h>
#include "plan_manage/car_controller.h"

class MultiCarManager {
public:
    MultiCarManager(ros::NodeHandle& nh) : nh_(nh) {
        // 从参数服务器读取所有车辆配置
        loadCarParams();
        // 初始化所有车辆控制器
        initCarControllers();

        std::cout<<"22222222222222222222222222222222222222222221"<<std::endl;
    }

    void run() {
        ros::Rate rate(50); // 50Hz
        while (ros::ok()) {
            for (auto& controller : car_controllers_) {
                // controller.update();
            }
            ros::spinOnce();
            rate.sleep();
        }
    }

private:
    void loadCarParams() {
        // 读取全局参数
        nh_.getParam("map_size_x", map_size_x_);
        nh_.getParam("map_size_y", map_size_y_);
        nh_.getParam("map_size_z", map_size_z_);
        nh_.getParam("origin_x", origin_x_);
        nh_.getParam("origin_y", origin_y_);
        nh_.getParam("origin_z", origin_z_);

        // 读取车辆参数
        nh_.getParam("car_ids", car_ids_);
        nh_.getParam("init_x", init_x_);
        nh_.getParam("init_y", init_y_);
        nh_.getParam("init_yaw", init_yaw_);
        nh_.getParam("target_x", target_x_);
        nh_.getParam("target_y", target_y_);
        nh_.getParam("target_yaw", target_yaw_);
    }

    void initCarControllers() {
        // std::cout<<"iiiiiiiiiiiiiiiiiiiiiiiiiiiiiiiiii"<<std::endl;
        for (size_t i = 0; i < car_ids_.size(); ++i) {
            int car_id = car_ids_[i];
            Eigen::Vector2d init_pos(init_x_[i], init_y_[i]);
            Eigen::Vector2d target_pos(target_x_[i], target_y_[i]);
            double init_yaw = init_yaw_[i];
            double target_yaw = target_yaw_[i];
            // std::cout<<"iiiiiiiiiiiiiiiiiiiiiiiiiiiiiiiiiitttttttttttttttttttttttt"<<std::endl;
            // car_controllers_.emplace_back(
            //     car_id, init_pos, init_yaw, target_pos, target_yaw, nh_
            // );
            car_controllers_.emplace_back(std::make_unique<CarController>(car_id, init_pos, init_yaw, target_pos, target_yaw, nh_));
        }
    }

private:
    ros::NodeHandle nh_;
    std::vector<int> car_ids_;
    std::vector<double> init_x_, init_y_, init_yaw_;
    std::vector<double> target_x_, target_y_, target_yaw_;
    // std::vector<CarController> car_controllers_;
    std::vector<std::unique_ptr<CarController>> car_controllers_;
    // 地图参数
    double map_size_x_, map_size_y_, map_size_z_;
    double origin_x_, origin_y_, origin_z_;
};