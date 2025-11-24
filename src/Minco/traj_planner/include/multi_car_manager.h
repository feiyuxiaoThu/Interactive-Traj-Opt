#pragma once
#include <vector>
#include <ros/ros.h>
#include "plan_manage/car_controller.h"

class MultiCarManager {
public:
    MultiCarManager(ros::NodeHandle& nh) : nh_(nh) {
        loadCarParams();
        initCarControllers();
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
        nh_.getParam("map_size_x", map_size_x_);
        nh_.getParam("map_size_y", map_size_y_);
        nh_.getParam("map_size_z", map_size_z_);
        nh_.getParam("origin_x", origin_x_);
        nh_.getParam("origin_y", origin_y_);
        nh_.getParam("origin_z", origin_z_);

        nh_.getParam("car_ids", car_ids_);
        std::cout << "Load car_ids size: " << car_ids_.size() << std::endl;

        if (nh_.getParam("init_x", init_x_)) {
            std::cout << "Using array format (old way)" << std::endl;
            nh_.getParam("init_y", init_y_);
            nh_.getParam("init_yaw", init_yaw_);
            nh_.getParam("target_x", target_x_);
            nh_.getParam("target_y", target_y_);
            nh_.getParam("target_yaw", target_yaw_);
        } else {
            std::cout << "Using individual parameters (new way)" << std::endl;
            for (size_t i = 0; i < car_ids_.size(); ++i) {
                double val;
                std::string param_name;

                param_name = "/init_x_" + std::to_string(i);
                if (nh_.getParam(param_name, val)) {
                    init_x_.push_back(val);
                    std::cout << param_name << " = " << val << std::endl;
                }

                param_name = "/init_y_" + std::to_string(i);
                if (nh_.getParam(param_name, val)) {
                    init_y_.push_back(val);
                    std::cout << param_name << " = " << val << std::endl;
                }

                param_name = "/init_yaw_" + std::to_string(i);
                if (nh_.getParam(param_name, val)) {
                    init_yaw_.push_back(val);
                    std::cout << param_name << " = " << val << std::endl;
                }

                param_name = "/target_x_" + std::to_string(i);
                if (nh_.getParam(param_name, val)) {
                    target_x_.push_back(val);
                }

                param_name = "/target_y_" + std::to_string(i);
                if (nh_.getParam(param_name, val)) {
                    target_y_.push_back(val);
                }

                param_name = "/target_yaw_" + std::to_string(i);
                if (nh_.getParam(param_name, val)) {
                    target_yaw_.push_back(val);
                }
            }
        }

        std::cout << "Loaded " << init_x_.size() << " init_x values" << std::endl;
        std::cout << "Loaded " << init_y_.size() << " init_y values" << std::endl;
        std::cout << "Loaded " << init_yaw_.size() << " init_yaw values" << std::endl;
    }

    void initCarControllers() {
        if (init_x_.size() != car_ids_.size() ||
            init_y_.size() != car_ids_.size() ||
            init_yaw_.size() != car_ids_.size() ||
            target_x_.size() != car_ids_.size() ||
            target_y_.size() != car_ids_.size() ||
            target_yaw_.size() != car_ids_.size()) {
            std::cerr << "ERROR: Parameter array size mismatch!" << std::endl;
            std::cerr << "car_ids: " << car_ids_.size() << std::endl;
            std::cerr << "init_x: " << init_x_.size() << std::endl;
            std::cerr << "init_y: " << init_y_.size() << std::endl;
            std::cerr << "init_yaw: " << init_yaw_.size() << std::endl;
            std::cerr << "target_x: " << target_x_.size() << std::endl;
            std::cerr << "target_y: " << target_y_.size() << std::endl;
            std::cerr << "target_yaw: " << target_yaw_.size() << std::endl;
            throw std::runtime_error("Parameter array size mismatch");
        }

        std::cout << "Initializing " << car_ids_.size() << " car controllers..." << std::endl;
        for (size_t i = 0; i < car_ids_.size(); ++i) {
            int car_id = car_ids_[i];
            Eigen::Vector2d init_pos(init_x_[i], init_y_[i]);
            Eigen::Vector2d target_pos(target_x_[i], target_y_[i]);
            double init_yaw = init_yaw_[i];
            double target_yaw = target_yaw_[i];

            std::cout << "Creating controller for car " << car_id
                      << " init=(" << init_x_[i] << "," << init_y_[i] << "," << init_yaw << ")" << std::endl;

            car_controllers_.emplace_back(std::make_unique<CarController>(car_id, init_pos, init_yaw, target_pos, target_yaw, nh_));
        }
        std::cout << "All car controllers initialized successfully!" << std::endl;
    }

private:
    ros::NodeHandle nh_;
    std::vector<int> car_ids_;
    std::vector<double> init_x_, init_y_, init_yaw_;
    std::vector<double> target_x_, target_y_, target_yaw_;
    // std::vector<CarController> car_controllers_;
    std::vector<std::unique_ptr<CarController>> car_controllers_;
    double map_size_x_, map_size_y_, map_size_z_;
    double origin_x_, origin_y_, origin_z_;
};