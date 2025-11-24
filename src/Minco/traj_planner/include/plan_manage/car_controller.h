#pragma once
#include <plan_manage/replan_fsm.h>
#include <ros/ros.h>

class CarController {
public:
    CarController(int car_id, const Eigen::Vector2d& init_pos, double init_yaw, 
                  const Eigen::Vector2d& target_pos, double target_yaw, ros::NodeHandle& nh)
        : car_id_(car_id), init_pos_(init_pos), target_pos_(target_pos), 
          init_yaw_(init_yaw), target_yaw_(target_yaw) {
        // 初始化单辆车的 ReplanFSM
        nh_ = ros::NodeHandle(nh, "car_" + std::to_string(car_id_));
        // std::cout<<"33333333333333333333333333333333333333333"<<std::endl;
        replan_fsm_.init(nh_);
        // 使用全局 nh_，但设置命名空间
        // ros::NodeHandle private_nh(nh, "car_" + std::to_string(car_id_));
        // replan_fsm_.init(private_nh);
    }

    void update() {
        // 更新车辆状态（例如调用 ReplanFSM 的状态机逻辑）
        // 具体逻辑需根据原 ReplanFSM 的 execFSMCallback 调整
    }

private:
    int car_id_;
    Eigen::Vector2d init_pos_, target_pos_;
    double init_yaw_, target_yaw_;
    ReplanFSM replan_fsm_;
    ros::NodeHandle  nh_;
};