#include "traj_opt/utils/logger.h"
#include <traj_opt/interfaces/planner_interface.h>
#include <traj_opt/utils/config_loader.h>
#include <iostream>

using namespace traj_opt;

int main() {
    std::cout << "=== Config Loader Test ===" << std::endl;

    VehicleParams params;
    PlanningConfig config;

    // 从JSON文件加载配置
    if (utils::ConfigLoader::loadFromJson(
            "../config/default_config.json", params, config)) {
        std::cout << "Config loaded successfully!" << std::endl;

        // 打印车辆参数
        std::cout << "\nVehicle Parameters:" << std::endl;
        std::cout << "  Length: " << params.length << " m" << std::endl;
        std::cout << "  Width: " << params.width << " m" << std::endl;
        std::cout << "  Wheelbase: " << params.wheelbase << " m" << std::endl;
        std::cout << "  Max Velocity: " << params.max_velocity << " m/s" << std::endl;
        std::cout << "  Max Acceleration: " << params.max_acceleration << " m/s²" << std::endl;
        std::cout << "  Max Curvature: " << params.max_curvature << " 1/m" << std::endl;
        std::cout << "  d_cr: " << params.d_cr << " m" << std::endl;

        // 打印规划参数
        std::cout << "\nPlanning Parameters:" << std::endl;
        std::cout << "  Time Budget: " << config.time_budget << " s" << std::endl;
        std::cout << "  Traj Piece Duration: " << config.traj_piece_duration << " s" << std::endl;
        std::cout << "  Traj Resolution: " << config.traj_resolution << std::endl;

        // 打印搜索参数
        std::cout << "\nSearch Parameters:" << std::endl;
        std::cout << "  Horizon: " << config.search_horizon << " m" << std::endl;
        std::cout << "  Yaw Resolution: " << config.yaw_resolution << " rad" << std::endl;
        std::cout << "  Lambda Heuristic: " << config.lambda_heuristic << std::endl;
        std::cout << "  Max Search Time: " << config.max_search_time << " ms" << std::endl;

        // 打印优化参数
        std::cout << "\nOptimization Parameters:" << std::endl;
        std::cout << "  Weight Smoothness: " << config.weight_smoothness << std::endl;
        std::cout << "  Weight Feasibility: " << config.weight_feasibility << std::endl;
        std::cout << "  Weight Time: " << config.weight_time << std::endl;
        std::cout << "  Dynamic Clearance: " << config.dynamic_clearance << " m" << std::endl;
        std::cout << "  Weight Surround Stage1: " << config.weight_surround_stage1 << std::endl;
        std::cout << "  Weight Topology Stage1: " << config.weight_topology_stage1 << std::endl;
        std::cout << "  Weight Surround Stage2: " << config.weight_surround_stage2 << std::endl;
        std::cout << "  Weight Topology Stage2: " << config.weight_topology_stage2 << std::endl;

        std::cout << "\n=== Test passed! ===" << std::endl;
        return 0;
    } else {
        std::cerr << "Failed to load config!" << std::endl;
        return -1;
    }
}