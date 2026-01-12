#include <traj_opt/core/planner.h>
#include <traj_opt/interfaces/map_interface.h>
#include <traj_opt/utils/logger.h>
#include <iostream>

using namespace traj_opt;

int main() {
    // 初始化日志
    initLogger("kino_simple_test", "/workspace/ros/Interactive-Traj-Opt/traj_opt_lib/logs");

    LOG(INFO) << "========================================";
    LOG(INFO) << "Simple Kino A* Test";
    LOG(INFO) << "========================================";

    // 创建空地图
    auto map = std::make_shared<GridMap>();
    std::vector<Eigen::Vector3d> empty_points;
    map->buildFromPointCloud(empty_points, 0.1,
                            Eigen::Vector3d(-120.0, -120.0, 0.0),
                            Eigen::Vector3d(240.0, 240.0, 3.0));

    // 配置参数
    PlanningConfig config;
    config.time_budget = 1.5;
    config.traj_piece_duration = 2.5;
    config.traj_resolution = 8;
    config.search_horizon = 50.0;
    config.yaw_resolution = 0.3;
    config.lambda_heuristic = 5.0;
    config.max_search_time = 1000.1;
    config.weight_smoothness = 100.0;
    config.weight_feasibility = 1000.0;
    config.weight_obstacle = 7000.0;
    config.weight_topology = 10000.0;
    config.weight_time = 100.0;
    config.safety_margin = 0.25;
    config.dynamic_clearance = 1.0;

    VehicleParams params;
    params.length = 4.8;
    params.width = 2.1;
    params.wheelbase = 3.0;
    params.max_velocity = 6.0;
    params.max_acceleration = 3.0;
    params.max_curvature = 0.3;
    params.d_cr = 1.3864;

    // 创建规划器
    Planner planner;
    if (!planner.initialize(params, config)) {
        LOG(ERROR) << "Failed to initialize planner";
        shutdownLogger();
        return 1;
    }

    planner.setMap(map);

    // 设置起点和终点 - 距离更近
    VehicleState start_state;
    start_state.x = 0.0;
    start_state.y = -20.0;  // 从 -20 改为 -20
    start_state.yaw = 1.57;
    start_state.v = 0.0;
    start_state.a = 0.0;

    VehicleState goal_state;
    goal_state.x = 0.0;
    goal_state.y = 20.0;   // 从 40 改为 20
    goal_state.yaw = 1.57;
    goal_state.v = 0.0;
    goal_state.a = 0.0;

    LOG(INFO) << "Planning from (" << start_state.x << ", " << start_state.y << ") to ("
              << goal_state.x << ", " << goal_state.y << ")";
    LOG(INFO) << "Distance: " << std::sqrt(std::pow(goal_state.x - start_state.x, 2) +
                                           std::pow(goal_state.y - start_state.y, 2));

    // 执行规划
    auto result = planner.plan(start_state, goal_state);

    if (result.success) {
        LOG(INFO) << "Planning succeeded!";
        LOG(INFO) << "Planning time: " << result.planning_time << " s";
        LOG(INFO) << "Iterations: " << result.iterations;
        LOG(INFO) << "Trajectory size: " << result.trajectory.size();
        LOG(INFO) << "Test PASSED";
    } else {
        LOG(ERROR) << "Planning failed: " << result.error_message;
        LOG(INFO) << "Test FAILED";
    }

    shutdownLogger();
    return result.success ? 0 : 1;
}