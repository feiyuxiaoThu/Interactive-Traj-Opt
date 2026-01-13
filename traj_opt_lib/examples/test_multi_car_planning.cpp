#include "traj_opt/utils/logger.h"
/**
 * @file test_multi_car_planning.cpp
 * @brief 多车协同规划测试用例
 *
 * 测试场景：8车从圆周不同位置出发，向对侧移动（参考 ROS launch 文件中的 swarm_8cars.launch）
 */

#include <traj_opt/core/planner.h>
#include <traj_opt/interfaces/map_interface.h>
#include <traj_opt/utils/logger.h>

#ifdef ENABLE_VISUALIZATION
#include <traj_opt/utils/trajectory_visualizer.h>
#endif

#include <iostream>
#include <fstream>
#include <iomanip>

using namespace traj_opt;

// 车辆配置结构
struct CarConfig {
    int id;
    double init_x, init_y, init_yaw;
    double target_x, target_y, target_yaw;
};

// 4车场景配置（参考 swarm_8cars.launch）
std::vector<CarConfig> get4CarScenario() {
    return {
        {0,  0.0,   -40.0,  1.57,   0.0,    40.0,   1.57},
        {2,  40.0,   0.0,   3.14,  -40.0,   0.0,   3.14},
        {4,  0.0,    40.0,  -1.57,   0.0,   -40.0, -1.57},
        {6, -40.0,   0.0,   0.0,    40.0,   0.0,   0.0}
    };
}

// 创建简单的栅格地图（空地图，无障碍物）
std::shared_ptr<GridMap> createEmptyMap() {
    auto map = std::make_shared<GridMap>();

    // 地图参数（参考 launch 文件）
    double resolution = 0.1;
    Eigen::Vector3d origin(-120.0, -120.0, 0.0);
    Eigen::Vector3d map_size(240.0, 240.0, 3.0);

    // 创建空地图（无障碍物）
    std::vector<Eigen::Vector3d> empty_points;
    map->buildFromPointCloud(empty_points, resolution, origin, map_size);

    LOG(INFO) << "Created empty map: " << map_size(0) << "x" << map_size(1)
              << " at origin (" << origin(0) << ", " << origin(1) << ")";

    return map;
}

// 创建带障碍物的地图
std::shared_ptr<GridMap> createMapWithObstacles() {
    auto map = std::make_shared<GridMap>();

    // 地图参数
    double resolution = 0.1;
    Eigen::Vector3d origin(-120.0, -120.0, 0.0);
    Eigen::Vector3d map_size(240.0, 240.0, 3.0);

    // 添加一些障碍物
    std::vector<Eigen::Vector3d> obstacle_points;

    // 中心圆形障碍物
    for (int i = 0; i < 360; i += 5) {
        double angle = i * M_PI / 180.0;
        double radius = 10.0;
        obstacle_points.push_back(Eigen::Vector3d(
            radius * cos(angle),
            radius * sin(angle),
            0.0
        ));
    }

    // 构建障碍物
    map->buildFromPointCloud(obstacle_points, resolution, origin, map_size);

    LOG(INFO) << "Created map with obstacles";

    return map;
}

// 初始化规划器配置
PlanningConfig getDefaultPlanningConfig() {
    PlanningConfig config;

    // 参考 swarm_8cars.launch 中的参数
    config.time_budget = 1.5;
    config.traj_piece_duration = 2.5;
    config.traj_resolution = 8;

    // 搜索参数
    config.search_horizon = 50.0;
    config.yaw_resolution = 0.3;
    config.lambda_heuristic = 5.0;
    config.max_search_time = 1000.1;
    config.use_kino_astar = false;  // 不使用 Kino A*，使用 SplineTrajectory

    // 优化权重
    config.weight_smoothness = 100.0;      // wei_sqrvar
    config.weight_feasibility = 1000.0;    // wei_feas
    config.weight_obstacle = 7000.0;       // wei_surround_stage2
    config.weight_topology = 10000.0;      // wei_topo_stage2
    config.weight_time = 100.0;            // wei_time

    // 两阶段优化权重
    config.weight_surround_stage1 = 0.0;
    config.weight_topology_stage1 = 1000.0;
    config.weight_surround_stage2 = 7000.0;
    config.weight_topology_stage2 = 10000.0;

    // 安全参数
    config.safety_margin = 0.25;           // half_margin
    config.dynamic_clearance = 1.0;        // dyn_obs_clearance

    return config;
}

// 初始化车辆参数
VehicleParams getDefaultVehicleParams() {
    VehicleParams params;

    // 参考 swarm_8cars.launch 中的参数
    params.length = 4.8;
    params.width = 2.1;
    params.wheelbase = 3.0;
    params.max_velocity = 6.0;
    params.max_acceleration = 3.0;
    params.max_curvature = 0.3;
    params.d_cr = 1.3864;

    return params;
}

// 测试单车规划
bool testSingleCarPlanning(const CarConfig& car_config,
                           const std::shared_ptr<GridMap>& map,
                           const PlanningConfig& config,
                           const VehicleParams& params) {
    LOG(INFO) << "Testing single car planning for car " << car_config.id;

    // 创建规划器
    Planner planner;

    // 初始化
    if (!planner.initialize(params, config)) {
        LOG(ERROR) << "Failed to initialize planner for car " << car_config.id;
        return false;
    }

    // 设置地图
    planner.setMap(map);

    // 设置起点和终点
    VehicleState start_state;
    start_state.x = car_config.init_x;
    start_state.y = car_config.init_y;
    start_state.yaw = car_config.init_yaw;
    start_state.v = 0.0;
    start_state.a = 0.0;

    VehicleState goal_state;
    goal_state.x = car_config.target_x;
    goal_state.y = car_config.target_y;
    goal_state.yaw = car_config.target_yaw;
    goal_state.v = 0.0;
    goal_state.a = 0.0;

    // 规划
    PlanningResult result = planner.plan(start_state, goal_state);

    if (!result.success) {
        LOG(ERROR) << "Planning failed for car " << car_config.id
                   << ": " << result.error_message;
        return false;
    }

    LOG(INFO) << "Planning succeeded for car " << car_config.id
              << " in " << result.planning_time << " seconds, "
              << result.iterations << " iterations";

    return true;
}

// 测试多车规划（Ego-Centric，每辆车独立规划）
bool testMultiCarPlanning(const std::vector<CarConfig>& car_configs,
                          const std::shared_ptr<GridMap>& map,
                          const PlanningConfig& config,
                          const VehicleParams& params) {
    LOG(INFO) << "Testing multi-car planning with " << car_configs.size() << " cars";

    int success_count = 0;
    int total_count = car_configs.size();

    // 为每辆车创建规划器
    std::vector<std::unique_ptr<Planner>> planners;
    std::vector<PlanningResult> results;  // 存储所有规划结果用于可视化

    for (size_t i = 0; i < car_configs.size(); ++i) {
        planners.push_back(std::make_unique<Planner>());
        if (!planners[i]->initialize(params, config)) {
            LOG(ERROR) << "Failed to initialize planner for car " << car_configs[i].id;
            continue;
        }
        planners[i]->setMap(map);
    }

    // 规划每条轨迹
    for (size_t i = 0; i < car_configs.size(); ++i) {
        const auto& car_config = car_configs[i];

        VehicleState start_state;
        start_state.x = car_config.init_x;
        start_state.y = car_config.init_y;
        start_state.yaw = car_config.init_yaw;
        start_state.v = 0.0;
        start_state.a = 0.0;

        VehicleState goal_state;
        goal_state.x = car_config.target_x;
        goal_state.y = car_config.target_y;
        goal_state.yaw = car_config.target_yaw;
        goal_state.v = 0.0;
        goal_state.a = 0.0;

        PlanningResult result = planners[i]->plan(start_state, goal_state);
        results.push_back(result);  // 存储结果

        if (result.success) {
            success_count++;
            LOG(INFO) << "Car " << car_config.id << " planning succeeded ("
                      << result.planning_time << "s, "
                      << result.iterations << " iterations, "
                      << result.trajectory.size() << " points)";
        } else {
            LOG(ERROR) << "Car " << car_config.id << " planning failed: "
                       << result.error_message;
        }
    }

    LOG(INFO) << "Multi-car planning result: " << success_count << "/" << total_count
              << " cars succeeded";

#ifdef ENABLE_VISUALIZATION

    // 将规划结果输出到文本文件

    if (success_count > 0) {

        LOG(INFO) << "Saving planning results to file...";

        std::string output_file = "/workspace/ros/Interactive-Traj-Opt/figs/trajectory_data.txt";

        

        std::ofstream file(output_file);

        if (!file.is_open()) {

            LOG(ERROR) << "Failed to open file: " << output_file;

        } else {

            // 写入车辆数量

            file << "# Trajectory Data for Visualization\n";

            file << "# Format: vehicle_id, x, y, yaw, v, a, curvature, timestamp\n";

            file << "num_vehicles: " << success_count << "\n\n";



            // 写入每辆车的轨迹数据

            for (size_t i = 0; i < car_configs.size(); ++i) {

                if (!results[i].success) continue;

                

                file << "vehicle_id: " << car_configs[i].id << "\n";

                file << "label: Vehicle " << car_configs[i].id << "\n";

                file << "num_points: " << results[i].trajectory.size() << "\n";

                

                for (size_t j = 0; j < results[i].trajectory.size(); ++j) {

                    const auto& state = results[i].trajectory[j];

                    double timestamp = (j < results[i].timestamps.size()) ? results[i].timestamps[j] : 0.0;

                    

                    file << std::fixed << std::setprecision(6)

                          << state.x << ", " << state.y << ", " << state.yaw << ", "

                          << state.v << ", " << state.a << ", " << state.curvature << ", "

                          << timestamp << "\n";

                }

                file << "\n";

            }

            

            file.close();

            LOG(INFO) << "Trajectory data saved to: " << output_file;

        }

    }

#endif

    return success_count == total_count;
}

// 保存轨迹到文件
void saveTrajectoryToFile(const PlanningResult& result, const std::string& filename) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        LOG(ERROR) << "Failed to open file: " << filename;
        return;
    }

    file << "# x y yaw v a curvature timestamp\n";
    for (size_t i = 0; i < result.trajectory.size(); ++i) {
        const auto& state = result.trajectory[i];
        file << std::fixed << std::setprecision(6)
              << state.x << " " << state.y << " " << state.yaw << " "
              << state.v << " " << state.a << " " << state.curvature << " "
              << result.timestamps[i] << "\n";
    }

    file.close();
    LOG(INFO) << "Saved trajectory to " << filename;
}

int main(int argc, char** argv) {
    // 初始化日志
    initLogger("test_multi_car_planning", "/workspace/ros/Interactive-Traj-Opt/traj_opt_lib/logs");

    LOG(INFO) << "========================================";
    LOG(INFO) << "Multi-Car Planning Test";
    LOG(INFO) << "========================================";

    // 获取测试场景
    auto car_configs = get4CarScenario();

    // 创建地图
    auto map = createEmptyMap();

    // 获取配置
    PlanningConfig config = getDefaultPlanningConfig();
    VehicleParams params = getDefaultVehicleParams();

    LOG(INFO) << "Vehicle parameters: length=" << params.length
              << ", width=" << params.width
              << ", wheelbase=" << params.wheelbase
              << ", max_vel=" << params.max_velocity;

    // 测试1: 单车规划测试
    LOG(INFO) << "\n=== Test 1: Single Car Planning ===";
    bool test1_passed = testSingleCarPlanning(car_configs[0], map, config, params);
    LOG(INFO) << "Test 1: " << (test1_passed ? "PASSED" : "FAILED");

    // 测试2: 多车规划测试
    LOG(INFO) << "\n=== Test 2: 4-Car Planning ===";
    bool test2_passed = testMultiCarPlanning(car_configs, map, config, params);
    LOG(INFO) << "Test 2: " << (test2_passed ? "PASSED" : "FAILED");

    // 测试3: 带障碍物的地图
    LOG(INFO) << "\n=== Test 3: Planning with Obstacles ===";
    auto map_with_obstacles = createMapWithObstacles();
    bool test3_passed = testSingleCarPlanning(car_configs[0], map_with_obstacles, config, params);
    LOG(INFO) << "Test 3: " << (test3_passed ? "PASSED" : "FAILED");

    // 总结
    LOG(INFO) << "\n========================================";
    LOG(INFO) << "Test Summary";
    LOG(INFO) << "========================================";
    LOG(INFO) << "Test 1 (Single Car): " << (test1_passed ? "PASSED" : "FAILED");
    LOG(INFO) << "Test 2 (4-Car): " << (test2_passed ? "PASSED" : "FAILED");
    LOG(INFO) << "Test 3 (With Obstacles): " << (test3_passed ? "PASSED" : "FAILED");

    bool all_passed = test1_passed && test2_passed && test3_passed;
    LOG(INFO) << "Overall: " << (all_passed ? "ALL TESTS PASSED" : "SOME TESTS FAILED");

    // 关闭日志
    shutdownLogger();

    return all_passed ? 0 : 1;
}
