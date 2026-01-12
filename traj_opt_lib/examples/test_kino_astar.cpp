#include <traj_opt/utils/logger.h>
#include <traj_opt/path_searching/kino_astar.h>
#include <traj_opt/interfaces/map_interface.h>
#include <iostream>
#include <fstream>
#include <Eigen/Eigen>

using namespace traj_opt;

int main() {
    // 初始化日志
    initLogger("test_kino_astar", "/workspace/ros/Interactive-Traj-Opt/traj_opt_lib/logs");

    LOG(INFO) << "=== Kino A* Path Search Test ===" << std::endl;

    // 创建空地图
    auto map = std::make_shared<GridMap>();
    std::vector<int> grid_data;
    int grid_size = 200; // 100米 / 0.5米分辨率
    grid_data.resize(grid_size * grid_size, 0); // 空地图
    map->buildFromGridData(grid_data, 0.5, Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(100.0, 100.0, 0.0));

    // 创建 Kino A* 搜索器
    KinoAstar astar;
    astar.init("");
    astar.setMap(map);

    // 测试场景1：简单直线
    LOG(INFO) << "\n=== Test 1: Simple straight line ===" << std::endl;
    Eigen::Vector4d start_state(10.0, 10.0, 0.0, 2.0); // x, y, yaw, v
    Eigen::Vector4d goal_state(90.0, 10.0, 0.0, 2.0);
    Eigen::Vector2d init_ctrl(0.0, 0.0);

    int status = astar.search(start_state, init_ctrl, goal_state, false);

    if (status == KinoAstar::REACH_END) {
        std::vector<Eigen::Vector3d> path_points;
        astar.getKinoNode(path_points);
        std::cout << "Path found: " << path_points.size() << " points" << std::endl;

        std::ofstream out_file1("kino_astar_path_simple.txt");
        for (const auto& state : path_points) {
            out_file1 << state[0] << " " << state[1] << " " << state[2] << std::endl;
        }
        out_file1.close();
        std::cout << "Path saved to kino_astar_path_simple.txt" << std::endl;
    } else if (status == KinoAstar::NO_PATH) {
        LOG(ERROR) << "Failed to find path";
    } else {
        LOG(WARNING) << "Search returned status: " << status;
    }

    astar.reset();

    // 测试场景2：带障碍物
    LOG(INFO) << "\n=== Test 2: With obstacles ===" << std::endl;
    
    // 创建带障碍物的地图
    std::vector<int> grid_data_with_obs;
    grid_data_with_obs.resize(grid_size * grid_size, 0);
    
    // 添加障碍物
    for (double x = 45.0; x <= 55.0; x += 0.5) {
        for (double y = 5.0; y <= 15.0; y += 0.5) {
            int idx = static_cast<int>(x / 0.5) + static_cast<int>(y / 0.5) * grid_size;
            if (idx < grid_data_with_obs.size()) {
                grid_data_with_obs[idx] = 1;
            }
        }
    }
    
    auto map_with_obs = std::make_shared<GridMap>();
    map_with_obs->buildFromGridData(grid_data_with_obs, 0.5, Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(100.0, 100.0, 0.0));
    astar.setMap(map_with_obs);

    status = astar.search(start_state, init_ctrl, goal_state, false);

    if (status == KinoAstar::REACH_END) {
        std::vector<Eigen::Vector3d> path_points;
        astar.getKinoNode(path_points);
        std::cout << "Path found with obstacles: " << path_points.size() << " points" << std::endl;

        std::ofstream out_file2("kino_astar_path_with_obs.txt");
        for (const auto& state : path_points) {
            out_file2 << state[0] << " " << state[1] << " " << state[2] << std::endl;
        }
        out_file2.close();
        std::cout << "Path saved to kino_astar_path_with_obs.txt" << std::endl;
    } else if (status == KinoAstar::NO_PATH) {
        LOG(ERROR) << "Failed to find path with obstacles";
    } else {
        LOG(WARNING) << "Search returned status: " << status;
    }

    std::cout << "\n=== Test completed ===" << std::endl;

    shutdownLogger();
    return 0;
}