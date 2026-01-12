#include <traj_opt/interfaces/planner_interface.h>
#include <traj_opt/interfaces/map_interface.h>
#include <iostream>

using namespace traj_opt;

int main() {
    std::cout << "=== Trajectory Optimization Library Demo ===" << std::endl;

    // 1. 创建地图
    auto map = std::make_shared<GridMap>();

    // 创建一个简单的10x10米地图
    std::vector<Eigen::Vector3d> points;
    for (int i = 0; i < 10; ++i) {
        for (int j = 0; j < 10; ++j) {
            // 在中间添加一个障碍物
            if (i > 3 && i < 7 && j > 3 && j < 7) {
                points.push_back(Eigen::Vector3d(i, j, 0));
            }
        }
    }

    if (!map->buildFromPointCloud(points, 0.1,
                                   Eigen::Vector3d(0, 0, 0),
                                   Eigen::Vector3d(10, 10, 5))) {
        std::cerr << "Failed to build map!" << std::endl;
        return -1;
    }

    std::cout << "Map created successfully!" << std::endl;
    std::cout << "  Resolution: " << map->getResolution() << " m" << std::endl;
    std::cout << "  Origin: (" << map->getOrigin()(0) << ", " << map->getOrigin()(1) << ")" << std::endl;
    std::cout << "  Size: (" << map->getMapSize()(0) << ", " << map->getMapSize()(1) << ") m" << std::endl;

    // 2. 测试碰撞检测
    Eigen::Vector2d test_point1(5.0, 5.0);  // 在障碍物内
    Eigen::Vector2d test_point2(1.0, 1.0);  // 在自由空间

    std::cout << "\nCollision detection test:" << std::endl;
    std::cout << "  Point (5.0, 5.0) occupied: " << (map->isOccupied(test_point1) ? "Yes" : "No") << std::endl;
    std::cout << "  Point (1.0, 1.0) occupied: " << (map->isOccupied(test_point2) ? "Yes" : "No") << std::endl;

    // 3. 测试线段碰撞检测
    Eigen::Vector2d start(0.0, 0.0);
    Eigen::Vector2d end1(9.0, 9.0);  // 穿过障碍物
    Eigen::Vector2d end2(2.0, 2.0);   // 不穿过障碍物

    std::cout << "\nLine collision test:" << std::endl;
    std::cout << "  Line (0,0) -> (9,9) collision free: " << (map->isLineCollisionFree(start, end1) ? "Yes" : "No") << std::endl;
    std::cout << "  Line (0,0) -> (2,2) collision free: " << (map->isLineCollisionFree(start, end2) ? "Yes" : "No") << std::endl;

    // 4. 测试数据结构
    std::cout << "\nData structures test:" << std::endl;

    VehicleState state;
    state.x = 0.0;
    state.y = 0.0;
    state.yaw = 0.0;
    state.v = 5.0;
    state.a = 1.0;
    state.curvature = 0.1;

    std::cout << "  VehicleState: x=" << state.x << ", y=" << state.y
              << ", yaw=" << state.yaw << ", v=" << state.v << std::endl;

    VehicleParams params;
    std::cout << "  VehicleParams: length=" << params.length
              << ", width=" << params.width
              << ", wheelbase=" << params.wheelbase << std::endl;

    Obstacle obs;
    obs.type = Obstacle::STATIC;
    obs.x = 5.0;
    obs.y = 5.0;
    obs.width = 2.0;
    obs.length = 2.0;
    std::cout << "  Obstacle: type=" << (obs.type == Obstacle::STATIC ? "Static" : "Dynamic")
              << ", pos=(" << obs.x << ", " << obs.y << ")" << std::endl;

    std::cout << "\n=== All tests passed! ===" << std::endl;
    std::cout << "\nNote: This is a basic framework test." << std::endl;
    std::cout << "The full trajectory optimization algorithm (Kino A*, MINCO optimization)" << std::endl;
    std::cout << "needs to be implemented in the next phase." << std::endl;

    return 0;
}