#ifndef TRAJ_OPT_PLANNER_INTERFACE_H
#define TRAJ_OPT_PLANNER_INTERFACE_H

#include <Eigen/Eigen>
#include <vector>
#include <memory>
#include <string>

namespace traj_opt {

// 车辆状态
struct VehicleState {
    double x;           // 位置x (m)
    double y;           // 位置y (m)
    double yaw;         // 航向角 (rad)
    double v;           // 速度 (m/s)
    double a;           // 加速度 (m/s²)
    double curvature;   // 曲率 (1/m)

    VehicleState() : x(0), y(0), yaw(0), v(0), a(0), curvature(0) {}

    VehicleState(double x_, double y_, double yaw_, double v_ = 0.0,
                 double a_ = 0.0, double curvature_ = 0.0)
        : x(x_), y(y_), yaw(yaw_), v(v_), a(a_), curvature(curvature_) {}
};

// 车辆参数
struct VehicleParams {
    double length;          // 车辆长度 (m)
    double width;           // 车辆宽度 (m)
    double wheelbase;       // 轴距 (m)
    double max_velocity;    // 最大速度 (m/s)
    double max_acceleration;// 最大加速度 (m/s²)
    double max_curvature;   // 最大曲率 (1/m)
    double d_cr;            // 质心到后轴距离 (m)

    VehicleParams() : length(4.8), width(2.1), wheelbase(3.0),
                      max_velocity(6.0), max_acceleration(3.0),
                      max_curvature(0.3), d_cr(1.3864) {}
};

// 参考路径点
struct ReferencePoint {
    double x;           // 位置x (m)
    double y;           // 位置y (m)
    double yaw;         // 航向角 (rad)
    double curvature;   // 曲率 (1/m)
    double s;           // 弧长参数 (m)

    ReferencePoint() : x(0), y(0), yaw(0), curvature(0), s(0) {}

    ReferencePoint(double x_, double y_, double yaw_, double curvature_ = 0.0, double s_ = 0.0)
        : x(x_), y(y_), yaw(yaw_), curvature(curvature_), s(s_) {}
};

// 障碍物信息
struct Obstacle {
    enum Type {
        STATIC,     // 静态障碍物
        DYNAMIC     // 动态障碍物
    };

    Type type;
    double x, y;            // 中心位置 (m)
    double width, length;   // 尺寸 (m)
    double yaw;             // 朝向 (rad)
    double vx, vy;          // 速度 (m/s，仅动态障碍物)

    Obstacle() : type(STATIC), x(0), y(0), width(0), length(0),
                 yaw(0), vx(0), vy(0) {}

    Obstacle(Type type_, double x_, double y_, double width_, double length_,
             double yaw_ = 0.0, double vx_ = 0.0, double vy_ = 0.0)
        : type(type_), x(x_), y(y_), width(width_), length(length_),
          yaw(yaw_), vx(vx_), vy(vy_) {}
};

// 环境车辆预测轨迹
struct PredictedTrajectory {
    int vehicle_id;                         // 车辆ID
    std::vector<VehicleState> states;       // 状态序列
    std::vector<double> timestamps;         // 时间戳序列 (s)

    PredictedTrajectory() : vehicle_id(-1) {}

    PredictedTrajectory(int id) : vehicle_id(id) {}
};

// 协同车辆信息
struct CooperativeVehicle {
    int vehicle_id;                         // 车辆ID
    int priority;                           // 优先级 (1: 本车优先, -1: 对方优先)
    double interaction_distance;            // 交互距离 (m)
    double interaction_time;                // 交互时间 (s)

    CooperativeVehicle() : vehicle_id(-1), priority(0), 
                         interaction_distance(0.0), interaction_time(0.0) {}

    CooperativeVehicle(int id, int p) : vehicle_id(id), priority(p),
                                        interaction_distance(0.0), interaction_time(0.0) {}
};

// 规划结果
struct PlanningResult {
    bool success;                           // 规划是否成功
    std::string error_message;              // 错误信息

    // 优化后的轨迹
    std::vector<VehicleState> trajectory;   // 轨迹状态序列
    std::vector<double> timestamps;         // 时间戳序列 (s)

    // 可视化数据
    std::vector<ReferencePoint> path_points;          // 路径点
    std::vector<std::vector<Eigen::Vector2d>> safety_corridors; // 安全走廊

    // 统计信息
    double planning_time;                   // 规划耗时 (s)
    int iterations;                         // 优化迭代次数

    PlanningResult() : success(false), planning_time(0), iterations(0) {}
};

// 规划配置
struct PlanningConfig {
    // 时间参数
    double time_budget;             // 时间预算 (s)
    double traj_piece_duration;     // 轨迹段持续时间 (s)
    int traj_resolution;            // 轨迹分辨率

    // 路径搜索参数
    double search_horizon;          // 搜索范围 (m)
    double yaw_resolution;          // 角度分辨率 (rad)
    double lambda_heuristic;        // 启发式权重
    int max_search_time;            // 最大搜索时间 (ms)
    bool use_kino_astar;            // 是否使用 Kino A* 搜索（true: 使用 Kino A*, false: 使用 SplineTrajectory）

    // 优化权重
    double weight_smoothness;       // 平滑性权重
    double weight_feasibility;      // 可行性权重
    double weight_obstacle;         // 障碍物避障权重
    double weight_topology;         // 拓扑约束权重
    double weight_time;             // 时间权重

    // 安全参数
    double safety_margin;           // 安全距离 (m)
    double dynamic_clearance;       // 动态障碍物安全距离 (m)

    // 两阶段优化权重
    double weight_surround_stage1;  // 第一阶段障碍物权重
    double weight_topology_stage1;  // 第一阶段拓扑权重
    double weight_surround_stage2;  // 第二阶段障碍物权重
    double weight_topology_stage2;  // 第二阶段拓扑权重
    double weight_uniform;          // 均匀时间权重

    // 协同车辆配置
    std::vector<CooperativeVehicle> cooperative_vehicles;  // 协同车辆列表
    double cooperative_distance_threshold;  // 协同距离阈值 (m)
    double cooperative_time_threshold;     // 协同时间阈值 (s)
    bool auto_identify_cooperative;         // 是否自动识别协同车辆

    // 多车协同决策矩阵 (与原始代码保持一致)
    // decision_int_matrix_(i, j) = 1: ego 车优先
    // decision_int_matrix_(i, j) = -1: sur 车优先
    // decision_int_matrix_(i, j) = 0: 无约束（作为普通动态障碍物）
    Eigen::MatrixXi decision_int_matrix;

    PlanningConfig()
        : time_budget(1.5), traj_piece_duration(2.5), traj_resolution(8),
          search_horizon(50.0), yaw_resolution(0.3), lambda_heuristic(5.0),
          max_search_time(1000.1), use_kino_astar(true),
          weight_smoothness(100.0), weight_feasibility(1000.0),
          weight_obstacle(7000.0), weight_topology(10000.0), weight_time(100.0),
          safety_margin(0.25), dynamic_clearance(1.0),
          weight_surround_stage1(0.0), weight_topology_stage1(1000.0),
          weight_surround_stage2(7000.0), weight_topology_stage2(10000.0),
          weight_uniform(100.0),
          cooperative_distance_threshold(15.0), cooperative_time_threshold(5.0),
          auto_identify_cooperative(true) {}
};

// 地图接口
class MapInterface {
public:
    virtual ~MapInterface() = default;

    // 检查点是否在障碍物内
    virtual bool isOccupied(const Eigen::Vector2d& point) const = 0;

    // 检查线段是否碰撞
    virtual bool isLineCollisionFree(const Eigen::Vector2d& start,
                                     const Eigen::Vector2d& end) const = 0;

    // 获取地图分辨率
    virtual double getResolution() const = 0;

    // 获取地图原点
    virtual Eigen::Vector2d getOrigin() const = 0;

    // 获取地图尺寸
    virtual Eigen::Vector2d getMapSize() const = 0;
};

// 规划器接口
class PlannerInterface {
public:
    virtual ~PlannerInterface() = default;

    // 初始化
    virtual bool initialize(const VehicleParams& params,
                           const PlanningConfig& config) = 0;

    // 设置地图
    virtual void setMap(const std::shared_ptr<MapInterface>& map) = 0;

    // 设置参考路径
    virtual void setReferencePath(const std::vector<ReferencePoint>& ref_path) = 0;

    // 设置障碍物
    virtual void setObstacles(const std::vector<Obstacle>& obstacles) = 0;

    // 设置环境车辆预测轨迹
    virtual void setPredictedTrajectories(
        const std::vector<PredictedTrajectory>& trajectories) = 0;

    // 规划
    virtual PlanningResult plan(const VehicleState& start_state,
                                const VehicleState& goal_state) = 0;

    // 获取可视化数据
    virtual std::vector<std::vector<Eigen::Vector2d>> getSafetyCorridors() const = 0;
    virtual std::vector<ReferencePoint> getPathPoints() const = 0;
};

} // namespace traj_opt

#endif // TRAJ_OPT_PLANNER_INTERFACE_H