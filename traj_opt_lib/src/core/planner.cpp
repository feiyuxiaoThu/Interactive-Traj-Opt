#include "traj_opt/utils/logger.h"
#include "traj_opt/core/planner.h"
#include <cmath>

namespace traj_opt {

bool Planner::initialize(const VehicleParams& params, const PlanningConfig& config) {
    params_ = params;
    config_ = config;
    initialized_ = true;

    // 初始化路径搜索器
    kino_astar_.init("");

    // 初始化轨迹优化器
    traj_optimizer_.initialize(config_, params_);

    LOG(INFO) << "Planner initialized successfully";
    LOG(INFO) << "Vehicle: length=" << params_.length << ", width=" << params_.width
              << ", wheelbase=" << params_.wheelbase;
    LOG(INFO) << "Planning: time_budget=" << config_.time_budget
              << ", traj_piece_duration=" << config_.traj_piece_duration;

    return true;
}

void Planner::setMap(const std::shared_ptr<MapInterface>& map) {
    map_ = map;
    auto grid_map = std::dynamic_pointer_cast<GridMap>(map);
    if (grid_map) {
        kino_astar_.setMap(grid_map);
    }
    LOG(INFO) << "Map set";
}

void Planner::setReferencePath(const std::vector<ReferencePoint>& ref_path) {
    ref_path_ = ref_path;
    LOG(INFO) << "Reference path set with " << ref_path.size() << " points";
}

void Planner::setObstacles(const std::vector<Obstacle>& obstacles) {
    obstacles_ = obstacles;
    LOG(INFO) << "Obstacles set: " << obstacles.size() << " obstacles";
}

void Planner::setPredictedTrajectories(const std::vector<PredictedTrajectory>& trajectories) {
    predicted_trajs_ = trajectories;
    LOG(INFO) << "Predicted trajectories set: " << trajectories.size() << " trajectories";
}

void Planner::setCooperativeVehicles(const std::vector<CooperativeVehicle>& cooperative_vehicles) {
    config_.cooperative_vehicles = cooperative_vehicles;
    LOG(INFO) << "Cooperative vehicles set: " << cooperative_vehicles.size() << " vehicles";
    for (const auto& coop : cooperative_vehicles) {
        LOG(INFO) << "  Vehicle " << coop.vehicle_id << ": priority=" << coop.priority
                  << ", distance=" << coop.interaction_distance << "m";
    }
}

PlanningResult Planner::plan(const VehicleState& start_state,
                             const VehicleState& goal_state) {
    PlanningResult result;
    result.success = false;

    auto start_time = std::chrono::high_resolution_clock::now();

    // 验证输入
    if (!validateInput(start_state, goal_state)) {
        result.error_message = "Invalid input states";
        return result;
    }

    LOG(INFO) << "Planning from (" << start_state.x << ", " << start_state.y << ", " << start_state.yaw
             << ") to (" << goal_state.x << ", " << goal_state.y << ", " << goal_state.yaw << ")";

    // 阶段1: 路径生成
    LOG(INFO) << "Stage 1: Path generation...";
    std::vector<Eigen::Vector2d> path_points;
    if (config_.use_kino_astar) {
        LOG(INFO) << "Using Kino A* for path search";
        path_points = searchPath(start_state, goal_state);
        if (path_points.empty()) {
            result.error_message = "Kino A* path search failed";
            LOG(ERROR) << "Kino A* path search failed";
            return result;
        }
    } else {
        LOG(INFO) << "Using SplineTrajectory for path generation";
        path_points = generateSplinePath(start_state, goal_state);
        if (path_points.empty()) {
            result.error_message = "SplineTrajectory path generation failed";
            LOG(ERROR) << "SplineTrajectory path generation failed";
            return result;
        }
    }

    LOG(INFO) << "Path generation completed: " << path_points.size() << " waypoints";

    // 阶段2: 轨迹优化
    LOG(INFO) << "Stage 2: Trajectory optimization...";
    trajectory_ = optimizeTrajectory(start_state, goal_state, path_points);

    if (trajectory_.getPieceNum() == 0) {
        result.error_message = "Trajectory optimization failed";
        LOG(ERROR) << "Trajectory optimization failed";
        return result;
    }

    LOG(INFO) << "Trajectory optimization completed: " << trajectory_.getPieceNum() << " pieces";

    // 提取可视化数据
    extractVisualizationData();

    // 提取轨迹状态
    result.trajectory = extractTrajectoryStates(trajectory_);

    // 提取时间戳
    double total_duration = trajectory_.getTotalDuration();
    int num_points = result.trajectory.size();
    result.timestamps.resize(num_points);
    for (int i = 0; i < num_points; ++i) {
        result.timestamps[i] = total_duration * i / (num_points - 1);
    }

    // 设置路径点
    result.path_points = path_points_;

    // 设置安全走廊
    result.safety_corridors = safety_corridors_;

    // 计算规划时间
    auto end_time = std::chrono::high_resolution_clock::now();
    result.planning_time = std::chrono::duration<double>(end_time - start_time).count();

    // 获取优化统计信息
    result.iterations = traj_optimizer_.getIterations();

    result.success = true;
    LOG(INFO) << "Planning succeeded in " << result.planning_time << " seconds, "
             << result.iterations << " iterations";

    return result;
}

std::vector<std::vector<Eigen::Vector2d>> Planner::getSafetyCorridors() const {
    return safety_corridors_;
}

std::vector<ReferencePoint> Planner::getPathPoints() const {
    return path_points_;
}

std::vector<Eigen::Vector2d> Planner::searchPath(const VehicleState& start_state,
                                                   const VehicleState& goal_state) {
    // 调用 Kino A* 路径搜索
    Eigen::Vector4d start_vec(start_state.x, start_state.y, start_state.yaw, start_state.v);
    Eigen::Vector4d goal_vec(goal_state.x, goal_state.y, goal_state.yaw, goal_state.v);
    Eigen::Vector2d init_ctrl(0.0, 0.0);
    int status = kino_astar_.search(start_vec, init_ctrl, goal_vec, false);

    if (status != traj_opt::KinoAstar::REACH_END) {
        LOG(WARNING) << "Kino A* search failed with status: " << status;
        return {};
    }

    // 获取路径点
    std::vector<Eigen::Vector3d> path_points_kino;
    kino_astar_.getKinoNode(path_points_kino);
    std::vector<Eigen::Vector2d> path_points;

    for (const auto& pt : path_points_kino) {
        path_points.push_back(Eigen::Vector2d(pt[0], pt[1]));
    }

    return path_points;
}

Trajectory Planner::optimizeTrajectory(const VehicleState& start_state,
                                        const VehicleState& goal_state,
                                        const std::vector<Eigen::Vector2d>& path_points) {
    // 判断方向
    Eigen::Vector2d start_pos(start_state.x, start_state.y);
    Eigen::Vector2d goal_pos(goal_state.x, goal_state.y);
    int singularity = determineDirection(start_pos, goal_pos);

    // 转换路径点为初始参数
    Eigen::MatrixXd inner_pts;
    Eigen::VectorXd durations;
    convertPathToInitParams(path_points, inner_pts, durations);

    // 调用轨迹优化器
    Trajectory traj = traj_optimizer_.optimize(start_state, goal_state,
                                                inner_pts, durations, singularity,
                                                obstacles_, predicted_trajs_,
                                                config_.cooperative_vehicles, map_);

    return traj;
}

int Planner::determineDirection(const Eigen::Vector2d& start_pos,
                                  const Eigen::Vector2d& goal_pos) {
    Eigen::Vector2d diff = goal_pos - start_pos;
    double dot_product = diff.x() * std::cos(0) + diff.y() * std::sin(0);

    // 如果目标在前进方向，返回 1；否则返回 -1
    return (dot_product >= 0) ? 1 : -1;
}

void Planner::convertPathToInitParams(const std::vector<Eigen::Vector2d>& path_points,
                                       Eigen::MatrixXd& inner_pts,
                                       Eigen::VectorXd& durations) {
    int N = path_points.size() - 1;  // 段数

    if (N <= 0) {
        inner_pts.resize(2, 0);
        durations.resize(0);
        return;
    }

    // 内点（不包括起点和终点）
    inner_pts.resize(2, N - 1);
    for (int i = 1; i < N; ++i) {
        inner_pts.col(i - 1) = path_points[i];
    }

    // 计算每段的持续时间
    durations.resize(N);
    for (int i = 0; i < N; ++i) {
        double dist = (path_points[i + 1] - path_points[i]).norm();
        // 使用平均速度估算时间
        double avg_vel = params_.max_velocity * 0.5;  // 使用 50% 最大速度
        durations(i) = std::max(dist / avg_vel, config_.traj_piece_duration * 0.1);
    }
}

void Planner::extractVisualizationData() {
    path_points_.clear();
    safety_corridors_.clear();

    // 提取路径点
    int num_pieces = trajectory_.getPieceNum();
    double total_duration = trajectory_.getTotalDuration();
    int num_samples = 50;  // 采样点数

    for (int i = 0; i <= num_samples; ++i) {
        double t = total_duration * i / num_samples;
        Eigen::Vector2d pos = trajectory_.getPos(t);
        double yaw = trajectory_.getAngle(t);
        double curv = trajectory_.getCurv(t);

        ReferencePoint ref_pt;
        ref_pt.x = pos(0);
        ref_pt.y = pos(1);
        ref_pt.yaw = yaw;
        ref_pt.curvature = curv;
        ref_pt.s = t;

        path_points_.push_back(ref_pt);
    }

    // 提取安全走廊（使用车辆边界）
    for (int i = 0; i < num_samples; ++i) {
        double t = total_duration * i / num_samples;
        std::vector<Eigen::Vector2d> vertices =
            trajectory_.setBoundObs(t, params_.length, params_.width);
        safety_corridors_.push_back(vertices);
    }
}

bool Planner::validateInput(const VehicleState& start_state, const VehicleState& goal_state) {
    // 检查速度是否有效
    if (start_state.v < -params_.max_velocity || start_state.v > params_.max_velocity) {
        LOG(ERROR) << "Invalid start velocity: " << start_state.v << " (max: " << params_.max_velocity << ")";
        return false;
    }

    if (goal_state.v < -params_.max_velocity || goal_state.v > params_.max_velocity) {
        LOG(ERROR) << "Invalid goal velocity: " << goal_state.v << " (max: " << params_.max_velocity << ")";
        return false;
    }

    // 检查航向角是否有效
    if (std::abs(start_state.yaw) > M_PI) {
        LOG(ERROR) << "Invalid start yaw: " << start_state.yaw;
        return false;
    }

    if (std::abs(goal_state.yaw) > M_PI) {
        LOG(ERROR) << "Invalid goal yaw: " << goal_state.yaw;
        return false;
    }

    return true;
}

Eigen::MatrixXd Planner::convertStateToMatrix(const VehicleState& state) {
    Eigen::MatrixXd state_mat(2, 3);

    state_mat(0, 0) = state.x;
    state_mat(1, 0) = state.y;

    state_mat(0, 1) = state.v * std::cos(state.yaw);
    state_mat(1, 1) = state.v * std::sin(state.yaw);

    state_mat(0, 2) = state.a * std::cos(state.yaw);
    state_mat(1, 2) = state.a * std::sin(state.yaw);

    return state_mat;
}

std::vector<VehicleState> Planner::extractTrajectoryStates(const Trajectory& traj) {
    std::vector<VehicleState> states;

    double total_duration = traj.getTotalDuration();
    int num_samples = 100;  // 采样点数

    for (int i = 0; i <= num_samples; ++i) {
        double t = total_duration * i / num_samples;

        VehicleState state;
        Eigen::Vector2d pos = traj.getPos(t);
        state.x = pos(0);
        state.y = pos(1);
        state.yaw = traj.getAngle(t);
        state.v = traj.getVel(t);
        state.a = traj.getAcc(t);
        state.curvature = traj.getCurv(t);

        states.push_back(state);
    }

    return states;
}

std::vector<Eigen::Vector2d> Planner::generateSplinePath(const VehicleState& start_state,
                                                          const VehicleState& goal_state) {
    std::vector<Eigen::Vector2d> path_points;

    // 计算起点和终点之间的距离
    Eigen::Vector2d start_pos(start_state.x, start_state.y);
    Eigen::Vector2d goal_pos(goal_state.x, goal_state.y);
    double distance = (goal_pos - start_pos).norm();

    // 如果距离很小，直接返回起点和终点
    if (distance < 0.1) {
        path_points.push_back(start_pos);
        path_points.push_back(goal_pos);
        return path_points;
    }

    // 计算中间点的数量
    int num_segments = std::max(5, int(distance / 5.0));  // 每 5 米一个段
    num_segments = std::min(num_segments, 20);  // 最多 20 个段

    // 使用 SplineTrajectory 生成平滑路径
    std::vector<double> t_points;
    SplineTrajectory::SplineVector<SplineTrajectory::CubicSplineND<2>::VectorType> spatial_points;

    // 添加起点
    t_points.push_back(0.0);
    SplineTrajectory::CubicSplineND<2>::VectorType start_vec;
    start_vec << start_state.x, start_state.y;
    spatial_points.push_back(start_vec);

    // 添加中间点（线性插值）
    for (int i = 1; i < num_segments; ++i) {
        double alpha = double(i) / double(num_segments);
        Eigen::Vector2d interp_pos = (1.0 - alpha) * start_pos + alpha * goal_pos;
        t_points.push_back(alpha);
        SplineTrajectory::CubicSplineND<2>::VectorType vec;
        vec << interp_pos(0), interp_pos(1);
        spatial_points.push_back(vec);
    }

    // 添加终点
    t_points.push_back(1.0);
    SplineTrajectory::CubicSplineND<2>::VectorType goal_vec;
    goal_vec << goal_state.x, goal_state.y;
    spatial_points.push_back(goal_vec);

    // 设置边界条件
    SplineTrajectory::BoundaryConditions<2> bc;
    SplineTrajectory::CubicSplineND<2>::VectorType start_vel, end_vel;
    start_vel << start_state.v * std::cos(start_state.yaw),
                start_state.v * std::sin(start_state.yaw);
    end_vel << goal_state.v * std::cos(goal_state.yaw),
              goal_state.v * std::sin(goal_state.yaw);
    bc.start_velocity = start_vel;
    bc.end_velocity = end_vel;

    // 创建三次样条
    SplineTrajectory::CubicSplineND<2> spline(t_points, spatial_points, bc);

    // 获取轨迹并采样路径点
    const auto& trajectory = spline.getTrajectory();
    int num_samples = std::max(20, num_segments * 3);
    for (int i = 0; i <= num_samples; ++i) {
        double t = double(i) / double(num_samples);
        SplineTrajectory::CubicSplineND<2>::VectorType pos = trajectory.getPos(t);
        path_points.push_back(Eigen::Vector2d(pos(0), pos(1)));
    }

    return path_points;
}

} // namespace traj_opt