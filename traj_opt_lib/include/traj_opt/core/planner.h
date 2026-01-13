#ifndef TRAJ_OPT_PLANNER_H
#define TRAJ_OPT_PLANNER_H

#include <memory>
#include <chrono>
#include <Eigen/Eigen>

#include "trajectory.h"
#include "min_jerk_opt.h"
#include "../interfaces/planner_interface.h"
#include "../path_searching/kino_astar.h"
#include "../optimization/traj_optimizer.h"
#include "../utils/logger.h"
#include "../utils/SplineTrajectory.hpp"

namespace traj_opt {

/**
 * @brief Planner - 主规划器
 *
 * 实现 PlannerInterface 接口，集成路径搜索和轨迹优化
 */
class Planner : public PlannerInterface {
public:
    Planner() = default;
    ~Planner() = default;

    /**
     * @brief 初始化规划器
     * @param params 车辆参数
     * @param config 规划配置
     * @return 是否成功
     */
    bool initialize(const VehicleParams& params, const PlanningConfig& config) override;

    /**
     * @brief 设置地图
     * @param map 地图接口
     */
    void setMap(const std::shared_ptr<MapInterface>& map) override;

    /**
     * @brief 设置参考路径
     * @param ref_path 参考路径点
     */
    void setReferencePath(const std::vector<ReferencePoint>& ref_path) override;

    /**
     * @brief 设置障碍物
     * @param obstacles 障碍物列表
     */
    void setObstacles(const std::vector<Obstacle>& obstacles) override;

    /**
     * @brief 设置环境车辆预测轨迹
     * @param trajectories 预测轨迹列表
     */
    void setPredictedTrajectories(const std::vector<PredictedTrajectory>& trajectories) override;

    /**
     * @brief 设置协同车辆列表
     * @param cooperative_vehicles 协同车辆列表（由外部算法识别）
     */
    void setCooperativeVehicles(const std::vector<CooperativeVehicle>& cooperative_vehicles);

    /**
     * @brief 规划轨迹
     * @param start_state 起始状态
     * @param goal_state 目标状态
     * @return 规划结果
     */
    PlanningResult plan(const VehicleState& start_state,
                        const VehicleState& goal_state) override;

    /**
     * @brief 获取安全走廊
     * @return 安全走廊顶点列表
     */
    std::vector<std::vector<Eigen::Vector2d>> getSafetyCorridors() const override;

    /**
     * @brief 获取路径点
     * @return 路径点列表
     */
    std::vector<ReferencePoint> getPathPoints() const override;

private:
    // 配置和参数
    VehicleParams params_;
    PlanningConfig config_;
    bool initialized_;

    // 地图和环境信息
    std::shared_ptr<MapInterface> map_;
    std::vector<Obstacle> obstacles_;
    std::vector<PredictedTrajectory> predicted_trajs_;
    std::vector<ReferencePoint> ref_path_;

    // 路径搜索器
    traj_opt::KinoAstar kino_astar_;

    // 轨迹优化器
    TrajectoryOptimizer traj_optimizer_;

    // 结果数据
    Trajectory trajectory_;
    std::vector<std::vector<Eigen::Vector2d>> safety_corridors_;
    std::vector<ReferencePoint> path_points_;

    /**
     * @brief 路径搜索阶段
     * @param start_state 起始状态
     * @param goal_state 目标状态
     * @return 搜索到的路径点
     */
    std::vector<Eigen::Vector2d> searchPath(const VehicleState& start_state,
                                             const VehicleState& goal_state);

    /**
     * @brief 使用 SplineTrajectory 生成初始路径
     * @param start_state 起始状态
     * @param goal_state 目标状态
     * @return 生成的路径点
     */
    std::vector<Eigen::Vector2d> generateSplinePath(const VehicleState& start_state,
                                                      const VehicleState& goal_state);

    /**
     * @brief 轨迹优化阶段
     * @param start_state 起始状态
     * @param goal_state 目标状态
     * @param path_points 路径点
     * @return 优化后的轨迹
     */
    Trajectory optimizeTrajectory(const VehicleState& start_state,
                                   const VehicleState& goal_state,
                                   const std::vector<Eigen::Vector2d>& path_points);

    /**
     * @brief 判断方向 (前进/后退)
     * @param start_pos 起始位置
     * @param goal_pos 目标位置
     * @return 方向标志 (1: 前进, -1: 后退)
     */
    int determineDirection(const Eigen::Vector2d& start_pos,
                           const Eigen::Vector2d& goal_pos);

    /**
     * @brief 将路径点转换为初始内点和持续时间
     * @param path_points 路径点
     * @param inner_pts 输出内点
     * @param durations 输出持续时间
     */
    void convertPathToInitParams(const std::vector<Eigen::Vector2d>& path_points,
                                  Eigen::MatrixXd& inner_pts,
                                  Eigen::VectorXd& durations);

    /**
     * @brief 从轨迹提取可视化数据
     */
    void extractVisualizationData();

    /**
     * @brief 检查规划输入是否有效
     */
    bool validateInput(const VehicleState& start_state, const VehicleState& goal_state);

    /**
     * @brief 转换 VehicleState 到 Eigen::MatrixXd
     */
    Eigen::MatrixXd convertStateToMatrix(const VehicleState& state);

    /**
     * @brief 从轨迹提取状态序列
     */
    std::vector<VehicleState> extractTrajectoryStates(const Trajectory& traj);
};

} // namespace traj_opt

#endif // TRAJ_OPT_PLANNER_H