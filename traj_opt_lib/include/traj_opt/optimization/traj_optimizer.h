#ifndef TRAJ_OPT_TRAJ_OPTIMIZER_H
#define TRAJ_OPT_TRAJ_OPTIMIZER_H

#include <Eigen/Eigen>
#include <vector>
#include <memory>

#include "../core/trajectory.h"
#include "../core/min_jerk_opt.h"
#include "../interfaces/planner_interface.h"
#include "lbfgs/lbfgs.hpp"

namespace traj_opt {

/**
 * @brief TrajectoryOptimizer - 轨迹优化器 (Ego-Centric 框架)
 *
 * 只优化自身车辆轨迹，将其他车辆视为动态障碍物
 */
class TrajectoryOptimizer {
public:
    TrajectoryOptimizer() = default;
    ~TrajectoryOptimizer() = default;

    /**
     * @brief 初始化优化器
     * @param config 规划配置
     * @param params 车辆参数
     */
    void initialize(const PlanningConfig& config, const VehicleParams& params);

    /**
     * @brief 优化轨迹
     * @param start_state 起始状态
     * @param goal_state 目标状态
     * @param init_inner_pts 初始内点
     * @param init_durations 初始持续时间
     * @param singularity 奇异性标志
     * @param obstacles 静态障碍物
     * @param predicted_trajs 环境车辆预测轨迹
     * @param map 地图接口
     * @return 优化后的轨迹
     */
    Trajectory optimize(const VehicleState& start_state,
                        const VehicleState& goal_state,
                        const Eigen::MatrixXd& init_inner_pts,
                        const Eigen::VectorXd& init_durations,
                        int singularity,
                        const std::vector<Obstacle>& obstacles,
                        const std::vector<PredictedTrajectory>& predicted_trajs,
                        const std::shared_ptr<MapInterface>& map);

    /**
     * @brief 获取最后一次优化的代价分解
     */
    struct CostBreakdown {
        double total_cost = 0.0;
        double smoothness_cost = 0.0;
        double time_cost = 0.0;
        double feasibility_cost = 0.0;
        double dynamic_obs_cost = 0.0;
        double topology_cost = 0.0;
    };

    inline const CostBreakdown& getCostBreakdown() const { return cost_breakdown_; }
    inline int getIterations() const { return iterations_; }
    inline double getOptimizationTime() const { return optimization_time_; }

private:
    // 配置和参数
    PlanningConfig config_;
    VehicleParams params_;
    int traj_resolution_;
    int destraj_resolution_;

    // 车辆信息
    int car_id_;

    // 优化变量
    int variable_num_;
    int iter_num_;

    // 代价权重
    double wei_obs_;
    double wei_surround_;
    double wei_feas_;
    double wei_topo_;
    double wei_uniform_;
    double wei_sqrvar_;
    double wei_time_;

    // 两阶段优化权重
    double wei_surround_stage1_;
    double wei_topo_stage1_;
    double wei_surround_stage2_;
    double wei_topo_stage2_;

    // 动态约束
    double max_vel_, max_acc_, max_cur_;
    double min_vel_, min_acc_;
    double half_margin_;

    // 车辆尺寸
    double car_length_, car_width_, car_d_cr_, car_wheelbase_;

    // 轨迹优化器
    MinJerkOpt jerk_opt_;

    // 环境信息
    std::vector<Obstacle> obstacles_;
    std::vector<PredictedTrajectory> predicted_trajs_;
    std::shared_ptr<MapInterface> map_;

    // 环境车辆轨迹容器 (用于碰撞检测)
    std::vector<Trajectory> surround_traj_container_;

    // 统计信息
    CostBreakdown cost_breakdown_;
    int iterations_;
    double optimization_time_;

    /**
     * @brief L-BFGS 代价函数回调
     */
    static double costFunctionCallback(void* func_data, const Eigen::VectorXd& x,
                                        Eigen::VectorXd& grad);

    /**
     * @brief L-BFGS 提前退出回调
     */
    static int earlyExitCallback(void* func_data, const Eigen::VectorXd& x,
                                  const Eigen::VectorXd& g, const double fx,
                                  const double step, int k, int ls);

    /**
     * @brief 计算代价和梯度
     */
    void computeCostAndGrad(const Eigen::VectorXd& x, double& cost, Eigen::VectorXd& grad);

    /**
     * @brief 初始化平滑性代价和梯度
     */
    template <typename EIGENVEC>
    void initAndGetSmoothnessGradCost2PT(EIGENVEC& gdT, double& cost);

    /**
     * @brief 添加 PVA (位置-速度-加速度) 约束代价和梯度
     */
    template <typename EIGENVEC>
    void addPVAGradCost2CT(EIGENVEC& gdTs, Eigen::VectorXd& costs);

    /**
     * @brief 添加拓扑约束代价和梯度
     */
    void addTopoGradCost2CT(std::vector<Eigen::VectorXd>& gdTs, double& total_cost);

    /**
     * @brief 添加动态障碍物避障代价和梯度
     */
    double dynamicObsGradCostP(const double& omg_j,
                               const int& time_int_pena,
                               const double& t,
                               const Eigen::Matrix<double, 6, 1>& beta0,
                               const Eigen::Matrix<double, 6, 1>& beta1,
                               const int& pieceid,
                               const int& j,
                               const int& K,
                               const Eigen::Vector2d& sigma,
                               const Eigen::Vector2d& dsigma,
                               const Eigen::Vector2d& ddsigma,
                               const Eigen::Matrix2d& ego_R,
                               const Eigen::Matrix2d& help_R,
                               std::vector<Eigen::VectorXd>& gdTs);

    /**
     * @brief 添加均匀时间代价和梯度
     */
    void addUniformGradCost2CT(std::vector<Eigen::VectorXd>& gdTs, double& cost);

    /**
     * @brief 正则化平滑 L1 函数
     */
    void positiveSmoothedL1(const double& x, double& f, double& df);

    /**
     * @brief 正则化平滑 L3 函数
     */
    void positiveSmoothedL3(const double& x, double& f, double& df);

    /**
     * @brief 碰撞检测
     */
    bool checkCollision(const Eigen::Vector2d& pos, const Eigen::Matrix2d& R,
                        double length, double width,
                        const std::vector<Eigen::Vector2d>& obs_vertices);

    /**
     * @brief 构建环境车辆轨迹
     */
    void buildSurroundTrajectories();

    /**
     * @brief 检查点是否在障碍物内
     */
    bool isPointInObstacle(const Eigen::Vector2d& point, const Obstacle& obs);

    /**
     * @brief 获取障碍物顶点
     */
    std::vector<Eigen::Vector2d> getObstacleVertices(const Obstacle& obs);

    /**
     * @brief 时间转换: 实际时间 -> 虚拟时间
     */
    template <typename EIGENVEC>
    void RealT2VirtualT(const Eigen::VectorXd& RT, EIGENVEC& VT);

    /**
     * @brief 时间转换: 虚拟时间 -> 实际时间
     */
    template <typename EIGENVEC>
    void VirtualT2RealT(const EIGENVEC& VT, Eigen::VectorXd& RT);

    /**
     * @brief 时间梯度转换
     */
    template <typename EIGENVEC, typename EIGENVECGD>
    void VirtualTGradCost(const Eigen::VectorXd& RT, const EIGENVEC& VT,
                          const Eigen::VectorXd& gdRT, EIGENVECGD& gdVT,
                          double& costT);
};

} // namespace traj_opt

#endif // TRAJ_OPT_TRAJ_OPTIMIZER_H