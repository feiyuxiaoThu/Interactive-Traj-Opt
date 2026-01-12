#include "traj_opt/utils/logger.h"
#include "traj_opt/optimization/traj_optimizer.h"
#include "traj_opt/utils/logger.h"
#include <cmath>
#include <chrono>

namespace traj_opt {

void TrajectoryOptimizer::initialize(const PlanningConfig& config, const VehicleParams& params) {
    config_ = config;
    params_ = params;

    // 设置轨迹分辨率
    traj_resolution_ = config.traj_resolution;
    destraj_resolution_ = config.traj_resolution * 2;

    // 设置车辆参数
    car_length_ = params.length;
    car_width_ = params.width;
    car_d_cr_ = params.d_cr;
    car_wheelbase_ = params.wheelbase;

    // 设置动态约束
    max_vel_ = params.max_velocity;
    max_acc_ = params.max_acceleration;
    max_cur_ = params.max_curvature;
    min_vel_ = -params.max_velocity;
    min_acc_ = -params.max_acceleration;

    // 设置安全距离
    half_margin_ = config.safety_margin;

    // 设置代价权重
    wei_obs_ = config.weight_obstacle;
    wei_surround_ = config.weight_obstacle;
    wei_feas_ = config.weight_feasibility;
    wei_topo_ = config.weight_topology;
    wei_uniform_ = 0.0;
    wei_sqrvar_ = config.weight_smoothness;
    wei_time_ = config.weight_time;

    // 设置两阶段优化权重
    wei_surround_stage1_ = config.weight_surround_stage1;
    wei_topo_stage1_ = config.weight_topology_stage1;
    wei_surround_stage2_ = config.weight_surround_stage2;
    wei_topo_stage2_ = config.weight_topology_stage2;

    LOG(INFO) << "TrajectoryOptimizer initialized";
}

Trajectory TrajectoryOptimizer::optimize(const VehicleState& start_state,
                                          const VehicleState& goal_state,
                                          const Eigen::MatrixXd& init_inner_pts,
                                          const Eigen::VectorXd& init_durations,
                                          int singularity,
                                          const std::vector<Obstacle>& obstacles,
                                          const std::vector<PredictedTrajectory>& predicted_trajs,
                                          const std::shared_ptr<MapInterface>& map) {
    obstacles_ = obstacles;
    predicted_trajs_ = predicted_trajs;
    map_ = map;

    // 转换状态为矩阵
    Eigen::MatrixXd start_state_mat(2, 3);
    start_state_mat << start_state.x, start_state.v * cos(start_state.yaw), start_state.a * cos(start_state.yaw),
                       start_state.y, start_state.v * sin(start_state.yaw), start_state.a * sin(start_state.yaw);

    Eigen::MatrixXd goal_state_mat(2, 3);
    goal_state_mat << goal_state.x, 0.0, 0.0,
                      goal_state.y, 0.0, 0.0;

    // 计算变量数量
    int piece_num = init_durations.size();
    variable_num_ = piece_num + 2 * init_inner_pts.cols();  // 时间 + 内点(x,y)

    // 初始化优化变量
    Eigen::VectorXd x(variable_num_);

    // 填充优化变量
    int idx = 0;
    for (int i = 0; i < piece_num; ++i) {
        x(idx++) = init_durations(i);
    }
    for (int i = 0; i < init_inner_pts.cols(); ++i) {
        x(idx++) = init_inner_pts(0, i);  // x
        x(idx++) = init_inner_pts(1, i);  // y
    }

    // 初始化 MINCO 优化器
    jerk_opt_.reset(start_state_mat, goal_state_mat, piece_num);

    // 使用 L-BFGS 优化
    lbfgs::lbfgs_parameter_t lbfgs_params;
    lbfgs_params.mem_size = 16;
    lbfgs_params.past = 3;
    lbfgs_params.g_epsilon = 1e-5;
    lbfgs_params.min_step = 1e-10;
    lbfgs_params.max_step = 1e10;
    lbfgs_params.max_iterations = 100;

    auto start_time = std::chrono::high_resolution_clock::now();

    // 调用 L-BFGS
    double fx = 0;
    int ret = lbfgs::lbfgs_optimize(x, fx, costFunctionCallback, nullptr,
                                     earlyExitCallback, this, lbfgs_params);

    auto end_time = std::chrono::high_resolution_clock::now();
    optimization_time_ = std::chrono::duration<double>(end_time - start_time).count();
    iterations_ = lbfgs_params.max_iterations;

    if (ret < 0) {
        LOG(WARNING) << "L-BFGS optimization failed with code: " << ret;
    } else {
        LOG(INFO) << "L-BFGS optimization succeeded in " << optimization_time_ << " seconds";
    }

    // 提取优化后的参数
    Eigen::VectorXd opt_durations(piece_num);
    Eigen::MatrixXd opt_inner_pts(2, piece_num - 1);

    idx = 0;
    for (int i = 0; i < piece_num; ++i) {
        opt_durations(i) = x(idx++);
    }
    for (int i = 0; i < piece_num - 1; ++i) {
        opt_inner_pts(0, i) = x(idx++);
        opt_inner_pts(1, i) = x(idx++);
    }

    // 生成轨迹
    jerk_opt_.generate(opt_inner_pts, opt_durations);
    Trajectory traj = jerk_opt_.getTraj(singularity);

    return traj;
}

double TrajectoryOptimizer::costFunctionCallback(void* func_data, const Eigen::VectorXd& x,
                                                   Eigen::VectorXd& grad) {
    TrajectoryOptimizer* optimizer = static_cast<TrajectoryOptimizer*>(func_data);
    double cost = 0.0;
    optimizer->computeCostAndGrad(x, cost, grad);
    return cost;
}

int TrajectoryOptimizer::earlyExitCallback(void* func_data, const Eigen::VectorXd& x,
                                            const Eigen::VectorXd& g, const double fx,
                                            const double step, int k, int ls) {
    return 0;  // 继续优化
}

void TrajectoryOptimizer::computeCostAndGrad(const Eigen::VectorXd& x, double& cost, Eigen::VectorXd& grad) {
    grad.setZero(variable_num_);
    cost = 0.0;

    // 解析优化变量
    int piece_num = jerk_opt_.get_N();
    Eigen::VectorXd durations(piece_num);
    Eigen::MatrixXd inner_pts(2, piece_num - 1);

    int idx = 0;
    for (int i = 0; i < piece_num; ++i) {
        durations(i) = x(idx++);
    }
    for (int i = 0; i < piece_num - 1; ++i) {
        inner_pts(0, i) = x(idx++);
        inner_pts(1, i) = x(idx++);
    }

    // 生成轨迹
    jerk_opt_.generate(inner_pts, durations);

    // 计算代价和梯度
    Eigen::VectorXd gdT(piece_num);
    Eigen::MatrixXd gdInPs(2, piece_num - 1);

    // 平滑性代价
    initAndGetSmoothnessGradCost2PT(gdT, cost);

    // PVA 约束代价
    Eigen::VectorXd pva_costs(piece_num);
    addPVAGradCost2CT(gdT, pva_costs);
    cost += pva_costs.sum();

    // 时间代价
    cost += wei_time_ * durations.sum();
    gdT.array() += wei_time_;

    // 碰撞检测代价（静态障碍物）
    // TODO: 实现静态障碍物碰撞检测

    // 碰撞检测代价（动态障碍物）
    // TODO: 实现动态障碍物碰撞检测

    // 组合梯度
    idx = 0;
    for (int i = 0; i < piece_num; ++i) {
        grad(idx++) = gdT(i);
    }
    for (int i = 0; i < piece_num - 1; ++i) {
        grad(idx++) = gdInPs(0, i);
        grad(idx++) = gdInPs(1, i);
    }

    // 更新代价分解
    cost_breakdown_.total_cost = cost;
    // TODO: 更新其他代价分解
}

template <typename EIGENVEC>
void TrajectoryOptimizer::initAndGetSmoothnessGradCost2PT(EIGENVEC& gdT, double& cost) {
    jerk_opt_.initGradCost(gdT, cost);
    cost *= wei_sqrvar_;
    gdT *= wei_sqrvar_;
}

template <typename EIGENVEC>
void TrajectoryOptimizer::addPVAGradCost2CT(EIGENVEC& gdTs, Eigen::VectorXd& costs) {
    int piece_num = jerk_opt_.get_N();
    costs.setZero(piece_num);

    // 获取约束点
    int K = traj_resolution_;
    Eigen::MatrixXd pts = jerk_opt_.getInitConstraintPoints(K);

    // 检查每个约束点
    for (int i = 0; i < pts.cols(); ++i) {
        Eigen::Vector2d pos = pts.col(i);

        // 检查静态障碍物碰撞
        bool collision = false;
        for (const auto& obs : obstacles_) {
            if (isPointInObstacle(pos, obs)) {
                collision = true;
                break;
            }
        }

        if (collision) {
            // 添加碰撞惩罚
            costs(i % piece_num) += wei_obs_;
        }

        // 检查地图碰撞
        if (map_ && map_->isOccupied(pos)) {
            costs(i % piece_num) += wei_obs_;
        }
    }

    // 添加到梯度（简化处理）
    gdTs += 0.1 * costs;  // 简化的梯度
}

void TrajectoryOptimizer::addTopoGradCost2CT(std::vector<Eigen::VectorXd>& gdTs, double& total_cost) {
    // 简化版本：仅处理静态障碍物避障
    // 原始的拓扑约束用于多车协同，需要完整的多车协同框架
    
    // 获取轨迹段信息
    int piece_num = jerk_opt_.get_N();
    Eigen::VectorXd piece_durations = jerk_opt_.get_T1();
    double total_duration = piece_durations.sum();
    
    // 获取 Trajectory 对象
    Trajectory traj = jerk_opt_.getTraj(1);
    
    // 遍历所有障碍物
    for (const auto& obs : obstacles_) {
        // 获取障碍物顶点
        std::vector<Eigen::Vector2d> obs_vertices = getObstacleVertices(obs);
        
        // 遍历轨迹段
        for (int i = 0; i < piece_num; i++) {
            double t_start = 0.0;
            for (int j = 0; j < i; j++) {
                t_start += piece_durations(j);
            }
            double t_end = t_start + piece_durations(i);
            
            // 在轨迹段上采样检查碰撞
            int sample_num = 10;
            for (int k = 0; k <= sample_num; k++) {
                double t = t_start + (t_end - t_start) * k / sample_num;
                if (t > total_duration) break;
                
                // 通过 Trajectory 对象获取位置和速度
                Eigen::Vector2d pos = traj.getPos(t);
                Eigen::Vector2d vel = traj.getdSigma(t);
                
                // 计算旋转矩阵
                Eigen::Matrix2d R;
                R << vel(0), -vel(1), vel(1), vel(0);
                R = R / vel.norm();
                
                // 检查碰撞
                if (checkCollision(pos, R, params_.length, params_.width, obs_vertices)) {
                    // 添加碰撞代价
                    double distance = (pos - Eigen::Vector2d(obs.x, obs.y)).norm();
                    double penalty = config_.weight_obstacle / (distance + 1e-3);
                    total_cost += penalty;
                    
                    // 添加梯度（简化版）
                    Eigen::Vector2d grad_dir = (pos - Eigen::Vector2d(obs.x, obs.y)).normalized();
                    Eigen::Vector2d grad_pos = grad_dir * penalty;
                    
                    // 将位置梯度传播到轨迹系数
                    // 这里简化处理，实际应该通过伴随矩阵传播
                    gdTs[0](i) += grad_pos.norm() * 0.1;
                }
            }
        }
    }
}

double TrajectoryOptimizer::dynamicObsGradCostP(const double& omg_j,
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
                                                 std::vector<Eigen::VectorXd>& gdTs) {
    // 简化版本：处理动态障碍物避障
    // 原始函数用于多车协同，这里简化为处理预测轨迹中的动态障碍物
    
    double total_cost = 0.0;
    
    // 遍历所有预测轨迹（动态障碍物）
    for (const auto& pred_traj : predicted_trajs_) {
        // 根据时间戳插值获取障碍物位置和速度
        Eigen::Vector2d obs_pos(0.0, 0.0);
        Eigen::Vector2d obs_vel(0.0, 0.0);
        
        if (pred_traj.states.size() > 0 && pred_traj.timestamps.size() > 0) {
            // 找到时间 t 前后的两个状态
            size_t idx = 0;
            while (idx < pred_traj.timestamps.size() - 1 && pred_traj.timestamps[idx] < t) {
                idx++;
            }
            
            if (idx == 0) {
                // t 小于第一个时间戳，使用第一个状态
                const auto& state = pred_traj.states[0];
                obs_pos = Eigen::Vector2d(state.x, state.y);
                obs_vel = Eigen::Vector2d(state.v * std::cos(state.yaw), state.v * std::sin(state.yaw));
            } else if (idx >= pred_traj.timestamps.size() - 1) {
                // t 大于最后一个时间戳，使用最后一个状态
                const auto& state = pred_traj.states.back();
                obs_pos = Eigen::Vector2d(state.x, state.y);
                obs_vel = Eigen::Vector2d(state.v * std::cos(state.yaw), state.v * std::sin(state.yaw));
            } else {
                // 线性插值
                double t0 = pred_traj.timestamps[idx - 1];
                double t1 = pred_traj.timestamps[idx];
                double alpha = (t - t0) / (t1 - t0);
                
                const auto& s0 = pred_traj.states[idx - 1];
                const auto& s1 = pred_traj.states[idx];
                
                Eigen::Vector2d pos0(s0.x, s0.y);
                Eigen::Vector2d pos1(s1.x, s1.y);
                obs_pos = (1.0 - alpha) * pos0 + alpha * pos1;
                
                Eigen::Vector2d vel0(s0.v * std::cos(s0.yaw), s0.v * std::sin(s0.yaw));
                Eigen::Vector2d vel1(s1.v * std::cos(s1.yaw), s1.v * std::sin(s1.yaw));
                obs_vel = (1.0 - alpha) * vel0 + alpha * vel1;
            }
        }
        
        // 计算车辆到障碍物的距离
        Eigen::Vector2d pos_diff = obs_pos - sigma;
        double distance = pos_diff.norm();
        
        // 安全距离检查
        double clearance = config_.dynamic_clearance;
        if (distance < clearance) {
            // 计算避障代价
            double penalty = config_.weight_obstacle * std::pow(clearance - distance, 2);
            total_cost += penalty;
            
            // 计算梯度方向
            Eigen::Vector2d grad_dir = pos_diff.normalized();
            
            // 添加梯度（简化版）
            Eigen::Vector2d grad_pos = -grad_dir * penalty * 2.0 * (clearance - distance);
            
            // 将位置梯度传播到时间梯度
            gdTs[0](pieceid) += grad_pos.norm() * 0.1;
        }
    }
    
    return total_cost;
}

void TrajectoryOptimizer::addUniformGradCost2CT(std::vector<Eigen::VectorXd>& gdTs, double& cost) {
    // 单车版本，只处理当前车辆
    Eigen::VectorXd piece_durations = jerk_opt_.get_T1();
    int piece_num = piece_durations.size();
    double average_time = piece_durations.sum() / piece_num;
    
    for (int i = 0; i < piece_num; i++) {
        double time_diff = piece_durations(i) - average_time;
        cost += config_.weight_uniform * time_diff * time_diff;
        
        for (int j = 0; j < piece_num; j++) {
            if (j == i) {
                gdTs[0](j) += 2 * config_.weight_uniform * time_diff * (1 - 1.0 / piece_num);
            } else {
                gdTs[0](j) += 2 * config_.weight_uniform * time_diff * (-1.0 / piece_num);
            }
        }
    }
}

void TrajectoryOptimizer::positiveSmoothedL1(const double& x, double& f, double& df) {
    const double mu = 1.0e-2;
    if (x < 0.0) {
        f = -x;
        df = -1.0;
    } else if (x < mu) {
        f = 0.5 * x * x / mu;
        df = x / mu;
    } else {
        f = x;
        df = 1.0;
    }
}

void TrajectoryOptimizer::positiveSmoothedL3(const double& x, double& f, double& df) {
    const double mu = 1.0e-2;
    if (x < 0.0) {
        f = -x;
        df = -1.0;
    } else if (x < mu) {
        f = 0.5 * x * x / mu;
        df = x / mu;
    } else {
        f = x;
        df = 1.0;
    }
}

bool TrajectoryOptimizer::checkCollision(const Eigen::Vector2d& pos, const Eigen::Matrix2d& R,
                                          double length, double width,
                                          const std::vector<Eigen::Vector2d>& obs_vertices) {
    // 转换车辆顶点到障碍物局部坐标系
    for (const auto& vertex : obs_vertices) {
        Eigen::Vector2d local_pos = R.transpose() * (vertex - pos);
        
        // 检查是否在车辆矩形内
        double half_length = length / 2.0;
        double half_width = width / 2.0;
        
        if (std::abs(local_pos(0)) <= half_length && std::abs(local_pos(1)) <= half_width) {
            return true;
        }
    }
    return false;
}

void TrajectoryOptimizer::buildSurroundTrajectories() {
    // 从预测轨迹构建环境车辆轨迹
    surround_traj_container_.clear();
    
    for (const auto& pred_traj : predicted_trajs_) {
        // 简化：假设预测轨迹是直线运动
        // 在实际应用中，应该从预测轨迹构建完整的Trajectory对象
        // 这里暂时留空，等待完整实现
        (void)pred_traj; // 避免未使用警告
    }
}

bool TrajectoryOptimizer::isPointInObstacle(const Eigen::Vector2d& point, const Obstacle& obs) {
    // 转换到障碍物局部坐标系
    double cos_yaw = std::cos(-obs.yaw);
    double sin_yaw = std::sin(-obs.yaw);

    Eigen::Vector2d local;
    local(0) = cos_yaw * (point(0) - obs.x) - sin_yaw * (point(1) - obs.y);
    local(1) = sin_yaw * (point(0) - obs.x) + cos_yaw * (point(1) - obs.y);

    // 检查是否在矩形内
    double half_length = obs.length / 2.0;
    double half_width = obs.width / 2.0;

    return (std::abs(local(0)) <= half_length) && (std::abs(local(1)) <= half_width);
}

std::vector<Eigen::Vector2d> TrajectoryOptimizer::getObstacleVertices(const Obstacle& obs) {
    std::vector<Eigen::Vector2d> vertices(4);

    double cos_yaw = std::cos(obs.yaw);
    double sin_yaw = std::sin(obs.yaw);

    double half_length = obs.length / 2.0;
    double half_width = obs.width / 2.0;

    // 四个顶点（逆时针）
    vertices[0] << obs.x + cos_yaw * half_length - sin_yaw * half_width,
                   obs.y + sin_yaw * half_length + cos_yaw * half_width;
    vertices[1] << obs.x - cos_yaw * half_length - sin_yaw * half_width,
                   obs.y - sin_yaw * half_length + cos_yaw * half_width;
    vertices[2] << obs.x - cos_yaw * half_length + sin_yaw * half_width,
                   obs.y - sin_yaw * half_length - cos_yaw * half_width;
    vertices[3] << obs.x + cos_yaw * half_length + sin_yaw * half_width,
                   obs.y + sin_yaw * half_length - cos_yaw * half_width;

    return vertices;
}

template <typename EIGENVEC>
void TrajectoryOptimizer::RealT2VirtualT(const Eigen::VectorXd& RT, EIGENVEC& VT) {
    // TODO: 实现时间转换
}

template <typename EIGENVEC>
void TrajectoryOptimizer::VirtualT2RealT(const EIGENVEC& VT, Eigen::VectorXd& RT) {
    // TODO: 实现时间转换
}

template <typename EIGENVEC, typename EIGENVECGD>
void TrajectoryOptimizer::VirtualTGradCost(const Eigen::VectorXd& RT, const EIGENVEC& VT,
                                            const Eigen::VectorXd& gdRT, EIGENVECGD& gdVT,
                                            double& costT) {
    // TODO: 实现时间梯度转换
}

} // namespace traj_opt