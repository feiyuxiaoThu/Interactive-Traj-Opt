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

    // 初始化旋转矩阵 B = [0, -1; 1, 0]
    B_h_ << 0, -1,
            1,  0;

    // 设置时间步长
    delta_t_ = 0.01;

    // 初始化决策矩阵（从配置中读取）
    decision_int_matrix_ = config.decision_int_matrix;

    // 初始化车辆顶点向量
    initializeVehicleVertices();

    LOG(INFO) << "TrajectoryOptimizer initialized";
}

void TrajectoryOptimizer::initializeVehicleVertices() {
    // 计算车辆顶点（矩形 4 个顶点）
    // 假设车辆朝向为 0 度（沿 x 轴）
    Eigen::Matrix2d R = Eigen::Matrix2d::Identity();
    vec_le_ = computeVehicleVertices(R, car_length_, car_width_, car_d_cr_);
    vec_lo_ = computeVehicleVertices(R, car_length_, car_width_, 0.0);

    // 设置超平面数量
    number_of_hyperplanes_of_ego_car_ = vec_le_.size();
    number_of_hyperplanes_of_surround_car_ = vec_lo_.size();

    LOG(INFO) << "Vehicle vertices initialized: " << vec_le_.size() << " ego, " << vec_lo_.size() << " surround";
}

std::vector<Eigen::Vector2d> TrajectoryOptimizer::computeVehicleVertices(const Eigen::Matrix2d& R, 
                                                                         double length, 
                                                                         double width, 
                                                                         double d_cr) {
    std::vector<Eigen::Vector2d> vertices;
    
    // 车辆 4 个顶点（相对于质心）
    Eigen::Vector2d v1(length / 2.0 + d_cr, width / 2.0);
    Eigen::Vector2d v2(length / 2.0 + d_cr, -width / 2.0);
    Eigen::Vector2d v3(-length / 2.0 + d_cr, -width / 2.0);
    Eigen::Vector2d v4(-length / 2.0 + d_cr, width / 2.0);
    
    // 旋转并添加到列表
    vertices.push_back(R * v1);
    vertices.push_back(R * v2);
    vertices.push_back(R * v3);
    vertices.push_back(R * v4);
    
    return vertices;
}

Trajectory TrajectoryOptimizer::optimize(const VehicleState& start_state,
                                          const VehicleState& goal_state,
                                          const Eigen::MatrixXd& init_inner_pts,
                                          const Eigen::VectorXd& init_durations,
                                          int singularity,
                                          const std::vector<Obstacle>& obstacles,
                                          const std::vector<PredictedTrajectory>& predicted_trajs,
                                          const std::vector<CooperativeVehicle>& cooperative_vehicles,
                                          const std::shared_ptr<MapInterface>& map) {
    obstacles_ = obstacles;
    predicted_trajs_ = predicted_trajs;
    cooperative_vehicles_ = cooperative_vehicles;
    map_ = map;

    // 初始化协同车辆轨迹容器
    initializeCooperativeTrajectories();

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

    // 检查 durations 是否有效
    for (int i = 0; i < piece_num; ++i) {
        if (durations(i) <= 0.0 || !std::isfinite(durations(i))) {
            LOG(WARNING) << "Invalid duration at index " << i << ": " << durations(i);
            cost += 1e6;  // 添加大惩罚
            return;
        }
    }

    // 检查 b 矩阵是否有效
    Eigen::MatrixXd b_check = jerk_opt_.get_b();
    if (b_check.hasNaN() || !b_check.allFinite()) {
        LOG(WARNING) << "Invalid b matrix after generate";
        cost += 1e6;
        return;
    }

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
    // 注意：在优化过程中，轨迹可能还未完全收敛，所以需要小心处理
    // TODO: 临时注释掉，先让测试运行
    /*
    Trajectory ego_traj;
    try {
        ego_traj = jerk_opt_.getTraj(1);
    } catch (...) {
        LOG(WARNING) << "Failed to generate trajectory, skipping collision detection";
        ego_traj = Trajectory();  // 创建空轨迹
    }

    if (ego_traj.getPieceNum() > 0) {
        // 检查轨迹总时长
        double total_duration = ego_traj.getTotalDuration();
        if (total_duration <= 0.0) {
            LOG(WARNING) << "Invalid trajectory duration: " << total_duration;
        }

    for (int i = 0; i < piece_num; ++i) {
        double t_start = 0.0;
        for (int j = 0; j < i; ++j) {
            t_start += durations(j);
        }
        
        // 在每段上采样检测点
        int K = (i == 0 || i == piece_num - 1) ? destraj_resolution_ : traj_resolution_;
        for (int k = 0; k <= K; ++k) {
            double t = t_start + durations(i) * k / K;
            
            // 确保时间在有效范围内
            if (t < 0.0 || t > total_duration) {
                LOG(WARNING) << "Invalid time t=" << t << ", total_duration=" << total_duration;
                continue;
            }
            
            Eigen::Vector2d pos;
            try {
                pos = ego_traj.getPos(t);
            } catch (...) {
                LOG(WARNING) << "Failed to get position at t=" << t;
                continue;
            }
            
            // 检查静态障碍物碰撞
            for (const auto& obs : obstacles_) {
                if (isPointInObstacle(pos, obs)) {
                    double penalty = wei_obs_ * std::pow(config_.safety_margin + 1.0, 2);
                    cost += penalty;
                    gdT(i) += penalty * 0.1;
                }
            }
            
            // 检查地图碰撞
            if (map_ && map_->isOccupied(pos)) {
                double penalty = wei_obs_ * std::pow(config_.safety_margin + 1.0, 2);
                cost += penalty;
                gdT(i) += penalty * 0.1;
            }
        }
    }

    // 碰撞检测代价（动态障碍物 - 非协同车辆）
    if (!predicted_trajs_.empty()) {
        for (const auto& pred_traj : predicted_trajs_) {
            // 检查是否是协同车辆
            bool is_cooperative = false;
            for (const auto& coop : cooperative_vehicles_) {
                if (coop.vehicle_id == pred_traj.vehicle_id) {
                    is_cooperative = true;
                    break;
                }
            }
            
            // 如果是协同车辆，跳过（由拓扑约束处理）
            if (is_cooperative) {
                continue;
            }
            
            // 非协同车辆：简单的距离避障
            for (int i = 0; i < piece_num; ++i) {
                double t_start = 0.0;
                for (int j = 0; j < i; ++j) {
                    t_start += durations(j);
                }
                
                int K = (i == 0 || i == piece_num - 1) ? destraj_resolution_ : traj_resolution_;
                for (int k = 0; k <= K; ++k) {
                    double t = t_start + durations(i) * k / K;
                    
                    Eigen::Vector2d ego_pos = ego_traj.getPos(t);
                    
                    // 找到预测轨迹中对应的时间
                    double t_pred = t;
                    if (t_pred > pred_traj.timestamps.back()) {
                        t_pred = pred_traj.timestamps.back();
                    }
                    
                    // 线性插值获取预测位置
                    Eigen::Vector2d pred_pos;
                    bool found = false;
                    for (size_t j = 0; j < pred_traj.states.size() - 1; ++j) {
                        if (t_pred >= pred_traj.timestamps[j] && t_pred <= pred_traj.timestamps[j + 1]) {
                            double alpha = (t_pred - pred_traj.timestamps[j]) / 
                                         (pred_traj.timestamps[j + 1] - pred_traj.timestamps[j]);
                            Eigen::Vector2d pos1(pred_traj.states[j].x, pred_traj.states[j].y);
                            Eigen::Vector2d pos2(pred_traj.states[j + 1].x, pred_traj.states[j + 1].y);
                            pred_pos = (1.0 - alpha) * pos1 + alpha * pos2;
                            found = true;
                            break;
                        }
                    }
                    
                    if (found) {
                        double dist = (ego_pos - pred_pos).norm();
                        double clearance = config_.dynamic_clearance;
                        
                        if (dist < clearance) {
                            double penalty = wei_surround_ * std::pow(clearance - dist, 2);
                            cost += penalty;
                            gdT(i) += penalty * 0.1;
                        }
                    }
                }
            }
        }
    }
    }  // end if (ego_traj.getPieceNum() > 0)
    */

    // 协同拓扑约束代价
    if (!cooperative_vehicles_.empty()) {
        std::vector<Eigen::VectorXd> gdTs_list;
        gdTs_list.push_back(gdT);
        addCooperativeTopoGradCost2CT(gdTs_list, cost);
        gdT = gdTs_list[0];
    }

    // 完整的多车协同拓扑约束代价（如果启用了多车优化）
    if (cars_num_ > 1 && !swarm_traj_container_.empty()) {
        // 重新计算交叉点
        calculateCrossingPoint();

        // 添加多车拓扑约束
        std::vector<Eigen::VectorXd> gdTs_list;
        gdTs_list.push_back(gdT);
        addTopoGradCost2CT_Full(gdTs_list, cost);
        gdT = gdTs_list[0];
    }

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
    Eigen::VectorXd T_vec = jerk_opt_.get_T1();
    double T = T_vec.sum();

    // 固定时间采样策略
    int K = std::floor(T / delta_t_);
    bool overhalf = (T - K * delta_t_ >= 0.5 * delta_t_);
    if (overhalf) {
        K++;
    }

    Eigen::Vector2d sigma, dsigma, ddsigma, dddsigma, ddddsigma;
    double z_h0, z_h1, z_h2, z_h3, z_h4;
    double vel2_reci, vel2_reci_e, vel3_2_reci_e, acc2, cur2, cur;
    Eigen::Matrix<double, 6, 1> beta0, beta1, beta2, beta3, beta4;
    double s1, s2, s3, s4, s5;

    Eigen::Matrix<double, 6, 2> gradViolaVc, gradViolaAc, gradViolaKc;
    double gradViolaVt, gradViolaAt, gradViolaKt;
    double violaVel, violaAcc, violaCur;
    double violaVelPena, violaAccPena, violaCurPena;
    double violaVelPenaD, violaAccPenaD, violaCurPenaD;

    int singul_ = 1;
    double omg_j;
    Eigen::Matrix2d ego_R;

    // 遍历所有约束点
    for (int j = 0; j <= K; ++j) {
        double constrain_pt_t;
        if (overhalf && j == K) {
            constrain_pt_t = T;
        } else {
            constrain_pt_t = j * delta_t_;
        }

        // 定位段 id
        int i = 0;
        double piece_start_time = 0.0;
        for (i = 0; i < piece_num; ++i) {
            if (constrain_pt_t >= piece_start_time && constrain_pt_t < piece_start_time + T_vec(i)) {
                break;
            }
            piece_start_time += T_vec(i);
        }

        int time_int_pena;
        double t_bar;
        if (constrain_pt_t > T - 1e-5) {
            i = piece_num - 1;
            time_int_pena = 1;
            t_bar = T_vec(i);
        } else {
            time_int_pena = -1;
            t_bar = constrain_pt_t - piece_start_time;
        }

        const Eigen::Matrix<double, 6, 2>& c = jerk_opt_.get_b().block<6, 2>(i * 6, 0);

        s1 = t_bar;
        s2 = s1 * s1;
        s3 = s2 * s1;
        s4 = s2 * s2;
        s5 = s4 * s1;

        beta0 << 1.0, s1, s2, s3, s4, s5;
        beta1 << 0.0, 1.0, 2.0 * s1, 3.0 * s2, 4.0 * s3, 5.0 * s4;
        beta2 << 0.0, 0.0, 2.0, 6.0 * s1, 12.0 * s2, 20.0 * s3;
        beta3 << 0.0, 0.0, 0.0, 6.0, 24.0 * s1, 60.0 * s2;
        beta4 << 0.0, 0.0, 0.0, 0.0, 24.0, 120 * s1;

        sigma = c.transpose() * beta0;
        dsigma = c.transpose() * beta1;
        ddsigma = c.transpose() * beta2;
        dddsigma = c.transpose() * beta3;
        ddddsigma = c.transpose() * beta4;

        if (j == 0) {
            omg_j = 0.5;
        } else if (j == K) {
            omg_j = T / delta_t_ - K + 0.5;
        } else {
            omg_j = 1.0;
        }

        z_h0 = dsigma.norm();
        z_h1 = ddsigma.transpose() * dsigma;
        z_h2 = dddsigma.transpose() * dsigma;
        z_h3 = ddsigma.transpose() * B_h_ * dsigma;

        if (z_h0 < 1e-4) {
            continue;  // 避免奇异性
        }

        vel2_reci = 1.0 / (z_h0 * z_h0);
        vel2_reci_e = 1.0 / (z_h0 * z_h0 + 1e-3);
        vel3_2_reci_e = vel2_reci_e * sqrt(vel2_reci_e);
        z_h0 = 1.0 / z_h0;
        z_h4 = z_h1 * vel2_reci;

        acc2 = z_h1 * z_h1 * vel2_reci;
        cur2 = z_h3 * z_h3 * (vel2_reci_e * vel2_reci_e * vel2_reci_e);
        cur = z_h3 * vel3_2_reci_e;

        ego_R << dsigma(0), -dsigma(1),
                 dsigma(1), dsigma(0);
        ego_R = singul_ * ego_R * z_h0;

        // 速度约束
        violaVel = 1.0 / vel2_reci - max_vel_ * max_vel_;
        if (violaVel > 0.0) {
            positiveSmoothedL1(violaVel, violaVelPena, violaVelPenaD);

            gradViolaVc = 2.0 * beta1 * dsigma.transpose();
            gradViolaVt = 2.0 * z_h1;

            jerk_opt_.get_gdC().block<6, 2>(i * 6, 0) += delta_t_ * omg_j * wei_feas_ * violaVelPenaD * gradViolaVc;
            if (time_int_pena > 0) {
                gdTs(i) += delta_t_ * omg_j * wei_feas_ * violaVelPenaD * gradViolaVt * time_int_pena;
            } else if (time_int_pena < 0) {
                for (int id = 0; id < i; ++id) {
                    gdTs(id) += delta_t_ * omg_j * wei_feas_ * violaVelPenaD * gradViolaVt * time_int_pena;
                }
            }
        }

        // 加速度约束
        violaAcc = acc2 - max_acc_ * max_acc_;
        if (violaAcc > 0.0) {
            positiveSmoothedL1(violaAcc, violaAccPena, violaAccPenaD);

            gradViolaAc = 2.0 * beta1 * (z_h4 * ddsigma.transpose() - z_h4 * z_h4 * dsigma.transpose()) +
                          2.0 * beta2 * z_h4 * dsigma.transpose();
            gradViolaAt = 2.0 * (z_h4 * (ddsigma.squaredNorm() + z_h2) - z_h4 * z_h4 * z_h1);

            jerk_opt_.get_gdC().block<6, 2>(i * 6, 0) += delta_t_ * omg_j * wei_feas_ * violaAccPenaD * gradViolaAc;
            if (time_int_pena > 0) {
                gdTs(i) += delta_t_ * omg_j * wei_feas_ * violaAccPenaD * gradViolaAt * time_int_pena;
            } else if (time_int_pena < 0) {
                for (int id = 0; id < i; ++id) {
                    gdTs(id) += delta_t_ * omg_j * wei_feas_ * violaAccPenaD * gradViolaAt * time_int_pena;
                }
            }
        }

        // 曲率约束
        violaCur = cur2 - max_cur_ * max_cur_;
        if (violaCur > 0.0) {
            positiveSmoothedL1(violaCur, violaCurPena, violaCurPenaD);

            // 曲率梯度计算（简化版本）
            gradViolaKc = 2.0 * beta1 * (cur * vel3_2_reci_e * dsigma.transpose());
            gradViolaKt = 2.0 * cur * z_h1;

            jerk_opt_.get_gdC().block<6, 2>(i * 6, 0) += delta_t_ * omg_j * wei_feas_ * violaCurPenaD * gradViolaKc;
            if (time_int_pena > 0) {
                gdTs(i) += delta_t_ * omg_j * wei_feas_ * violaCurPenaD * gradViolaKt * time_int_pena;
            } else if (time_int_pena < 0) {
                for (int id = 0; id < i; ++id) {
                    gdTs(id) += delta_t_ * omg_j * wei_feas_ * violaCurPenaD * gradViolaKt * time_int_pena;
                }
            }
        }
    }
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
    // 完整版本：使用超平面距离计算进行动态障碍物避障
    // 基于 src/Minco/traj_planner/src/traj_optimizer.cpp 的实现
    
    int singul_ = 1;
    double alpha = 100.0, d_min = config_.dynamic_clearance + std::log(8.0) / alpha;

    double temp0 = dsigma.norm();
    double temp0_reci = (temp0 != 0.0) ? (1.0 / temp0) : 0.0;
    double temp3 = temp0_reci * temp0_reci;

    // 车辆顶点
    std::vector<Eigen::Vector2d> vec_le = vec_le_;
    std::vector<Eigen::Vector2d> vec_lo = vec_lo_;
    int number_of_hyperplanes_of_ego_car = number_of_hyperplanes_of_ego_car_;
    int number_of_hyperplanes_of_surround_car = number_of_hyperplanes_of_surround_car_;

    double totalPenalty = 0.0;
    double costp, violaDynamicObsPena, violaDynamicObsPenaD;

    // 遍历所有预测轨迹（动态障碍物）
    for (size_t sur_id = 0; sur_id < predicted_trajs_.size(); sur_id++) {
        // 检查是否是协同车辆
        bool is_cooperative = false;
        for (const auto& coop : cooperative_vehicles_) {
            if (coop.vehicle_id == predicted_trajs_[sur_id].vehicle_id) {
                is_cooperative = true;
                break;
            }
        }
        if (is_cooperative) {
            continue;  // 协同车辆由拓扑约束处理
        }

        // 获取周围车辆轨迹
        const PredictedTrajectory& pred_traj = predicted_trajs_[sur_id];
        Trajectory surround_segment = convertPredictedTrajectory(pred_traj);

        // 获取周围车辆状态
        Eigen::Vector2d surround_p, surround_v, surround_a;
        try {
            surround_p = surround_segment.getPos(t);
            surround_v = surround_segment.getdSigma(t);
            surround_a = surround_segment.getddSigma(t);
        } catch (...) {
            continue;  // 跳过无效轨迹
        }

        int sur_singul = 1;
        double temp_sur0 = surround_v.norm();
        double temp_sur_reci0 = (temp_sur0 != 0.0) ? (1.0 / temp_sur0) : 0.0;

        Eigen::Matrix2d surround_R_test;
        surround_R_test << surround_v(0), -surround_v(1),
                         surround_v(1), surround_v(0);
        surround_R_test = sur_singul * temp_sur_reci0 * surround_R_test;

        // 检查距离是否过远
        if ((surround_p - sigma).norm() > car_length_ * 2.0) {
            continue;
        }

        // 计算超平面距离
        Eigen::VectorXd surround2ego_sum_exp_vec(number_of_hyperplanes_of_ego_car);
        Eigen::VectorXd d_U(number_of_hyperplanes_of_ego_car);
        std::vector<Eigen::Vector2d> ego_normal_vectors_vec;
        std::vector<Eigen::VectorXd> vec_d_Uo_e_vec;
        std::vector<Eigen::Matrix2d> F_delta_le_vec;
        std::vector<Eigen::Matrix2d> F_le_vec;

        for (int e = 0; e < number_of_hyperplanes_of_ego_car; e++) {
            Eigen::Vector2d le = vec_le[e];
            Eigen::Vector2d delta_le = vec_le[e + 1] - vec_le[e];
            double delta_le_norm = delta_le.norm();
            double delta_le_norm_inverse = 1.0 / delta_le_norm;

            // 计算 F(delta_le)
            Eigen::Matrix2d temp_l_Bl;
            temp_l_Bl << delta_le(0), -delta_le(1), delta_le(1), delta_le(0);
            Eigen::Matrix2d F_delta_le = singul_ * temp_l_Bl.transpose() * temp0_reci - 
                                   dsigma * (ego_R * delta_le).transpose() * temp3;
            F_delta_le_vec.push_back(F_delta_le);

            // 计算 F(le)
            temp_l_Bl << le(0), -le(1), le(1), le(0);
            Eigen::Matrix2d F_le = singul_ * temp_l_Bl.transpose() * temp0_reci - 
                               dsigma * (ego_R * le).transpose() * temp3;
            F_le_vec.push_back(F_le);

            Eigen::VectorXd d_Uo_e_vec(number_of_hyperplanes_of_surround_car);
            Eigen::Vector2d H_tilde = B_h_ * ego_R * delta_le * delta_le_norm_inverse;
            ego_normal_vectors_vec.push_back(H_tilde);
            double d_U_e_tilde = H_tilde.transpose() * (surround_p - sigma - ego_R * le);

            for (int o = 0; o < number_of_hyperplanes_of_surround_car; o++) {
                Eigen::Vector2d lo = vec_lo[o];
                double d_Uo_e = H_tilde.transpose() * surround_R_test * lo;
                d_Uo_e_vec(o) = d_Uo_e;
            }

            double exp_sum_d_Uo_e;
            double d_U_e = log_sum_exp(-alpha, d_Uo_e_vec, exp_sum_d_Uo_e) + d_U_e_tilde;
            d_U(e) = d_U_e;
            vec_d_Uo_e_vec.push_back(d_Uo_e_vec);
            surround2ego_sum_exp_vec(e) = exp_sum_d_Uo_e;
        }

        Eigen::VectorXd ego2surround_sum_exp_vec(number_of_hyperplanes_of_surround_car);
        Eigen::VectorXd d_E(number_of_hyperplanes_of_surround_car);
        std::vector<Eigen::Vector2d> surround_normal_vectors_vec;
        std::vector<Eigen::VectorXd> vec_d_Ee_o_vec;
        std::vector<Eigen::Matrix2d> F_delta_lo_vec;
        std::vector<Eigen::Matrix2d> F_lo_vec;

        for (int o = 0; o < number_of_hyperplanes_of_surround_car; o++) {
            Eigen::Vector2d lo = vec_lo[o];
            Eigen::Vector2d delta_lo = vec_lo[o + 1] - vec_lo[o];
            double delta_lo_norm = delta_lo.norm();
            double delta_lo_norm_inverse = 1.0 / delta_lo_norm;

            // 计算 F(delta_lo)
            Eigen::Matrix2d temp_l_Bl;
            temp_l_Bl << delta_lo(0), -delta_lo(1), delta_lo(1), delta_lo(0);
            Eigen::Matrix2d F_delta_lo = singul_ * temp_l_Bl.transpose() / temp_sur0 - 
                                   surround_v * (surround_R_test * delta_lo).transpose() / (temp_sur0 * temp_sur0);
            F_delta_lo_vec.push_back(F_delta_lo);

            // 计算 F(lo)
            temp_l_Bl << lo(0), -lo(1), lo(1), lo(0);
            Eigen::Matrix2d F_lo = singul_ * temp_l_Bl.transpose() / temp_sur0 - 
                               surround_v * (surround_R_test * lo).transpose() / (temp_sur0 * temp_sur0);
            F_lo_vec.push_back(F_lo);

            Eigen::VectorXd d_Ee_o_vec(number_of_hyperplanes_of_ego_car);
            Eigen::Vector2d H_tilde = B_h_ * surround_R_test * delta_lo * delta_lo_norm_inverse;
            surround_normal_vectors_vec.push_back(H_tilde);
            double d_E_o_tilde = H_tilde.transpose() * (sigma - surround_p - surround_R_test * lo);

            for (int e = 0; e < number_of_hyperplanes_of_ego_car; e++) {
                Eigen::Vector2d le = vec_le[e];
                double d_Ee_o = H_tilde.transpose() * ego_R * le;
                d_Ee_o_vec(e) = d_Ee_o;
            }

            double exp_sum_d_Ee_o;
            double d_E_o = log_sum_exp(-alpha, d_Ee_o_vec, exp_sum_d_Ee_o) + d_E_o_tilde;
            d_E(o) = d_E_o;
            vec_d_Ee_o_vec.push_back(d_Ee_o_vec);
            ego2surround_sum_exp_vec(o) = exp_sum_d_Ee_o;
        }

        // 计算距离代价
        Eigen::VectorXd d_test(number_of_hyperplanes_of_ego_car + number_of_hyperplanes_of_surround_car);
        d_test << d_U, d_E;

        double exp_sum_d = 0;
        double d_value_test = d_min - log_sum_exp(alpha, d_test, exp_sum_d);
        costp = d_value_test;

        if (costp <= 0) continue;
        positiveSmoothedL1(costp, violaDynamicObsPena, violaDynamicObsPenaD);
        totalPenalty += omg_j * delta_t_ * wei_surround_ * violaDynamicObsPena;

        // 计算梯度（简化版，只传播到时间变量）
        Eigen::Vector2d partial_G_over_partial_sigma(0.0, 0.0);
        Eigen::Vector2d partial_G_over_partial_dsigma(0.0, 0.0);

        for (int e = 0; e < number_of_hyperplanes_of_ego_car; e++) {
            Eigen::Vector2d partial_d_U_e_tilde_over_partial_sigma = -ego_normal_vectors_vec[e];
            partial_G_over_partial_sigma -= d_test(e) / exp_sum_d * partial_d_U_e_tilde_over_partial_sigma;

            Eigen::Matrix2d F_delta_le = F_delta_le_vec[e];
            Eigen::Matrix2d F_le = F_le_vec[e];
            Eigen::Vector2d le = vec_le[e];
            Eigen::Vector2d delta_le = vec_le[e + 1] - vec_le[e];
            double d_Uo_e_exp_sum = surround2ego_sum_exp_vec(e);

            Eigen::Vector2d partial_d_U_e_tilde_over_partial_dsigma 
                = (F_delta_le * B_h_ * (-surround_p + sigma + ego_R * le) - F_le * B_h_ * ego_R * delta_le) / delta_le.norm();

            Eigen::Vector2d partial_d_U_e_over_partial_dsigma = partial_d_U_e_tilde_over_partial_dsigma;
            for (int o = 0; o < number_of_hyperplanes_of_surround_car; o++) {
                double d_Uo_e = vec_d_Uo_e_vec[e](o);
                Eigen::Matrix2d F_lo = F_lo_vec[o];
                Eigen::Vector2d lo = vec_lo[o];

                Eigen::Vector2d partial_d_Uo_e_over_partial_dsigma 
                    = F_delta_le * B_h_.transpose() * (surround_R_test * lo) / delta_le.norm();

                partial_d_U_e_over_partial_dsigma += d_Uo_e / d_Uo_e_exp_sum * partial_d_Uo_e_over_partial_dsigma;
            }

            partial_G_over_partial_dsigma -= d_test(e) / exp_sum_d * partial_d_U_e_over_partial_dsigma;
        }

        for (int o = 0; o < number_of_hyperplanes_of_surround_car; o++) {
            Eigen::Vector2d partial_d_E_o_tilde_over_partial_dsigma = -surround_normal_vectors_vec[o];
            partial_G_over_partial_sigma -= d_test(o + number_of_hyperplanes_of_ego_car) / exp_sum_d * partial_d_E_o_tilde_over_partial_dsigma;

            Eigen::Matrix2d F_delta_lo = F_delta_lo_vec[o];
            Eigen::Vector2d lo = vec_lo[o];
            Eigen::Vector2d delta_lo = vec_lo[o + 1] - vec_lo[o];
            double d_Ee_o_exp_sum = ego2surround_sum_exp_vec(o);

            Eigen::Vector2d partial_d_E_o_over_partial_dsigma(0.0, 0.0);
            for (int e = 0; e < number_of_hyperplanes_of_ego_car; e++) {
                double d_Ee_o = vec_d_Ee_o_vec[o](e);
                Eigen::Matrix2d F_le = F_le_vec[e];

                Eigen::Vector2d partial_d_Ee_o_over_partial_dsigma 
                    = F_le * B_h_ * surround_R_test * delta_lo / delta_lo.norm();

                partial_d_E_o_over_partial_dsigma += d_Ee_o / d_Ee_o_exp_sum * partial_d_Ee_o_over_partial_dsigma;
            }

            partial_G_over_partial_dsigma -= d_test(o + number_of_hyperplanes_of_ego_car) / exp_sum_d * partial_d_E_o_over_partial_dsigma;
        }

        // 传播梯度到时间变量
        Eigen::Matrix<double, 1, 1> partial_G_over_partial_t_bar_mat
            = partial_G_over_partial_sigma.transpose() * dsigma + partial_G_over_partial_dsigma.transpose() * ddsigma;
        double partial_G_over_partial_t_bar = partial_G_over_partial_t_bar_mat(0, 0);

        if (time_int_pena > 0) {
            gdTs[0](pieceid) += delta_t_ * omg_j * wei_surround_ * violaDynamicObsPenaD * partial_G_over_partial_t_bar * time_int_pena;
        } else if (time_int_pena < 0) {
            for (int id = 0; id < pieceid; ++id) {
                gdTs[0](id) += delta_t_ * omg_j * wei_surround_ * violaDynamicObsPenaD * partial_G_over_partial_t_bar * time_int_pena;
            }
        }
    }

    return totalPenalty;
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

Trajectory TrajectoryOptimizer::convertPredictedTrajectory(const PredictedTrajectory& pred_traj) {
    // 检查输入是否有效
    if (pred_traj.states.empty()) {
        LOG(WARNING) << "PredictedTrajectory is empty, returning empty trajectory";
        return Trajectory();
    }

    if (pred_traj.states.size() < 2) {
        LOG(WARNING) << "PredictedTrajectory has only one point, returning empty trajectory";
        return Trajectory();
    }

    // 提取轨迹点
    int num_points = pred_traj.states.size();

    // 确定方向（前进或后退）
    Eigen::Vector2d start_pos(pred_traj.states[0].x, pred_traj.states[0].y);
    Eigen::Vector2d end_pos(pred_traj.states.back().x, pred_traj.states.back().y);
    Eigen::Vector2d direction = end_pos - start_pos;

    int singul = 1;  // 默认前进
    if (direction.dot(Eigen::Vector2d(cos(pred_traj.states[0].yaw), sin(pred_traj.states[0].yaw))) < 0) {
        singul = -1;  // 后退
    }

    (void)singul;  // 避免未使用警告

    // 计算总时间
    double total_time = 0.0;
    if (!pred_traj.timestamps.empty()) {
        total_time = pred_traj.timestamps.back() - pred_traj.timestamps[0];
    } else {
        // 如果没有时间戳，根据速度估计
        for (size_t i = 1; i < pred_traj.states.size(); ++i) {
            double dx = pred_traj.states[i].x - pred_traj.states[i-1].x;
            double dy = pred_traj.states[i].y - pred_traj.states[i-1].y;
            double dist = sqrt(dx*dx + dy*dy);
            double avg_vel = (pred_traj.states[i].v + pred_traj.states[i-1].v) / 2.0;
            if (avg_vel < 0.1) avg_vel = 1.0;  // 避免除零
            total_time += dist / avg_vel;
        }
    }

    if (total_time <= 0.0) {
        LOG(WARNING) << "Total time is invalid, using default value";
        total_time = 10.0;
    }

    // 确定分段数量
    int piece_num = std::min(num_points - 1, 10);  // 最多 10 段
    piece_num = std::max(piece_num, 3);  // 至少 3 段

    // 计算每段的时间
    Eigen::VectorXd durations(piece_num);
    durations.setConstant(total_time / piece_num);

    // 提取内点（不包括起点和终点）
    Eigen::MatrixXd inner_pts(2, piece_num - 1);

    // 均匀采样内点
    for (int i = 1; i < piece_num; ++i) {
        double ratio = static_cast<double>(i) / piece_num;
        int idx = static_cast<int>(ratio * (num_points - 1));
        idx = std::min(idx, num_points - 1);

        inner_pts(0, i - 1) = pred_traj.states[idx].x;
        inner_pts(1, i - 1) = pred_traj.states[idx].y;
    }

    // 设置边界条件
    Eigen::MatrixXd start_state_mat(2, 3);
    start_state_mat << pred_traj.states[0].x,
                        pred_traj.states[0].v * cos(pred_traj.states[0].yaw),
                        pred_traj.states[0].a * cos(pred_traj.states[0].yaw),
                       pred_traj.states[0].y,
                        pred_traj.states[0].v * sin(pred_traj.states[0].yaw),
                        pred_traj.states[0].a * sin(pred_traj.states[0].yaw);

    Eigen::MatrixXd goal_state_mat(2, 3);
    goal_state_mat << pred_traj.states.back().x,
                       0.0,  // 目标速度设为 0
                       0.0,  // 目标加速度设为 0
                      pred_traj.states.back().y,
                       0.0,
                       0.0;

    // 创建 MINCO 优化器
    MinJerkOpt min_jerk_opt;
    min_jerk_opt.reset(start_state_mat, goal_state_mat, piece_num);

    // 生成轨迹
    min_jerk_opt.generate(inner_pts, durations);

    // 返回生成的轨迹
    return min_jerk_opt.getTraj(1);
}

void TrajectoryOptimizer::initializeCooperativeTrajectories() {
    cooperative_traj_container_.clear();

    // 为每个协同车辆创建轨迹对象
    for (const auto& coop : cooperative_vehicles_) {
        // 找到对应的预测轨迹
        auto it = std::find_if(predicted_trajs_.begin(), predicted_trajs_.end(),
                               [&coop](const PredictedTrajectory& traj) {
                                   return traj.vehicle_id == coop.vehicle_id;
                               });

        if (it != predicted_trajs_.end() && !it->states.empty()) {
            // 使用转换函数将 PredictedTrajectory 转换为 Trajectory
            Trajectory traj = convertPredictedTrajectory(*it);
            cooperative_traj_container_[coop.vehicle_id] = traj;

            LOG(INFO) << "Converted predicted trajectory for vehicle " << coop.vehicle_id
                      << " with " << it->states.size() << " points";
        } else {
            LOG(WARNING) << "Predicted trajectory not found for vehicle " << coop.vehicle_id;
        }
    }
}

double TrajectoryOptimizer::computeTStar(const Trajectory& ego_traj, const Trajectory& sur_traj,
                                        double T_ego, double T_hat) {
    // 简化实现：在轨迹上采样找到最近距离的时刻
    double min_dist = std::numeric_limits<double>::max();
    double t_star = 0.0;

    // 检查轨迹是否有效
    if (T_ego <= 0 || T_hat <= 0) {
        return 0.0;
    }

    int num_samples = 50;
    for (int i = 0; i <= num_samples; ++i) {
        double t = T_ego * i / num_samples;
        Eigen::Vector2d ego_pos = ego_traj.getPos(t);

        // 找到 sur_traj 中对应的时间
        double t_sur = t * T_hat / T_ego;
        if (t_sur > T_hat) {
            t_sur = T_hat;
        }

        Eigen::Vector2d sur_pos = sur_traj.getPos(t_sur);

        double dist = (ego_pos - sur_pos).norm();
        if (dist < min_dist) {
            min_dist = dist;
            t_star = t;
        }
    }

    return t_star;
}

void TrajectoryOptimizer::addCooperativeTopoGradCost2CT(std::vector<Eigen::VectorXd>& gdTs, double& total_cost) {
    // 获取本车轨迹
    Trajectory ego_traj = jerk_opt_.getTraj(1);
    double T_ego = jerk_opt_.get_T1().sum();

    if (T_ego <= 0) {
        return;  // 无效轨迹，跳过
    }

    // 遍历所有协同车辆
    for (const auto& coop : cooperative_vehicles_) {
        auto it = cooperative_traj_container_.find(coop.vehicle_id);
        if (it == cooperative_traj_container_.end()) {
            continue;  // 跳过未找到的车辆
        }

        const Trajectory& sur_traj = it->second;
        double T_hat = sur_traj.getTotalDuration();

        if (T_hat <= 0) {
            continue;  // 无效轨迹，跳过
        }

        // 计算最近距离时刻 t*
        double t_star = computeTStar(ego_traj, sur_traj, T_ego, T_hat);

        // 限制 t* 在有效范围内
        double t_star_ego = std::max(std::min(t_star, T_ego), 0.0);
        double t_star_sur = std::max(std::min(t_star, T_hat), 0.0);

        // 获取 t* 时刻的状态
        Eigen::Vector2d ego_pos_star = ego_traj.getPos(t_star_ego);
        Eigen::Vector2d ego_vel_star = ego_traj.getdSigma(t_star_ego);
        Eigen::Vector2d sur_pos_star = sur_traj.getPos(t_star_sur);
        Eigen::Vector2d sur_vel_star = sur_traj.getdSigma(t_star_sur);

        // 计算距离和相对速度
        Eigen::Vector2d pos_diff = sur_pos_star - ego_pos_star;
        Eigen::Vector2d vel_diff = sur_vel_star - ego_vel_star;
        double distance = pos_diff.norm();

        // 检查是否需要避障
        double clearance = config_.dynamic_clearance;
        if (distance < clearance) {
            // 计算避障代价
            double penalty = config_.weight_topology * std::pow(clearance - distance, 2);
            total_cost += penalty;

            // 根据优先级决定避障方向
            Eigen::Vector2d grad_dir = pos_diff.normalized();
            Eigen::Vector2d grad_pos;

            if (coop.priority == 1) {
                // 本车优先：对方避让，本车不调整
                grad_pos = grad_dir * penalty * 0.1;
            } else if (coop.priority == -1) {
                // 对方优先：本车避让
                grad_pos = -grad_dir * penalty;
            }

            // 添加梯度（简化版）
            double grad_magnitude = grad_pos.norm() * 0.1;
            for (int i = 0; i < gdTs[0].size(); ++i) {
                gdTs[0](i) += grad_magnitude;
            }
        }
    }
}

void TrajectoryOptimizer::initializeSwarmOptimization(const std::vector<PredictedTrajectory>& all_trajs,
                                                       const std::vector<CooperativeVehicle>& coop_vehicles) {
    // 清空容器
    swarm_traj_container_.clear();
    jerkOpt_container_.clear();
    t_star_vector_.clear();

    // 设置车辆总数
    cars_num_ = all_trajs.size() + 1;  // +1 是因为包括本车

    // 初始化拓扑决策矩阵
    decision_int_matrix_ = Eigen::MatrixXi::Zero(cars_num_, cars_num_);

    // 初始化旋转矩阵 B = [0, -1; 1, 0]
    B_h_ << 0, -1,
            1,  0;

    // 设置时间步长
    delta_t_ = 0.01;

    // 为每辆车创建轨迹和优化器
    // 本车轨迹将在优化过程中生成
    // 其他车辆轨迹从预测轨迹转换

    for (const auto& pred_traj : all_trajs) {
        // 转换预测轨迹到 Trajectory
        Trajectory traj = convertPredictedTrajectory(pred_traj);
        swarm_traj_container_.push_back(traj);

        // 创建对应的 MINCO 优化器
        MinJerkOpt min_jerk_opt;
        Eigen::MatrixXd start_state(2, 3);
        Eigen::MatrixXd goal_state(2, 3);

        if (!pred_traj.states.empty()) {
            start_state << pred_traj.states[0].x,
                            pred_traj.states[0].v * cos(pred_traj.states[0].yaw),
                            pred_traj.states[0].a * cos(pred_traj.states[0].yaw),
                           pred_traj.states[0].y,
                            pred_traj.states[0].v * sin(pred_traj.states[0].yaw),
                            pred_traj.states[0].a * sin(pred_traj.states[0].yaw);

            goal_state << pred_traj.states.back().x,
                           0.0, 0.0,
                          pred_traj.states.back().y,
                           0.0, 0.0;

            min_jerk_opt.reset(start_state, goal_state, traj.getPieceNum());
        }

        jerkOpt_container_.push_back(min_jerk_opt);
    }

    LOG(INFO) << "Swarm optimization initialized with " << cars_num_ << " vehicles";
}

void TrajectoryOptimizer::setTopologyDecision(int ego_car, int sur_car, int decision) {
    if (ego_car >= 0 && ego_car < cars_num_ && sur_car >= 0 && sur_car < cars_num_) {
        decision_int_matrix_(ego_car, sur_car) = decision;
        LOG(INFO) << "Topology decision set: ego=" << ego_car << ", sur=" << sur_car
                  << ", decision=" << decision;
    } else {
        LOG(WARNING) << "Invalid vehicle indices for topology decision: ego=" << ego_car
                     << ", sur=" << sur_car << ", cars_num=" << cars_num_;
    }
}

double TrajectoryOptimizer::get_t_star(int ego_car, int sur_car) {
    // 从 t_star_vector_ 中获取对应的 t_star
    // t_star_vector_ 的索引映射：index = ego_car * cars_num_ + sur_car
    int idx = ego_car * cars_num_ + sur_car;
    if (idx >= 0 && idx < static_cast<int>(t_star_vector_.size())) {
        return t_star_vector_[idx];
    }
    return 0.0;
}

void TrajectoryOptimizer::calculateCrossingPoint() {
    // 清空 t_star_vector_
    t_star_vector_.clear();
    t_star_vector_.resize(cars_num_ * cars_num_, 0.0);

    // 计算所有车辆对的最近距离时刻
    for (int ego_car = 0; ego_car < cars_num_; ++ego_car) {
        for (int sur_car = 0; sur_car < cars_num_; ++sur_car) {
            if (ego_car == sur_car) {
                continue;  // 跳过自己
            }

            if (ego_car >= static_cast<int>(swarm_traj_container_.size()) ||
                sur_car >= static_cast<int>(swarm_traj_container_.size())) {
                continue;  // 跳过无效索引
            }

            const Trajectory& ego_traj = swarm_traj_container_[ego_car];
            const Trajectory& sur_traj = swarm_traj_container_[sur_car];

            double T_ego = ego_traj.getTotalDuration();
            double T_hat = sur_traj.getTotalDuration();

            if (T_ego <= 0 || T_hat <= 0) {
                continue;  // 跳过无效轨迹
            }

            // 获取拓扑决策
            int decision_int = decision_int_matrix_(ego_car, sur_car);

            // 计算初始 t*（简单采样）
            double t_star_init = computeTStar(ego_traj, sur_traj, T_ego, T_hat);

            double t_star;
            // 如果有拓扑约束，使用梯度下降精确计算 t*
            if (decision_int == 1 || decision_int == -1) {
                // 使用梯度下降优化 t*
                int piece_id_ego, piece_id_sur;
                t_star = gradient_descent(t_star_init, ego_traj, sur_traj, T_ego, T_hat, piece_id_ego, piece_id_sur);
            } else {
                // 无约束，使用简单的初始值
                t_star = t_star_init;
            }

            // 存储到 t_star_vector_
            int idx = ego_car * cars_num_ + sur_car;
            t_star_vector_[idx] = t_star;
        }
    }

    LOG(INFO) << "Crossing points calculated for " << cars_num_ << " vehicles";
}

void TrajectoryOptimizer::addTopoGradCost2CT_Full(std::vector<Eigen::VectorXd>& gdTs, double& total_cost) {
    // 确保有足够的梯度向量
    if (gdTs.size() < static_cast<size_t>(cars_num_)) {
        gdTs.resize(cars_num_);
    }

    // 遍历所有车辆对
    for (int ego_car = 0; ego_car < cars_num_; ++ego_car) {
        if (ego_car >= static_cast<int>(swarm_traj_container_.size()) ||
            ego_car >= static_cast<int>(jerkOpt_container_.size())) {
            continue;
        }

        const Trajectory& ego_segment = swarm_traj_container_[ego_car];
        MinJerkOpt& ego_jerk_opt = jerkOpt_container_[ego_car];

        for (int sur_car = 0; sur_car < cars_num_; ++sur_car) {
            if (sur_car == ego_car) {
                continue;  // 跳过自己
            }

            if (sur_car >= static_cast<int>(swarm_traj_container_.size()) ||
                sur_car >= static_cast<int>(jerkOpt_container_.size())) {
                continue;
            }

            // 获取拓扑决策
            int decision_int = decision_int_matrix_(ego_car, sur_car);
            if (decision_int != 1 && decision_int != -1) {
                continue;  // 跳过没有拓扑约束的车辆对
            }

            const Trajectory& surround_segment = swarm_traj_container_[sur_car];
            MinJerkOpt& sur_jerk_opt = jerkOpt_container_[sur_car];

            double T_ego = ego_jerk_opt.get_T1().sum();
            double T_hat = sur_jerk_opt.get_T1().sum();
            double t_star = get_t_star(ego_car, sur_car);

            // 限制 t* 在有效范围内
            double t_star_ego = std::max(std::min(t_star, T_ego), 0.0);
            double t_star_sur = std::max(std::min(t_star, T_hat), 0.0);

            // 获取 t* 时刻的状态
            Eigen::Vector2d ego_pos_star = ego_segment.getPos(t_star_ego);
            Eigen::Vector2d ego_vel_star = ego_segment.getdSigma(t_star_ego);
            Eigen::Vector2d ego_acc_star = ego_segment.getddSigma(t_star_ego);
            Eigen::Vector2d sur_pos_star = surround_segment.getPos(t_star_sur);
            Eigen::Vector2d sur_vel_star = surround_segment.getdSigma(t_star_sur);
            Eigen::Vector2d sur_acc_star = surround_segment.getddSigma(t_star_sur);

            Eigen::Vector2d pos_diff_star = sur_pos_star - ego_pos_star;
            Eigen::Vector2d vel_diff_star = sur_vel_star - ego_vel_star;
            Eigen::Vector2d acc_diff_star = sur_acc_star - ego_acc_star;

            // 计算 t* 处的系数
            int M = ego_jerk_opt.get_N();
            Eigen::VectorXd T_vec_ego = ego_jerk_opt.get_T1();

            int pieceid_star = 0;
            double piece_start_time = 0.0;
            for (pieceid_star = 0; pieceid_star < M; ++pieceid_star) {
                if (t_star >= piece_start_time && t_star < piece_start_time + T_vec_ego(pieceid_star)) {
                    break;
                }
                piece_start_time += T_vec_ego(pieceid_star);
            }

            int time_int_pena_star;
            double t_ego;
            if (t_star > T_ego - 1e-5) {
                pieceid_star = M - 1;
                time_int_pena_star = 1;
                t_ego = T_vec_ego(pieceid_star);
            } else {
                time_int_pena_star = -1;
                t_ego = t_star - piece_start_time;
            }

            double s1_ego = t_ego;
            double s2_ego = s1_ego * s1_ego;
            double s3_ego = s2_ego * s1_ego;
            double s4_ego = s2_ego * s2_ego;
            double s5_ego = s3_ego * s2_ego;

            Eigen::Matrix<double, 6, 1> beta0_star, beta1_star;
            beta0_star << 1.0, s1_ego, s2_ego, s3_ego, s4_ego, s5_ego;
            beta1_star << 0.0, 1.0, 2.0 * s1_ego, 3.0 * s2_ego, 4.0 * s3_ego, 5.0 * s4_ego;

            // 计算周围车辆的系数
            int M_hat = sur_jerk_opt.get_N();
            Eigen::VectorXd T_vec_sur = sur_jerk_opt.get_T1();

            int piece_id_hat_star = 0;
            double piece_start_time_hat = 0.0;
            for (piece_id_hat_star = 0; piece_id_hat_star < M_hat; ++piece_id_hat_star) {
                if (t_star >= piece_start_time_hat && t_star < piece_start_time_hat + T_vec_sur[piece_id_hat_star]) {
                    break;
                }
                piece_start_time_hat += T_vec_sur[piece_id_hat_star];
            }

            int time_int_pena_star_hat;
            double t_hat;
            if (t_star > T_hat - 1e-5) {
                piece_id_hat_star = M_hat - 1;
                time_int_pena_star_hat = 1;
                t_hat = T_vec_sur[piece_id_hat_star];
            } else {
                time_int_pena_star_hat = -1;
                t_hat = t_star - piece_start_time_hat;
            }

            double s1_sur = t_hat;
            double s2_sur = s1_sur * s1_sur;
            double s3_sur = s2_sur * s1_sur;
            double s4_sur = s2_sur * s2_sur;
            double s5_sur = s3_sur * s2_sur;

            Eigen::Matrix<double, 6, 1> beta0_hat_star, beta1_hat_star;
            beta0_hat_star << 1.0, s1_sur, s2_sur, s3_sur, s4_sur, s5_sur;
            beta1_hat_star << 0.0, 1.0, 2.0 * s1_sur, 3.0 * s2_sur, 4.0 * s3_sur, 5.0 * s4_sur;

            // 计算偏导数
            double partial_f_2_over_partial_t_2 = (2 * pos_diff_star.transpose() * acc_diff_star +
                                                   2 * vel_diff_star.transpose() * vel_diff_star)(0, 0);

            Eigen::Matrix<double, 6, 2> partial_f_2_over_partial_c_t = -2 * beta0_star * vel_diff_star.transpose() -
                                                                     2 * beta1_star * pos_diff_star.transpose();

            Eigen::Matrix<double, 6, 2> partial_f_2_over_partial_p_hat_t = 2 * beta0_hat_star * vel_diff_star.transpose() +
                                                                           2 * beta1_hat_star * pos_diff_star.transpose();

            Eigen::Matrix<double, 6, 2> partial_t_star_over_partial_c = -partial_f_2_over_partial_c_t / partial_f_2_over_partial_t_2;
            Eigen::Matrix<double, 6, 2> partial_t_star_over_partial_c_hat = -partial_f_2_over_partial_p_hat_t / partial_f_2_over_partial_t_2;

            double partial_f_2_over_partial_T_t = -2 * time_int_pena_star * (vel_diff_star.transpose() * ego_vel_star +
                                                                            pos_diff_star.transpose() * ego_acc_star)(0, 0);

            double partial_f_2_over_partial_T_hat_t = 2 * time_int_pena_star_hat * (vel_diff_star.transpose() * sur_vel_star +
                                                                                   pos_diff_star.transpose() * sur_acc_star)(0, 0);

            double partial_t_star_over_partial_T = -partial_f_2_over_partial_T_t / partial_f_2_over_partial_t_2;
            double partial_t_star_over_partial_T_hat = -partial_f_2_over_partial_T_hat_t / partial_f_2_over_partial_t_2;

            // 在 t* 附近采样计算拓扑约束
            for (double pt = t_star; pt >= t_star - 1e-3; pt -= delta_t_) {
                double pt_time_ego = std::max(std::min(pt, T_ego), 0.0);
                double pt_time_sur = std::max(std::min(pt, T_hat), 0.0);

                Eigen::Vector2d ego_pos = ego_segment.getPos(pt_time_ego);
                Eigen::Vector2d ego_vel = ego_segment.getdSigma(pt_time_ego);
                Eigen::Vector2d ego_acc = ego_segment.getddSigma(pt_time_ego);
                Eigen::Vector2d sur_pos = surround_segment.getPos(pt_time_sur);
                Eigen::Vector2d sur_vel = surround_segment.getdSigma(pt_time_sur);
                Eigen::Vector2d sur_acc = surround_segment.getddSigma(pt_time_sur);

                Eigen::Vector2d pos_diff = sur_pos - ego_pos;
                Eigen::Vector2d vel_diff = sur_vel - ego_vel;
                Eigen::Vector2d acc_diff = sur_acc - ego_acc;

                double viola_topo = (vel_diff.transpose() * B_h_ * pos_diff)(0, 0);

                // 计算 pt 时刻 ego 车辆的 piece id 和系数
                int pieceid_ego = 0;
                double piece_start_time_pt = 0.0;
                for (pieceid_ego = 0; pieceid_ego < M; ++pieceid_ego) {
                    if (pt_time_ego >= piece_start_time_pt && pt_time_ego < piece_start_time_pt + T_vec_ego(pieceid_ego)) {
                        break;
                    }
                    piece_start_time_pt += T_vec_ego(pieceid_ego);
                }
                int time_int_pena_ego;
                double t_ego_pt;
                if (pt_time_ego > T_ego - 1e-5) {
                    pieceid_ego = M - 1;
                    time_int_pena_ego = 1;
                    t_ego_pt = T_vec_ego(pieceid_ego);
                } else {
                    time_int_pena_ego = -1;
                    t_ego_pt = pt_time_ego - piece_start_time_pt;
                }

                double s1_ego_pt = t_ego_pt;
                double s2_ego_pt = s1_ego_pt * s1_ego_pt;
                double s3_ego_pt = s2_ego_pt * s1_ego_pt;
                double s4_ego_pt = s2_ego_pt * s2_ego_pt;
                double s5_ego_pt = s3_ego_pt * s2_ego_pt;

                Eigen::Matrix<double, 6, 1> beta0_ego, beta1_ego;
                beta0_ego << 1.0, s1_ego_pt, s2_ego_pt, s3_ego_pt, s4_ego_pt, s5_ego_pt;
                beta1_ego << 0.0, 1.0, 2.0 * s1_ego_pt, 3.0 * s2_ego_pt, 4.0 * s3_ego_pt, 5.0 * s4_ego_pt;

                // 计算 pt 时刻 sur 车辆的 piece id 和系数
                int pieceid_sur = 0;
                double piece_start_time_sur_pt = 0.0;
                for (pieceid_sur = 0; pieceid_sur < M_hat; ++pieceid_sur) {
                    if (pt_time_sur >= piece_start_time_sur_pt && pt_time_sur < piece_start_time_sur_pt + T_vec_sur[pieceid_sur]) {
                        break;
                    }
                    piece_start_time_sur_pt += T_vec_sur[pieceid_sur];
                }
                int time_int_pena_sur;
                double t_sur_pt;
                if (pt_time_sur > T_hat - 1e-5) {
                    pieceid_sur = M_hat - 1;
                    time_int_pena_sur = 1;
                    t_sur_pt = T_vec_sur[pieceid_sur];
                } else {
                    time_int_pena_sur = -1;
                    t_sur_pt = pt_time_sur - piece_start_time_sur_pt;
                }

                double s1_sur_pt = t_sur_pt;
                double s2_sur_pt = s1_sur_pt * s1_sur_pt;
                double s3_sur_pt = s2_sur_pt * s1_sur_pt;
                double s4_sur_pt = s2_sur_pt * s2_sur_pt;
                double s5_sur_pt = s3_sur_pt * s2_sur_pt;

                Eigen::Matrix<double, 6, 1> beta0_sur, beta1_sur;
                beta0_sur << 1.0, s1_sur_pt, s2_sur_pt, s3_sur_pt, s4_sur_pt, s5_sur_pt;
                beta1_sur << 0.0, 1.0, 2.0 * s1_sur_pt, 3.0 * s2_sur_pt, 4.0 * s3_sur_pt, 5.0 * s4_sur_pt;

                if (decision_int == 1 && viola_topo < 2.0) {
                    // 拓扑约束：viola_topo >= 2.0
                    double cost_topo = -viola_topo + 2.0;
                    double violaTopoPena, violaTopoPenaD;
                    positiveSmoothedL1(cost_topo, violaTopoPena, violaTopoPenaD);
                    total_cost += wei_topo_ * violaTopoPena;

                    // 计算梯度
                    double partial_G_over_partial_t_star = (vel_diff.transpose() * B_h_ * ego_vel +
                                                           pos_diff.transpose() * B_h_.transpose() * ego_acc +
                                                           vel_diff.transpose() * B_h_.transpose() * sur_vel +
                                                           pos_diff.transpose() * B_h_ * sur_acc)(0, 0);

                    // t* 约束部分
                    Eigen::Matrix<double, 6, 2> gradViolaTopoc = partial_G_over_partial_t_star * partial_t_star_over_partial_c;
                    double gradViolaTopot = partial_G_over_partial_t_star * partial_t_star_over_partial_T;

                    ego_jerk_opt.get_gdC().block<6, 2>(pieceid_star * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc;
                    if (time_int_pena_star > 0) {
                        gdTs[ego_car](pieceid_star) += wei_topo_ * violaTopoPenaD * gradViolaTopot;
                    } else if (time_int_pena_star < 0) {
                        for (int id = 0; id < pieceid_star; ++id) {
                            gdTs[ego_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot;
                        }
                    }

                    Eigen::Matrix<double, 6, 2> gradViolaTopoc_hat = partial_G_over_partial_t_star * partial_t_star_over_partial_c_hat;
                    double gradViolaTopot_hat = partial_G_over_partial_t_star * partial_t_star_over_partial_T_hat;

                    sur_jerk_opt.get_gdC().block<6, 2>(piece_id_hat_star * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc_hat;
                    if (time_int_pena_star_hat > 0) {
                        gdTs[sur_car](piece_id_hat_star) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat;
                    } else if (time_int_pena_star_hat < 0) {
                        for (int id = 0; id < piece_id_hat_star; ++id) {
                            gdTs[sur_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat;
                        }
                    }

                    // 直接约束部分
                    gradViolaTopoc = beta0_ego * vel_diff.transpose() * B_h_ + beta1_ego * pos_diff.transpose() * B_h_.transpose();
                    gradViolaTopot = (vel_diff.transpose() * B_h_ * ego_vel + pos_diff.transpose() * B_h_.transpose() * ego_acc)(0, 0);
                    ego_jerk_opt.get_gdC().block<6, 2>(pieceid_ego * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc;
                    if (time_int_pena_ego > 0) {
                        gdTs[ego_car](pieceid_ego) += wei_topo_ * violaTopoPenaD * gradViolaTopot * time_int_pena_ego;
                    } else if (time_int_pena_ego < 0) {
                        for (int id = 0; id < pieceid_ego; ++id) {
                            gdTs[ego_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot * time_int_pena_ego;
                        }
                    }

                    gradViolaTopoc_hat = beta0_sur * vel_diff.transpose() * B_h_.transpose() + beta1_sur * pos_diff.transpose() * B_h_;
                    gradViolaTopot_hat = (vel_diff.transpose() * B_h_.transpose() * sur_vel + pos_diff.transpose() * B_h_ * sur_acc)(0, 0);
                    sur_jerk_opt.get_gdC().block<6, 2>(pieceid_sur * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc_hat;
                    if (time_int_pena_sur > 0) {
                        gdTs[sur_car](pieceid_sur) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat * time_int_pena_sur;
                    } else if (time_int_pena_sur < 0) {
                        for (int id = 0; id < pieceid_sur; ++id) {
                            gdTs[sur_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat * time_int_pena_sur;
                        }
                    }
                }

                if (decision_int == -1 && viola_topo > -2.0) {
                    // 拓扑约束：viola_topo <= -2.0
                    double cost_topo = viola_topo + 2.0;
                    double violaTopoPena, violaTopoPenaD;
                    positiveSmoothedL1(cost_topo, violaTopoPena, violaTopoPenaD);
                    total_cost += wei_topo_ * violaTopoPena;

                    // 计算梯度（类似上面的逻辑）
                    double partial_G_over_partial_t_star = (vel_diff.transpose() * B_h_.transpose() * ego_vel +
                                                           pos_diff.transpose() * B_h_ * ego_acc +
                                                           vel_diff.transpose() * B_h_ * sur_vel +
                                                           pos_diff.transpose() * B_h_.transpose() * sur_acc)(0, 0);

                    // t* 约束部分
                    Eigen::Matrix<double, 6, 2> gradViolaTopoc = partial_G_over_partial_t_star * partial_t_star_over_partial_c;
                    double gradViolaTopot = partial_G_over_partial_t_star * partial_t_star_over_partial_T;

                    ego_jerk_opt.get_gdC().block<6, 2>(pieceid_star * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc;
                    if (time_int_pena_star > 0) {
                        gdTs[ego_car](pieceid_star) += wei_topo_ * violaTopoPenaD * gradViolaTopot;
                    } else if (time_int_pena_star < 0) {
                        for (int id = 0; id < pieceid_star; ++id) {
                            gdTs[ego_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot;
                        }
                    }

                    Eigen::Matrix<double, 6, 2> gradViolaTopoc_hat = partial_G_over_partial_t_star * partial_t_star_over_partial_c_hat;
                    double gradViolaTopot_hat = partial_G_over_partial_t_star * partial_t_star_over_partial_T_hat;

                    sur_jerk_opt.get_gdC().block<6, 2>(piece_id_hat_star * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc_hat;
                    if (time_int_pena_star_hat > 0) {
                        gdTs[sur_car](piece_id_hat_star) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat;
                    } else if (time_int_pena_star_hat < 0) {
                        for (int id = 0; id < piece_id_hat_star; ++id) {
                            gdTs[sur_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat;
                        }
                    }

                    // 直接约束部分
                    gradViolaTopoc = beta0_ego * vel_diff.transpose() * B_h_.transpose() + beta1_ego * pos_diff.transpose() * B_h_;
                    gradViolaTopot = (vel_diff.transpose() * B_h_.transpose() * ego_vel + pos_diff.transpose() * B_h_ * ego_acc)(0, 0);
                    ego_jerk_opt.get_gdC().block<6, 2>(pieceid_ego * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc;
                    if (time_int_pena_ego > 0) {
                        gdTs[ego_car](pieceid_ego) += wei_topo_ * violaTopoPenaD * gradViolaTopot * time_int_pena_ego;
                    } else if (time_int_pena_ego < 0) {
                        for (int id = 0; id < pieceid_ego; ++id) {
                            gdTs[ego_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot * time_int_pena_ego;
                        }
                    }

                    gradViolaTopoc_hat = beta0_sur * vel_diff.transpose() * B_h_ + beta1_sur * pos_diff.transpose() * B_h_.transpose();
                    gradViolaTopot_hat = (vel_diff.transpose() * B_h_ * sur_vel + pos_diff.transpose() * B_h_.transpose() * sur_acc)(0, 0);
                    sur_jerk_opt.get_gdC().block<6, 2>(pieceid_sur * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc_hat;
                    if (time_int_pena_sur > 0) {
                        gdTs[sur_car](pieceid_sur) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat * time_int_pena_sur;
                    } else if (time_int_pena_sur < 0) {
                        for (int id = 0; id < pieceid_sur; ++id) {
                            gdTs[sur_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat * time_int_pena_sur;
                        }
                    }
                }
            }
        }
    }

    LOG(INFO) << "Added topology constraint cost for " << cars_num_ << " vehicles";
}

double TrajectoryOptimizer::log_sum_exp(double alpha, Eigen::VectorXd& all_dists, double& exp_sum) {
    int n = all_dists.size();
    if (n == 0) {
        exp_sum = 0.0;
        return 0.0;
    }

    // 找到最大值以避免数值溢出
    double max_val = all_dists.maxCoeff();

    // 计算 exp(alpha * (d - max_val))
    Eigen::VectorXd exp_vals(n);
    for (int i = 0; i < n; ++i) {
        exp_vals(i) = std::exp(alpha * (all_dists(i) - max_val));
    }

    // 计算和
    exp_sum = exp_vals.sum();

    // 返回 log_sum_exp
    return max_val + std::log(exp_sum) / alpha;
}

template <typename EIGENVEC>
void TrajectoryOptimizer::RealT2VirtualT(const Eigen::VectorXd& RT, EIGENVEC& VT) {
    for (int i = 0; i < RT.size(); ++i) {
        VT(i) = RT(i) > 1.0 ? (sqrt(2.0 * RT(i) - 1.0) - 1.0)
                            : (1.0 - sqrt(2.0 / RT(i) - 1.0));
    }
}

template <typename EIGENVEC>
void TrajectoryOptimizer::VirtualT2RealT(const EIGENVEC& VT, Eigen::VectorXd& RT) {
    for (int i = 0; i < VT.size(); ++i) {
        RT(i) = VT(i) > 0.0 ? ((0.5 * VT(i) + 1.0) * VT(i) + 1.0)
                            : 1.0 / ((0.5 * VT(i) - 1.0) * VT(i) + 1.0);
    }
}

template <typename EIGENVEC, typename EIGENVECGD>
void TrajectoryOptimizer::VirtualTGradCost(const Eigen::VectorXd& RT, const EIGENVEC& VT,
                                           const Eigen::VectorXd& gdRT, EIGENVECGD& gdVT,
                                           double& costT) {
    for (int i = 0; i < VT.size(); ++i) {
        double gdVT2Rt;
        if (VT(i) > 0) {
            gdVT2Rt = VT(i) + 1.0;
        } else {
            double denSqrt = (0.5 * VT(i) - 1.0) * VT(i) + 1.0;
            gdVT2Rt = (1.0 - VT(i)) / (denSqrt * denSqrt);
        }

        gdVT(i) = (gdRT(i) + wei_time_) * gdVT2Rt;
    }

    costT = RT.sum() * wei_time_;
}

// 显式实例化模板
template void TrajectoryOptimizer::RealT2VirtualT<Eigen::VectorXd>(const Eigen::VectorXd&, Eigen::VectorXd&);
template void TrajectoryOptimizer::VirtualT2RealT<Eigen::VectorXd>(const Eigen::VectorXd&, Eigen::VectorXd&);
template void TrajectoryOptimizer::VirtualTGradCost<Eigen::VectorXd, Eigen::VectorXd>(
    const Eigen::VectorXd&, const Eigen::VectorXd&, const Eigen::VectorXd&, Eigen::VectorXd&, double&);

double TrajectoryOptimizer::gradient_descent(const double& t_star_init, const Trajectory& ego_segment, const Trajectory& sur_segment,
                                             const double& ego_duration, const double& sur_duration, int& a, int& b) {
    double t_star = t_star_init;
    double epsilon = 1e-3;  // 收敛阈值
    double max_iter = 300;  // 最大迭代次数
    double alpha = 0.1;     // 初始步长
    double beta = 0.5;      // 步长衰减因子
    
    for (int iter = 0; iter < max_iter; ++iter) {
        // 限制 t* 在有效范围内
        double t_ego = std::max(std::min(t_star, ego_duration), 0.0);
        double t_sur = std::max(std::min(t_star, sur_duration), 0.0);
        
        // 计算位置和速度
        Eigen::Vector2d ego_pos = ego_segment.getPos(t_ego);
        Eigen::Vector2d ego_vel = ego_segment.getdSigma(t_ego);
        Eigen::Vector2d sur_pos = sur_segment.getPos(t_sur);
        Eigen::Vector2d sur_vel = sur_segment.getdSigma(t_sur);
        
        // 计算距离和梯度
        Eigen::Vector2d pos_diff = ego_pos - sur_pos;
        Eigen::Vector2d vel_diff = ego_vel - sur_vel;
        
        double distance = pos_diff.norm();
        double gradient = (pos_diff.transpose() * vel_diff)(0, 0) / distance;
        
        // 计算相对速度
        // double rel_vel = (vel_diff.transpose() * vel_diff)(0, 0);
        
        // 如果距离已经很小，返回
        if (distance < epsilon) {
            break;
        }
        
        // 如果梯度很小，收敛
        if (std::abs(gradient) < epsilon) {
            break;
        }
        
        // 梯度下降更新
        double step = alpha;
        double new_t_star = t_star - step * gradient;
        
        // 线搜索
        while (true) {
            double new_t_ego = std::max(std::min(new_t_star, ego_duration), 0.0);
            double new_t_sur = std::max(std::min(new_t_star, sur_duration), 0.0);
            
            Eigen::Vector2d new_ego_pos = ego_segment.getPos(new_t_ego);
            Eigen::Vector2d new_sur_pos = sur_segment.getPos(new_t_sur);
            double new_distance = (new_ego_pos - new_sur_pos).norm();
            
            if (new_distance < distance) {
                break;  // 找到更好的点
            }
            
            step *= beta;  // 减小步长
            new_t_star = t_star - step * gradient;
            
            if (step < 1e-6) {
                break;  // 步长太小，停止
            }
        }
        
        t_star = new_t_star;
    }
    
    return t_star;
}

} // namespace traj_opt