#ifndef TRAJ_OPT_MIN_JERK_OPT_H
#define TRAJ_OPT_MIN_JERK_OPT_H

#include <Eigen/Eigen>
#include "trajectory.h"
#include "piece.h"
#include "../geometry/root_finder.h"

namespace traj_opt {

/**
 * @brief BandedSystem - 带状线性系统求解器
 *
 * 用于高效求解带状线性系统 Ax=b
 * A 是 N*N 带状矩阵，下带宽为 lowerBw，上带宽为 upperBw
 * 带状 LU 分解具有 O(N) 时间复杂度
 */
class BandedSystem {
public:
    /**
     * @brief 创建带状系统
     * @param n 矩阵大小
     * @param p 下带宽
     * @param q 上带宽
     */
    inline void create(const int& n, const int& p, const int& q) {
        destroy();
        N = n;
        lowerBw = p;
        upperBw = q;
        int actualSize = N * (lowerBw + upperBw + 1);
        ptrData = new double[actualSize];
        std::fill_n(ptrData, actualSize, 0.0);
    }

    inline void destroy() {
        if (ptrData != nullptr) {
            delete[] ptrData;
            ptrData = nullptr;
        }
    }

private:
    int N;
    int lowerBw;
    int upperBw;
    double* ptrData = nullptr;

public:
    inline void reset(void) {
        std::fill_n(ptrData, N * (lowerBw + upperBw + 1), 0.0);
    }

    inline const double& operator()(const int& i, const int& j) const {
        return ptrData[(i - j + upperBw) * N + j];
    }

    inline double& operator()(const int& i, const int& j) {
        return ptrData[(i - j + upperBw) * N + j];
    }

    /**
     * @brief 带状 LU 分解 (原地)
     * 注意：为了效率，不对矩阵 A 应用选主元!!!
     */
    inline void factorizeLU() {
        int iM, jM;
        double cVl;
        for (int k = 0; k <= N - 2; k++) {
            iM = std::min(k + lowerBw, N - 1);
            cVl = operator()(k, k);
            for (int i = k + 1; i <= iM; i++) {
                if (operator()(i, k) != 0.0) {
                    operator()(i, k) /= cVl;
                }
            }
            jM = std::min(k + upperBw, N - 1);
            for (int j = k + 1; j <= jM; j++) {
                cVl = operator()(k, j);
                if (cVl != 0.0) {
                    for (int i = k + 1; i <= iM; i++) {
                        if (operator()(i, k) != 0.0) {
                            operator()(i, j) -= operator()(i, k) * cVl;
                        }
                    }
                }
            }
        }
    }

    /**
     * @brief 求解 Ax=b，结果存储在 b 中
     * @param b 输入 N*m 矩阵，即 m 个待求解向量
     */
    inline void solve(Eigen::MatrixXd& b) const {
        int iM;
        for (int j = 0; j <= N - 1; j++) {
            iM = std::min(j + lowerBw, N - 1);
            for (int i = j + 1; i <= iM; i++) {
                if (operator()(i, j) != 0.0) {
                    b.row(i) -= operator()(i, j) * b.row(j);
                }
            }
        }
        for (int j = N - 1; j >= 0; j--) {
            b.row(j) /= operator()(j, j);
            iM = std::max(0, j - upperBw);
            for (int i = iM; i <= j - 1; i++) {
                if (operator()(i, j) != 0.0) {
                    b.row(i) -= operator()(i, j) * b.row(j);
                }
            }
        }
    }

    /**
     * @brief 求解 A^T x=b，结果存储在 b 中
     * @param b 输入 N*m 矩阵，即 m 个待求解向量
     */
    inline void solveAdj(Eigen::MatrixXd& b) const {
        int iM;
        for (int j = 0; j <= N - 1; j++) {
            b.row(j) /= operator()(j, j);
            iM = std::min(j + upperBw, N - 1);
            for (int i = j + 1; i <= iM; i++) {
                if (operator()(j, i) != 0.0) {
                    b.row(i) -= operator()(j, i) * b.row(j);
                }
            }
        }
        for (int j = N - 1; j >= 0; j--) {
            iM = std::max(0, j - lowerBw);
            for (int i = iM; i <= j - 1; i++) {
                if (operator()(j, i) != 0.0) {
                    b.row(i) -= operator()(j, i) * b.row(j);
                }
            }
        }
    }
};

/**
 * @brief MinJerkOpt - 最小加加速度轨迹优化
 *
 * 使用 MINCO (Minimum Control) 方法优化轨迹，最小化加加速度
 */
class MinJerkOpt {
public:
    MinJerkOpt() = default;
    ~MinJerkOpt() { A.destroy(); }

private:
    int N;  // 段数
    Eigen::MatrixXd headPVA;  // 2x3 初始状态 (位置, 速度, 加速度)
    Eigen::MatrixXd tailPVA;  // 2x3 终止状态 (位置, 速度, 加速度)

    Eigen::VectorXd T1;       // 持续时间
    BandedSystem A;           // 6*N x 6*N 带状系统，带宽 6
    Eigen::MatrixXd b;        // 6*N x 2 右端项

    // 临时变量
    Eigen::VectorXd T2, T3, T4, T5;
    Eigen::MatrixXd gdC;      // 系数梯度
    double vmax_, amax_, kmax_;  // 最大速度、加速度、曲率约束

private:
    /**
     * @brief 计算关于时间 T 的梯度
     */
    template <typename EIGENVEC>
    inline void addGradJbyT(EIGENVEC& gdT) const {
        for (int i = 0; i < N; i++) {
            gdT(i) += 36.0 * b.row(6 * i + 3).squaredNorm() +
                      288.0 * b.row(6 * i + 4).dot(b.row(6 * i + 3)) * T1(i) +
                      576.0 * b.row(6 * i + 4).squaredNorm() * T2(i) +
                      720.0 * b.row(6 * i + 5).dot(b.row(6 * i + 3)) * T2(i) +
                      2880.0 * b.row(6 * i + 5).dot(b.row(6 * i + 4)) * T3(i) +
                      3600.0 * b.row(6 * i + 5).squaredNorm() * T4(i);
        }
    }

    /**
     * @brief 计算关于系数 C 的梯度
     */
    template <typename EIGENMAT>
    inline void addGradJbyC(EIGENMAT& gdC) const {
        for (int i = 0; i < N; i++) {
            gdC.row(6 * i + 5) += 240.0 * b.row(6 * i + 3) * T3(i) +
                                 720.0 * b.row(6 * i + 4) * T4(i) +
                                 1440.0 * b.row(6 * i + 5) * T5(i);
            gdC.row(6 * i + 4) += 144.0 * b.row(6 * i + 3) * T2(i) +
                                 384.0 * b.row(6 * i + 4) * T3(i) +
                                 720.0 * b.row(6 * i + 5) * T4(i);
            gdC.row(6 * i + 3) += 72.0 * b.row(6 * i + 3) * T1(i) +
                                 144.0 * b.row(6 * i + 4) * T2(i) +
                                 240.0 * b.row(6 * i + 5) * T3(i);
        }
    }

    /**
     * @brief 求解伴随梯度关于系数 C
     */
    inline void solveAdjGradC(Eigen::MatrixXd& gdC) const {
        A.solveAdj(gdC);
    }

    /**
     * @brief 将系数 C 的梯度传播到时间 T
     */
    template <typename EIGENVEC>
    inline void addPropCtoT(const Eigen::MatrixXd& adjGdC, EIGENVEC& gdT) const {
        Eigen::MatrixXd B1(6, 2), B2(3, 2);
        Eigen::RowVector2d negVel, negAcc, negJer, negSnp, negCrk;

        for (int i = 0; i < N - 1; i++) {
            negVel = -(b.row(i * 6 + 1) +
                       2.0 * T1(i) * b.row(i * 6 + 2) +
                       3.0 * T2(i) * b.row(i * 6 + 3) +
                       4.0 * T3(i) * b.row(i * 6 + 4) +
                       5.0 * T4(i) * b.row(i * 6 + 5));
            negAcc = -(2.0 * b.row(i * 6 + 2) +
                       6.0 * T1(i) * b.row(i * 6 + 3) +
                       12.0 * T2(i) * b.row(i * 6 + 4) +
                       20.0 * T3(i) * b.row(i * 6 + 5));
            negJer = -(6.0 * b.row(i * 6 + 3) +
                       24.0 * T1(i) * b.row(i * 6 + 4) +
                       60.0 * T2(i) * b.row(i * 6 + 5));
            negSnp = -(24.0 * b.row(i * 6 + 4) +
                       120.0 * T1(i) * b.row(i * 6 + 5));
            negCrk = -120.0 * b.row(i * 6 + 5);

            B1 << negSnp, negCrk, negVel, negVel, negAcc, negJer;
            gdT(i) += B1.cwiseProduct(adjGdC.block<6, 2>(6 * i + 3, 0)).sum();
        }

        negVel = -(b.row(6 * N - 5) +
                   2.0 * T1(N - 1) * b.row(6 * N - 4) +
                   3.0 * T2(N - 1) * b.row(6 * N - 3) +
                   4.0 * T3(N - 1) * b.row(6 * N - 2) +
                   5.0 * T4(N - 1) * b.row(6 * N - 1));
        negAcc = -(2.0 * b.row(6 * N - 4) +
                   6.0 * T1(N - 1) * b.row(6 * N - 3) +
                   12.0 * T2(N - 1) * b.row(6 * N - 2) +
                   20.0 * T3(N - 1) * b.row(6 * N - 1));
        negJer = -(6.0 * b.row(6 * N - 3) +
                   24.0 * T1(N - 1) * b.row(6 * N - 2) +
                   60.0 * T2(N - 1) * b.row(6 * N - 1));

        B2 << negVel, negAcc, negJer;
        gdT(N - 1) += B2.cwiseProduct(adjGdC.block<3, 2>(6 * N - 3, 0)).sum();
    }

    /**
     * @brief 将系数 C 的梯度传播到内点 P
     */
    template <typename EIGENMAT>
    inline void addPropCtoP(const Eigen::MatrixXd& adjGdC, EIGENMAT& gdInP) const {
        for (int i = 0; i < N - 1; i++) {
            gdInP.col(i) += adjGdC.row(6 * i + 5).transpose();
        }
    }

public:
    /**
     * @brief 重置优化器
     * @param headState 初始状态 (2x3)
     * @param tailState 终止状态 (2x3)
     * @param pieceNum 段数
     */
    inline void reset(const Eigen::MatrixXd& headState,
                      const Eigen::MatrixXd& tailState,
                      const int& pieceNum) {
        N = pieceNum;
        headPVA = headState;
        tailPVA = tailState;
        T1.resize(N);

        A.create(6 * N, 6, 6);
        b.resize(6 * N, 2);
        gdC.resize(6 * N, 2);
    }

    /**
     * @brief 生成轨迹
     * @param inPs 内点 (2 x (N-1))
     * @param ts 持续时间向量 (N)
     */
    inline void generate(const Eigen::MatrixXd& inPs,
                         const Eigen::VectorXd& ts) {
        T1 = ts;
        T2 = T1.cwiseProduct(T1);
        T3 = T2.cwiseProduct(T1);
        T4 = T2.cwiseProduct(T2);
        T5 = T4.cwiseProduct(T1);

        A.reset();
        b.setZero();

        // 初始状态约束
        A(0, 0) = 1.0;
        A(1, 1) = 1.0;
        A(2, 2) = 2.0;
        b.row(0) = headPVA.col(0).transpose();
        b.row(1) = headPVA.col(1).transpose();
        b.row(2) = headPVA.col(2).transpose();

        // 连接点约束
        for (int i = 0; i < N - 1; i++) {
            // 加加速度连续性
            A(6 * i + 3, 6 * i + 3) = 6.0;
            A(6 * i + 3, 6 * i + 4) = 24.0 * T1(i);
            A(6 * i + 3, 6 * i + 5) = 60.0 * T2(i);
            A(6 * i + 3, 6 * i + 9) = -6.0;

            // 加加速度导数连续性
            A(6 * i + 4, 6 * i + 4) = 24.0;
            A(6 * i + 4, 6 * i + 5) = 120.0 * T1(i);
            A(6 * i + 4, 6 * i + 10) = -24.0;

            // 位置连续性
            A(6 * i + 5, 6 * i) = 1.0;
            A(6 * i + 5, 6 * i + 1) = T1(i);
            A(6 * i + 5, 6 * i + 2) = T2(i);
            A(6 * i + 5, 6 * i + 3) = T3(i);
            A(6 * i + 5, 6 * i + 4) = T4(i);
            A(6 * i + 5, 6 * i + 5) = T5(i);
            A(6 * i + 6, 6 * i) = 1.0;
            A(6 * i + 6, 6 * i + 1) = T1(i);
            A(6 * i + 6, 6 * i + 2) = T2(i);
            A(6 * i + 6, 6 * i + 3) = T3(i);
            A(6 * i + 6, 6 * i + 4) = T4(i);
            A(6 * i + 6, 6 * i + 5) = T5(i);
            A(6 * i + 6, 6 * i + 6) = -1.0;

            // 速度连续性
            A(6 * i + 7, 6 * i + 1) = 1.0;
            A(6 * i + 7, 6 * i + 2) = 2 * T1(i);
            A(6 * i + 7, 6 * i + 3) = 3 * T2(i);
            A(6 * i + 7, 6 * i + 4) = 4 * T3(i);
            A(6 * i + 7, 6 * i + 5) = 5 * T4(i);
            A(6 * i + 7, 6 * i + 7) = -1.0;

            // 加速度连续性
            A(6 * i + 8, 6 * i + 2) = 2.0;
            A(6 * i + 8, 6 * i + 3) = 6 * T1(i);
            A(6 * i + 8, 6 * i + 4) = 12 * T2(i);
            A(6 * i + 8, 6 * i + 5) = 20 * T3(i);
            A(6 * i + 8, 6 * i + 8) = -2.0;

            b.row(6 * i + 5) = inPs.col(i).transpose();
        }

        // 终止状态约束
        A(6 * N - 3, 6 * N - 6) = 1.0;
        A(6 * N - 3, 6 * N - 5) = T1(N - 1);
        A(6 * N - 3, 6 * N - 4) = T2(N - 1);
        A(6 * N - 3, 6 * N - 3) = T3(N - 1);
        A(6 * N - 3, 6 * N - 2) = T4(N - 1);
        A(6 * N - 3, 6 * N - 1) = T5(N - 1);
        A(6 * N - 2, 6 * N - 5) = 1.0;
        A(6 * N - 2, 6 * N - 4) = 2 * T1(N - 1);
        A(6 * N - 2, 6 * N - 3) = 3 * T2(N - 1);
        A(6 * N - 2, 6 * N - 2) = 4 * T3(N - 1);
        A(6 * N - 2, 6 * N - 1) = 5 * T4(N - 1);
        A(6 * N - 1, 6 * N - 4) = 2;
        A(6 * N - 1, 6 * N - 3) = 6 * T1(N - 1);
        A(6 * N - 1, 6 * N - 2) = 12 * T2(N - 1);
        A(6 * N - 1, 6 * N - 1) = 20 * T3(N - 1);

        b.row(6 * N - 3) = tailPVA.col(0).transpose();
        b.row(6 * N - 2) = tailPVA.col(1).transpose();
        b.row(6 * N - 1) = tailPVA.col(2).transpose();

        A.factorizeLU();
        A.solve(b);
    }

    inline const Eigen::MatrixXd& get_b() const { return b; }
    inline const Eigen::VectorXd& get_T1() const { return T1; }
    inline Eigen::MatrixXd& get_gdC() { return gdC; }
    inline const int& get_N() const { return N; }

    /**
     * @brief 计算轨迹加加速度代价
     */
    inline double getTrajJerkCost() const {
        double objective = 0.0;
        for (int i = 0; i < N; i++) {
            objective += 36.0 * b.row(6 * i + 3).squaredNorm() * T1(i) +
                         144.0 * b.row(6 * i + 4).dot(b.row(6 * i + 3)) * T2(i) +
                         192.0 * b.row(6 * i + 4).squaredNorm() * T3(i) +
                         240.0 * b.row(6 * i + 5).dot(b.row(6 * i + 3)) * T3(i) +
                         720.0 * b.row(6 * i + 5).dot(b.row(6 * i + 4)) * T4(i) +
                         720.0 * b.row(6 * i + 5).squaredNorm() * T5(i);
        }
        return objective;
    }

    /**
     * @brief 获取关于时间 T 和内点 P 的梯度
     */
    template <typename EIGENVEC, typename EIGENMAT>
    inline void getGrad2TP(EIGENVEC& gdT, EIGENMAT& gdInPs) {
        solveAdjGradC(gdC);
        addPropCtoT(gdC, gdT);
        addPropCtoP(gdC, gdInPs);
    }

    /**
     * @brief 初始化代价和关于时间 T 的梯度
     */
    template <typename EIGENVEC>
    inline void initGradCost(EIGENVEC& gdT, double& cost) {
        gdT.setZero();
        gdC.setZero();
        cost = getTrajJerkCost();
        addGradJbyT(gdT);
        addGradJbyC(gdC);
    }

    /**
     * @brief 仅初始化平滑代价
     */
    inline void initSmoothCost(double& cost) {
        cost = getTrajJerkCost();
    }

    /**
     * @brief 仅初始化梯度
     */
    template <typename EIGENVEC>
    inline void initGradOnly(EIGENVEC& gdT) {
        gdT.setZero();
        gdC.setZero();
    }

    /**
     * @brief 评估轨迹代价和梯度 (包含约束惩罚)
     */
    template <typename EIGENVEC, typename EIGENMAT>
    inline void evalTrajCostGrad(const Eigen::VectorXi& cons,
                                  const Eigen::VectorXi& idxHs,
                                  const double& vmax,
                                  const double& amax,
                                  const double& kmax,
                                  const Eigen::Vector2d& ci,
                                  double& cost,
                                  EIGENVEC& gdT,
                                  EIGENMAT& gdInPs) {
        gdT.setZero();
        gdInPs.setZero();
        gdC.setZero();

        // 平滑代价
        cost = getTrajJerkCost();
        addGradJbyT(gdT);
        addGradJbyC(gdC);

        vmax_ = vmax;
        amax_ = amax;
        kmax_ = kmax;

        // 添加时间积分惩罚
        addTimeIntPenalty(cons, idxHs, ci, cost, gdT, gdC);

        solveAdjGradC(gdC);
        addPropCtoT(gdC, gdT);
        addPropCtoP(gdC, gdInPs);
    }

    /**
     * @brief 获取轨迹对象
     * @param s 方向标志
     */
    inline Trajectory getTraj(int s) const {
        Trajectory traj;
        traj.reserve(N);
        for (int i = 0; i < N; i++) {
            traj.emplace_back(T1(i), b.block<6, 2>(6 * i, 0).transpose().rowwise().reverse(), s);
        }
        return traj;
    }

    /**
     * @brief 获取初始约束点 (用于碰撞检测)
     * @param K 每段的采样点数
     */
    inline Eigen::MatrixXd getInitConstraintPoints(const int K) const {
        Eigen::MatrixXd pts(2, N * K + 1);
        Eigen::Vector2d pos;
        Eigen::Matrix<double, 6, 1> beta0;
        double s1, s2, s3, s4, s5;
        double step;
        int i_dp = 0;

        for (int i = 0; i < N; ++i) {
            const auto& c = b.block<6, 2>(i * 6, 0);
            step = T1(i) / K;
            s1 = 0.0;

            for (int j = 0; j <= K; ++j) {
                s2 = s1 * s1;
                s3 = s2 * s1;
                s4 = s2 * s2;
                s5 = s4 * s1;
                beta0 << 1.0, s1, s2, s3, s4, s5;
                pos = c.transpose() * beta0;
                pts.col(i_dp) = pos;

                s1 += step;
                if (j != K || (j == K && i == N - 1)) {
                    ++i_dp;
                }
            }
        }

        return pts;
    }

private:
    /**
     * @brief 添加时间积分惩罚 (速度、加速度、曲率约束)
     */
    inline void addTimeIntPenalty(const Eigen::VectorXi& cons,
                                   const Eigen::VectorXi& idxHs,
                                   const Eigen::Vector2d& ci,
                                   double& cost,
                                   Eigen::VectorXd& gdT,
                                   Eigen::MatrixXd& gdC) {
        // TODO: 实现时间积分惩罚
        // 这个函数需要根据约束条件添加速度、加速度、曲率约束的惩罚项
    }
};

} // namespace traj_opt

#endif // TRAJ_OPT_MIN_JERK_OPT_H