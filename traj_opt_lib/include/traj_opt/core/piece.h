#ifndef TRAJ_OPT_PIECE_H
#define TRAJ_OPT_PIECE_H

#include <Eigen/Eigen>
#include <cmath>
#include <vector>

namespace traj_opt {

constexpr double PI = 3.1415926;

typedef Eigen::Matrix<double, 2, 6> CoefficientMat;
typedef Eigen::Matrix<double, 2, 5> VelCoefficientMat;
typedef Eigen::Matrix<double, 2, 4> AccCoefficientMat;

/**
 * @brief Piece - 单个轨迹段，由多项式表示
 *
 * 使用5阶多项式表示2D轨迹段：
 * sigma(t) = c0 + c1*t + c2*t^2 + c3*t^3 + c4*t^4 + c5*t^5
 */
class Piece {
private:
    double duration;              // 轨迹段持续时间
    CoefficientMat coeffMat;      // 多项式系数矩阵 (2 x 6)

    int dim = 2;                  // 维度 (2D)
    int order = 5;                // 多项式阶数 (5阶)
    int singul;                   // 奇异性标志 (1: 正向, -1: 反向)

public:
    Piece() = default;

    /**
     * @brief 构造函数
     * @param dur 轨迹段持续时间
     * @param cMat 多项式系数矩阵
     * @param s 奇异性标志
     */
    Piece(double dur, const CoefficientMat& cMat, int s)
        : duration(dur), coeffMat(cMat), singul(s) {}

    inline int getDim() const { return dim; }
    inline int getOrder() const { return order; }
    inline double getDuration() const { return duration; }
    inline const CoefficientMat& getCoeffMat() const { return coeffMat; }
    inline int getSingul(const double& t) const { return singul; }

    /**
     * @brief 获取速度系数矩阵
     */
    inline VelCoefficientMat getVelCoeffMat() const {
        VelCoefficientMat velCoeffMat;
        int n = 1;
        for (int i = 4; i >= 0; i--) {
            velCoeffMat.col(i) = n * coeffMat.col(i);
            n++;
        }
        return velCoeffMat;
    }

    /**
     * @brief 获取位置 (后轴中心)
     * @param t 时间参数 [0, duration]
     */
    inline Eigen::Vector2d getPos(const double& t) const {
        Eigen::Vector2d pos(0.0, 0.0);
        double tn = 1.0;
        for (int i = order; i >= 0; i--) {
            pos += tn * coeffMat.col(i);
            tn *= t;
        }
        return pos;
    }

    /**
     * @brief 获取旋转矩阵
     * @param t 时间参数
     */
    inline Eigen::Matrix2d getR(const double& t) const {
        Eigen::Vector2d current_v = getdSigma(t);
        Eigen::Matrix2d rotation_matrix;
        rotation_matrix << current_v(0), -current_v(1),
                           current_v(1), current_v(0);
        rotation_matrix = singul * rotation_matrix / current_v.norm();
        return rotation_matrix;
    }

    /**
     * @brief 获取旋转矩阵的导数
     * @param t 时间参数
     */
    inline Eigen::Matrix2d getRdot(const double& t) const {
        Eigen::Vector2d current_v = getdSigma(t);
        Eigen::Vector2d current_a = getddSigma(t);
        Eigen::Matrix2d temp_a_ba, temp_v_bv;
        temp_a_ba << current_a(0), -current_a(1),
                     current_a(1), current_a(0);
        temp_v_bv << current_v(0), -current_v(1),
                     current_v(1), current_v(0);
        Eigen::Matrix2d R_dot = singul * (temp_a_ba / current_v.norm() -
                                          temp_v_bv / std::pow(current_v.norm(), 3) *
                                          (current_v.transpose() * current_a));
        return R_dot;
    }

    /**
     * @brief 设置边界障碍物顶点
     * @param t 时间参数
     * @param d_x x方向尺寸
     * @param d_y y方向尺寸
     */
    inline std::vector<Eigen::Vector2d> setBoundObs(const double& t, double d_x, double d_y) const {
        std::vector<Eigen::Vector2d> BoundObs;
        Eigen::Vector2d pos = getPos(t);
        double angle = getAngle(t);

        double cos_theta = std::cos(angle);
        double sin_theta = std::sin(angle);
        double c_x = pos(0);
        double c_y = pos(1);

        double d_wx = d_y * sin_theta;
        double d_wy = d_y * cos_theta;
        double d_lx = d_x * cos_theta;
        double d_ly = d_x * sin_theta;

        // 逆时针从左前顶点开始
        BoundObs.push_back(Eigen::Vector2d(c_x - d_wx + d_lx, c_y + d_wy + d_ly));
        BoundObs.push_back(Eigen::Vector2d(c_x - d_wx - d_lx, c_y - d_ly + d_wy));
        BoundObs.push_back(Eigen::Vector2d(c_x + d_wx - d_lx, c_y - d_wy - d_ly));
        BoundObs.push_back(Eigen::Vector2d(c_x + d_wx + d_lx, c_y + d_ly - d_wy));

        return BoundObs;
    }

    /**
     * @brief 获取一阶导数 (速度向量)
     * @param t 时间参数
     */
    inline Eigen::Vector2d getdSigma(const double& t) const {
        Eigen::Vector2d dsigma(0.0, 0.0);
        double tn = 1.0;
        int n = 1;

        for (int i = order - 1; i >= 0; i--) {
            dsigma += n * tn * coeffMat.col(i);
            tn *= t;
            n++;
        }
        return dsigma;
    }

    /**
     * @brief 获取二阶导数 (加速度向量)
     * @param t 时间参数
     */
    inline Eigen::Vector2d getddSigma(const double& t) const {
        Eigen::Vector2d ddsigma(0.0, 0.0);
        double tn = 1.0;
        int m = 1;
        int n = 2;

        for (int i = order - 2; i >= 0; i--) {
            ddsigma += m * n * tn * coeffMat.col(i);
            tn *= t;
            m++;
            n++;
        }
        return ddsigma;
    }

    /**
     * @brief 获取三阶导数 (加加速度向量)
     * @param t 时间参数
     */
    inline Eigen::Vector2d getdddSigma(const double& t) const {
        Eigen::Vector2d dddsigma(0.0, 0.0);
        double tn = 1.0;
        int l = 1, m = 2, n = 3;

        for (int i = order - 3; i >= 0; i--) {
            dddsigma += l * m * n * tn * coeffMat.col(i);
            tn *= t;
            l++;
            m++;
            n++;
        }
        return dddsigma;
    }

    /**
     * @brief 获取航向角
     * @param t 时间参数
     */
    inline double getAngle(const double& t) const {
        Eigen::Vector2d dsigma = getdSigma(t);
        return std::atan2(singul * dsigma(1), singul * dsigma(0));
    }

    /**
     * @brief 获取曲率
     * @param t 时间参数
     */
    inline double getCurv(const double& t) const {
        Eigen::Vector2d dsigma = getdSigma(t);
        Eigen::Vector2d ddsigma = getddSigma(t);

        if (dsigma.norm() < 1e-6) {
            return 0.0;
        } else {
            return singul * (dsigma(0) * ddsigma(1) - dsigma(1) * ddsigma(0)) /
                   std::pow(dsigma.norm(), 3);
        }
    }

    /**
     * @brief 获取速度标量
     * @param t 时间参数
     */
    inline double getVel(const double& t) const {
        Eigen::Vector2d dsigma = getdSigma(t);
        return singul * dsigma.norm();
    }

    /**
     * @brief 获取加速度标量
     * @param t 时间参数
     */
    inline double getAcc(const double& t) const {
        Eigen::Vector2d dsigma = getdSigma(t);
        Eigen::Vector2d ddsigma = getddSigma(t);

        if (dsigma.norm() < 1e-6) {
            return 0.0;
        } else {
            return singul * (dsigma(0) * ddsigma(0) + dsigma(1) * ddsigma(1)) / dsigma.norm();
        }
    }

    /**
     * @brief 获取归一化位置系数矩阵
     */
    inline CoefficientMat normalizePosCoeffMat() const {
        CoefficientMat nPosCoeffsMat;
        double t = 1.0;
        for (int i = order; i >= 0; i--) {
            nPosCoeffsMat.col(i) = coeffMat.col(i) * t;
            t *= duration;
        }
        return nPosCoeffsMat;
    }
};

} // namespace traj_opt

#endif // TRAJ_OPT_PIECE_H