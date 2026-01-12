#ifndef TRAJ_OPT_TRAJECTORY_H
#define TRAJ_OPT_TRAJECTORY_H

#include <vector>
#include "piece.h"

namespace traj_opt {

/**
 * @brief Trajectory - 完整轨迹，由多个 Piece 组成
 */
class Trajectory {
private:
    typedef std::vector<Piece> Pieces;
    Pieces pieces;
    int direction;  // 方向标志

public:
    Trajectory() = default;

    /**
     * @brief 构造函数
     * @param durs 各段持续时间
     * @param cMats 各段系数矩阵
     * @param s 方向标志
     */
    Trajectory(const std::vector<double>& durs,
               const std::vector<CoefficientMat>& cMats, int s) {
        int N = std::min(durs.size(), cMats.size());
        pieces.reserve(N);
        for (int i = 0; i < N; i++) {
            pieces.emplace_back(durs[i], cMats[i], s);
        }
        direction = s;
    }

    inline int getSingul(double t) {
        double inner_t = t;
        if (t > getTotalDuration()) {
            inner_t = getTotalDuration();
        }
        int pieceIdx = locatePieceIdx(inner_t);
        return pieces[pieceIdx].getSingul(inner_t);
    }

    inline int getDirection() const { return direction; }
    inline int getPieceNum() const { return pieces.size(); }

    /**
     * @brief 获取所有段的持续时间向量
     */
    inline Eigen::VectorXd getDurations() const {
        int N = getPieceNum();
        Eigen::VectorXd durations(N);
        for (int i = 0; i < N; i++) {
            durations(i) = pieces[i].getDuration();
        }
        return durations;
    }

    /**
     * @brief 获取总持续时间
     */
    inline double getTotalDuration() const {
        int N = getPieceNum();
        double totalDuration = 0.0;
        for (int i = 0; i < N; i++) {
            totalDuration += pieces[i].getDuration();
        }
        return totalDuration;
    }

    /**
     * @brief 获取持续时间向量 (1维)
     */
    inline Eigen::VectorXd getDurationVec() const {
        Eigen::VectorXd total_duration(1);
        total_duration.setZero();
        for (int i = 0; i < getPieceNum(); i++) {
            total_duration(0) += pieces[i].getDuration();
        }
        return total_duration;
    }

    /**
     * @brief 获取所有位置点 (2D)
     */
    inline Eigen::MatrixXd getPositions() const {
        int N = getPieceNum();
        Eigen::MatrixXd positions(2, N + 1);
        for (int i = 0; i < N; i++) {
            positions.col(i) = pieces[i].getCoeffMat().col(5);
        }
        positions.col(N) = pieces[N - 1].getPos(pieces[N - 1].getDuration());
        return positions;
    }

    /**
     * @brief 获取所有内点 (不包括起点和终点)
     */
    inline Eigen::MatrixXd getInnerPoints() const {
        int N = getPieceNum();
        Eigen::MatrixXd points(2, N - 1);
        for (int i = 1; i < N; i++) {
            points.col(i - 1) = pieces[i].getCoeffMat().col(5);
        }
        return points;
    }

    /**
     * @brief 获取初始状态 (位置, 速度, 加速度)
     */
    inline Eigen::MatrixXd getInitState() const {
        Eigen::MatrixXd initState(2, 3);
        Eigen::Vector2d initPos = pieces[0].getPos(0.0);
        Eigen::Vector2d initVel = pieces[0].getdSigma(0.0);
        Eigen::Vector2d initAcc = pieces[0].getddSigma(0.0);
        initState.col(0) = initPos;
        initState.col(1) = initVel;
        initState.col(2) = initAcc;
        return initState;
    }

    /**
     * @brief 获取终止状态 (位置, 速度, 加速度)
     */
    inline Eigen::MatrixXd getFinalState() const {
        int N = getPieceNum();
        Eigen::MatrixXd finalState(2, 3);
        Eigen::Vector2d finalPos = pieces[N - 1].getPos(pieces[N - 1].getDuration());
        Eigen::Vector2d finalVel = pieces[N - 1].getdSigma(pieces[N - 1].getDuration());
        Eigen::Vector2d finalAcc = pieces[N - 1].getddSigma(pieces[N - 1].getDuration());
        finalState.col(0) = finalPos;
        finalState.col(1) = finalVel;
        finalState.col(2) = finalAcc;
        return finalState;
    }

    inline const Piece& operator[](int i) const { return pieces[i]; }
    inline Piece& operator[](int i) { return pieces[i]; }

    inline void clear(void) { pieces.clear(); }

    inline Pieces::const_iterator begin() const { return pieces.begin(); }
    inline Pieces::const_iterator end() const { return pieces.end(); }
    inline Pieces::iterator begin() { return pieces.begin(); }
    inline Pieces::iterator end() { return pieces.end(); }

    inline void reserve(const int& n) { pieces.reserve(n); }

    inline void emplace_back(const Piece& piece) {
        pieces.emplace_back(piece);
    }

    inline void emplace_back(const double& dur,
                             const CoefficientMat& cMat, int s) {
        pieces.emplace_back(dur, cMat, s);
        direction = s;
    }

    inline void append(const Trajectory& traj) {
        pieces.insert(pieces.end(), traj.begin(), traj.end());
    }

    /**
     * @brief 定位包含时间 t 的段索引，并返回相对时间
     * @param t 输入时间，函数会修改为相对时间
     * @return 段索引
     */
    inline int locatePieceIdx(double& t) const {
        int N = getPieceNum();
        int idx;
        double dur;
        for (idx = 0; idx < N && t > (dur = pieces[idx].getDuration()); idx++) {
            t -= dur;
        }
        if (idx == N) {
            idx--;
            t += pieces[idx].getDuration();
        }
        return idx;
    }

    inline int locatePieceIdx2(double t) const {
        int N = getPieceNum();
        int idx;
        double dur;
        for (idx = 0; idx < N && t > (dur = pieces[idx].getDuration()); idx++) {
            t -= dur;
        }
        if (idx == N) {
            idx--;
            t += pieces[idx].getDuration();
        }
        return idx;
    }

    /**
     * @brief 获取位置
     * @param t 时间参数
     */
    inline Eigen::Vector2d getPos(double t) const {
        int pieceIdx = locatePieceIdx(t);
        return pieces[pieceIdx].getPos(t);
    }

    /**
     * @brief 获取旋转矩阵
     * @param t 时间参数
     */
    inline Eigen::Matrix2d getR(double t) const {
        int pieceIdx = locatePieceIdx(t);
        return pieces[pieceIdx].getR(t);
    }

    /**
     * @brief 获取旋转矩阵导数
     * @param t 时间参数
     */
    inline Eigen::Matrix2d getRdot(double t) const {
        int pieceIdx = locatePieceIdx(t);
        return pieces[pieceIdx].getRdot(t);
    }

    /**
     * @brief 设置边界障碍物顶点
     * @param t 时间参数
     * @param d_x x方向尺寸
     * @param d_y y方向尺寸
     */
    inline std::vector<Eigen::Vector2d> setBoundObs(double t, double d_x, double d_y) const {
        int pieceIdx = locatePieceIdx(t);
        return pieces[pieceIdx].setBoundObs(t, d_x, d_y);
    }

    /**
     * @brief 获取速度向量
     * @param t 时间参数
     */
    inline Eigen::Vector2d getdSigma(double t) const {
        int pieceIdx = locatePieceIdx(t);
        return pieces[pieceIdx].getdSigma(t);
    }

    /**
     * @brief 获取加速度向量
     * @param t 时间参数
     */
    inline Eigen::Vector2d getddSigma(double t) const {
        int pieceIdx = locatePieceIdx(t);
        return pieces[pieceIdx].getddSigma(t);
    }

    /**
     * @brief 获取速度标量
     * @param t 时间参数
     */
    inline double getVel(double t) const {
        int pieceIdx = locatePieceIdx(t);
        return pieces[pieceIdx].getVel(t);
    }

    /**
     * @brief 获取加速度标量
     * @param t 时间参数
     */
    inline double getAcc(double t) const {
        int pieceIdx = locatePieceIdx(t);
        return pieces[pieceIdx].getAcc(t);
    }

    /**
     * @brief 获取航向角
     * @param t 时间参数
     */
    inline double getAngle(double t) const {
        int pieceIdx = locatePieceIdx(t);
        return pieces[pieceIdx].getAngle(t);
    }

    /**
     * @brief 获取曲率
     * @param t 时间参数
     */
    inline double getCurv(double t) const {
        int pieceIdx = locatePieceIdx(t);
        return pieces[pieceIdx].getCurv(t);
    }

    /**
     * @brief 获取连接点位置
     * @param juncIdx 连接点索引 (0 ~ getPieceNum())
     */
    inline Eigen::Vector2d getJuncPos(int juncIdx) const {
        if (juncIdx != getPieceNum()) {
            return pieces[juncIdx].getCoeffMat().col(5);
        } else {
            return pieces[juncIdx - 1].getPos(pieces[juncIdx - 1].getDuration());
        }
    }

    /**
     * @brief 获取连接点速度
     * @param juncIdx 连接点索引
     */
    inline Eigen::Vector2d getJuncdSigma(int juncIdx) const {
        if (juncIdx != getPieceNum()) {
            return pieces[juncIdx].getCoeffMat().col(4);
        } else {
            return pieces[juncIdx - 1].getdSigma(pieces[juncIdx - 1].getDuration());
        }
    }

    /**
     * @brief 获取连接点加速度
     * @param juncIdx 连接点索引
     */
    inline Eigen::Vector2d getJuncddSigma(int juncIdx) const {
        if (juncIdx != getPieceNum()) {
            return pieces[juncIdx].getCoeffMat().col(3) * 2.0;
        } else {
            return pieces[juncIdx - 1].getddSigma(pieces[juncIdx - 1].getDuration());
        }
    }

    /**
     * @brief 定位段索引并返回相对比例
     * @param t 输入时间，函数会修改为相对时间
     * @return pair<段索引, 相对比例>
     */
    inline std::pair<int, double> locatePieceIdxWithRatio(double& t) const {
        int N = getPieceNum();
        int idx;
        double dur;
        for (idx = 0; idx < N && t > (dur = pieces[idx].getDuration()); idx++) {
            t -= dur;
        }
        if (idx == N) {
            idx--;
            t += pieces[idx].getDuration();
        }
        std::pair<int, double> idx_ratio;
        idx_ratio.first = idx;
        idx_ratio.second = t / dur;
        return idx_ratio;
    }

    /**
     * @brief 获取位置并返回段索引和比例
     * @param t 时间参数
     * @param idx_ratio 输出参数：段索引和比例
     */
    inline Eigen::Vector2d getPoswithIdxRatio(double t, std::pair<int, double>& idx_ratio) const {
        idx_ratio = locatePieceIdxWithRatio(t);
        return pieces[idx_ratio.first].getPos(t);
    }
};

} // namespace traj_opt

#endif // TRAJ_OPT_TRAJECTORY_H