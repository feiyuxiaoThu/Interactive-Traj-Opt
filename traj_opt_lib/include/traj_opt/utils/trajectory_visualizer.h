#ifndef TRAJ_OPT_TRAJECTORY_VISUALIZER_H
#define TRAJ_OPT_TRAJECTORY_VISUALIZER_H

#include <vector>
#include <string>
#include <map>
#include <Eigen/Eigen>
#include "../interfaces/planner_interface.h"

namespace traj_opt {

/**
 * @brief 轨迹可视化器
 *
 * 使用 matplotlib-cpp 绘制多车规划轨迹
 * 包含路径（位置）和速度两个子图
 */
class TrajectoryVisualizer {
public:
    struct TrajectoryData {
        int vehicle_id;
        std::string label;
        std::string color;
        std::vector<VehicleState> states;
        std::vector<double> timestamps;
    };

    TrajectoryVisualizer();
    ~TrajectoryVisualizer();

    /**
     * @brief 添加轨迹数据
     * @param vehicle_id 车辆ID
     * @param states 状态序列
     * @param timestamps 时间戳序列
     * @param label 标签（默认为 "Vehicle {id}"）
     * @param color 颜色（默认自动分配）
     */
    void addTrajectory(int vehicle_id,
                       const std::vector<VehicleState>& states,
                       const std::vector<double>& timestamps,
                       const std::string& label = "",
                       const std::string& color = "");

    /**
     * @brief 添加规划结果
     * @param vehicle_id 车辆ID
     * @param result 规划结果
     * @param label 标签（默认为 "Vehicle {id}"）
     * @param color 颜色（默认自动分配）
     */
    void addPlanningResult(int vehicle_id,
                           const PlanningResult& result,
                           const std::string& label = "",
                           const std::string& color = "");

    /**
     * @brief 清空所有轨迹数据
     */
    void clear();

    /**
     * @brief 绘制轨迹
     * @param title 图表标题
     * @param save_path 保存路径（如果为空则不保存）
     * @param show 是否显示图表
     */
    void visualize(const std::string& title = "Multi-Vehicle Trajectory Planning",
                   const std::string& save_path = "",
                   bool show = true);

    /**
     * @brief 设置图表大小
     * @param width 宽度（英寸）
     * @param height 高度（英寸）
     */
    void setFigureSize(double width, double height);

    /**
     * @brief 设置路径图标题
     */
    void setPathTitle(const std::string& title);

    /**
     * @brief 设置速度图标题
     */
    void setVelocityTitle(const std::string& title);

    /**
     * @brief 设置是否绘制起点和终点标记
     */
    void setDrawStartEndMarkers(bool draw);

private:
    std::vector<TrajectoryData> trajectories_;
    std::map<int, std::string> color_map_;
    int color_index_;

    // 图表设置
    double figure_width_;
    double figure_height_;
    std::string path_title_;
    std::string velocity_title_;
    bool draw_start_end_markers_;

    /**
     * @brief 获取颜色
     * @param vehicle_id 车辆ID
     * @return 颜色字符串
     */
    std::string getColor(int vehicle_id);

    /**
     * @brief 绘制路径子图（左侧）
     */
    void drawPathSubplot();

    /**
     * @brief 绘制速度子图（右侧）
     */
    void drawVelocitySubplot();

    /**
     * @brief 绘制起点和终点标记
     * @param states 状态序列
     * @param color 颜色
     */
    void drawStartEndMarkers(const std::vector<VehicleState>& states,
                             const std::string& color);
};

} // namespace traj_opt

#endif // TRAJ_OPT_TRAJECTORY_VISUALIZER_H