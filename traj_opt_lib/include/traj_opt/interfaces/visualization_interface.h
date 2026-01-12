#ifndef TRAJ_OPT_VISUALIZATION_INTERFACE_H
#define TRAJ_OPT_VISUALIZATION_INTERFACE_H

#include "planner_interface.h"
#include <Eigen/Eigen>
#include <vector>
#include <string>

namespace traj_opt {

// 可视化数据结构
struct VisualizationData {
    // 轨迹
    std::vector<Eigen::Vector2d> trajectory;
    std::vector<double> trajectory_yaw;

    // 参考路径
    std::vector<Eigen::Vector2d> reference_path;
    std::vector<double> reference_yaw;

    // 安全走廊
    std::vector<std::vector<Eigen::Vector2d>> safety_corridors;

    // 障碍物
    std::vector<std::vector<Eigen::Vector2d>> obstacles;

    // 搜索节点（用于调试）
    std::vector<Eigen::Vector2d> search_nodes;
    std::vector<int> search_node_types;

    // 时间戳
    double timestamp;

    VisualizationData() : timestamp(0) {}
};

// 可视化接口
class VisualizationInterface {
public:
    virtual ~VisualizationInterface() = default;

    // 更新可视化数据
    virtual void update(const VisualizationData& data) = 0;

    // 清除可视化
    virtual void clear() = 0;

    // 保存为文件（用于matplotlibcpp）
    virtual bool saveToFile(const std::string& filename) const = 0;

    // 获取数据
    virtual const VisualizationData& getData() const = 0;
};

// 简单的可视化实现（保存为JSON）
class SimpleVisualization : public VisualizationInterface {
public:
    SimpleVisualization();

    void update(const VisualizationData& data) override;
    void clear() override;
    bool saveToFile(const std::string& filename) const override;
    const VisualizationData& getData() const override;

private:
    VisualizationData data_;
};

} // namespace traj_opt

#endif // TRAJ_OPT_VISUALIZATION_INTERFACE_H