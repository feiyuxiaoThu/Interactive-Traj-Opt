#ifndef TRAJ_OPT_MAP_INTERFACE_H
#define TRAJ_OPT_MAP_INTERFACE_H

#include "planner_interface.h"
#include <Eigen/Eigen>
#include <vector>

namespace traj_opt {

// 栅格地图实现
class GridMap : public MapInterface {
public:
    GridMap();

    // 从点云构建地图
    bool buildFromPointCloud(const std::vector<Eigen::Vector3d>& points,
                             double resolution,
                             const Eigen::Vector3d& origin,
                             const Eigen::Vector3d& map_size);

    // 从栅格数据构建地图
    bool buildFromGridData(const std::vector<int>& grid_data,
                           double resolution,
                           const Eigen::Vector3d& origin,
                           const Eigen::Vector3d& map_size);

    // MapInterface 实现
    bool isOccupied(const Eigen::Vector2d& point) const override;
    bool isLineCollisionFree(const Eigen::Vector2d& start,
                             const Eigen::Vector2d& end) const override;
    double getResolution() const override;
    Eigen::Vector2d getOrigin() const override;
    Eigen::Vector2d getMapSize() const override;

    // 获取栅格状态
    int getGridState(const Eigen::Vector2i& index) const;
    int getGridState(const Eigen::Vector2d& position) const;

    // 位置和索引转换
    bool posToIndex(const Eigen::Vector2d& pos, Eigen::Vector2i& index) const;
    bool indexToPos(const Eigen::Vector2i& index, Eigen::Vector2d& pos) const;

    // 检查点是否在地图内
    bool isInMap(const Eigen::Vector2d& pos) const;
    bool isInMap(const Eigen::Vector2i& index) const;

private:
    std::vector<int> grid_data_;
    double resolution_;
    double inv_resolution_;
    Eigen::Vector2d origin_;
    Eigen::Vector2d map_size_;
    Eigen::Vector2i grid_size_;

    enum GridState {
        FREE = 0,
        OCCUPIED = 1,
        UNKNOWN = 2
    };
};

} // namespace traj_opt

#endif // TRAJ_OPT_MAP_INTERFACE_H