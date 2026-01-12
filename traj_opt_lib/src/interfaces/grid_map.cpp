#include "traj_opt/utils/logger.h"
#include "traj_opt/interfaces/map_interface.h"
#include <cmath>

namespace traj_opt {

GridMap::GridMap()
    : resolution_(0.1), inv_resolution_(10.0),
      origin_(0.0, 0.0), map_size_(10.0, 10.0) {
    grid_size_ = (map_size_ / resolution_).cast<int>();
    grid_data_.resize(grid_size_(0) * grid_size_(1), GridState::FREE);
}

bool GridMap::buildFromPointCloud(const std::vector<Eigen::Vector3d>& points,
                                   double resolution,
                                   const Eigen::Vector3d& origin,
                                   const Eigen::Vector3d& map_size) {
    resolution_ = resolution;
    inv_resolution_ = 1.0 / resolution;
    origin_ = origin.head<2>();
    map_size_ = map_size.head<2>();
    grid_size_ = (map_size_ / resolution_).cast<int>();

    // 初始化为FREE
    grid_data_.resize(grid_size_(0) * grid_size_(1), GridState::FREE);

    // 将点云投影到2D栅格
    for (const auto& pt : points) {
        Eigen::Vector2d pos = pt.head<2>();
        if (!isInMap(pos)) continue;

        Eigen::Vector2i idx;
        if (posToIndex(pos, idx)) {
            int index = idx(1) * grid_size_(0) + idx(0);
            grid_data_[index] = GridState::OCCUPIED;
        }
    }

    return true;
}

bool GridMap::buildFromGridData(const std::vector<int>& grid_data,
                                 double resolution,
                                 const Eigen::Vector3d& origin,
                                 const Eigen::Vector3d& map_size) {
    resolution_ = resolution;
    inv_resolution_ = 1.0 / resolution;
    origin_ = origin.head<2>();
    map_size_ = map_size.head<2>();
    grid_size_ = (map_size_ / resolution_).cast<int>();

    grid_data_ = grid_data;
    return true;
}

bool GridMap::isOccupied(const Eigen::Vector2d& point) const {
    if (!isInMap(point)) return true;

    Eigen::Vector2i idx;
    if (!const_cast<GridMap*>(this)->posToIndex(point, idx)) return true;

    int index = idx(1) * grid_size_(0) + idx(0);
    return grid_data_[index] == GridState::OCCUPIED;
}

bool GridMap::isLineCollisionFree(const Eigen::Vector2d& start,
                                   const Eigen::Vector2d& end) const {
    Eigen::Vector2d diff = end - start;
    double dist = diff.norm();

    if (dist < resolution_) {
        return !isOccupied(end);
    }

    // 采样检查
    int num_samples = static_cast<int>(ceil(dist / resolution_));
    for (int i = 0; i <= num_samples; ++i) {
        double t = static_cast<double>(i) / num_samples;
        Eigen::Vector2d pt = start + t * diff;
        if (isOccupied(pt)) {
            return false;
        }
    }

    return true;
}

double GridMap::getResolution() const {
    return resolution_;
}

Eigen::Vector2d GridMap::getOrigin() const {
    return origin_;
}

Eigen::Vector2d GridMap::getMapSize() const {
    return map_size_;
}

int GridMap::getGridState(const Eigen::Vector2i& index) const {
    if (!isInMap(index)) return GridState::UNKNOWN;

    int idx = index(1) * grid_size_(0) + index(0);
    return grid_data_[idx];
}

int GridMap::getGridState(const Eigen::Vector2d& position) const {
    Eigen::Vector2i index;
    if (!const_cast<GridMap*>(this)->posToIndex(position, index)) {
        return GridState::UNKNOWN;
    }
    return getGridState(index);
}

bool GridMap::posToIndex(const Eigen::Vector2d& pos, Eigen::Vector2i& index) const {
    index = ((pos - origin_) * inv_resolution_).cast<int>();

    if (index(0) < 0 || index(0) >= grid_size_(0) ||
        index(1) < 0 || index(1) >= grid_size_(1)) {
        return false;
    }

    return true;
}

bool GridMap::indexToPos(const Eigen::Vector2i& index, Eigen::Vector2d& pos) const {
    if (!isInMap(index)) return false;

    pos = origin_ + index.cast<double>() * resolution_;
    return true;
}

bool GridMap::isInMap(const Eigen::Vector2d& pos) const {
    Eigen::Vector2d relative_pos = pos - origin_;
    return relative_pos(0) >= 0 && relative_pos(0) < map_size_(0) &&
           relative_pos(1) >= 0 && relative_pos(1) < map_size_(1);
}

bool GridMap::isInMap(const Eigen::Vector2i& index) const {
    return index(0) >= 0 && index(0) < grid_size_(0) &&
           index(1) >= 0 && index(1) < grid_size_(1);
}

} // namespace traj_opt