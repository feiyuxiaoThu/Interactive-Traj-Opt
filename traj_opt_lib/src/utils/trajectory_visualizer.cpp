#include "traj_opt/utils/trajectory_visualizer.h"
#include "traj_opt/utils/matplotlibcpp.h"
#include <sstream>
#include <iomanip>
#include <algorithm>

namespace traj_opt {

namespace plt = matplotlibcpp;

// 预定义颜色列表
static const std::vector<std::string> COLOR_PALETTE = {
    "r", "b", "g", "c", "m", "y", "k", "orange", "purple", "brown",
    "pink", "gray", "olive", "cyan", "magenta", "lime", "indigo", "violet"
};

TrajectoryVisualizer::TrajectoryVisualizer()
    : color_index_(0),
      figure_width_(1400),
      figure_height_(600),
      path_title_("Trajectory Paths"),
      velocity_title_("Velocity Profiles"),
      draw_start_end_markers_(true) {
}

TrajectoryVisualizer::~TrajectoryVisualizer() {
    // 不调用 plt::close()，避免在析构时出现问题
}

void TrajectoryVisualizer::addTrajectory(int vehicle_id,
                                         const std::vector<VehicleState>& states,
                                         const std::vector<double>& timestamps,
                                         const std::string& label,
                                         const std::string& color) {
    TrajectoryData data;
    data.vehicle_id = vehicle_id;
    data.states = states;
    data.timestamps = timestamps;

    // 设置标签
    if (label.empty()) {
        data.label = "Vehicle " + std::to_string(vehicle_id);
    } else {
        data.label = label;
    }

    // 设置颜色
    if (color.empty()) {
        data.color = getColor(vehicle_id);
    } else {
        data.color = color;
        color_map_[vehicle_id] = color;
    }

    trajectories_.push_back(data);
}

void TrajectoryVisualizer::addPlanningResult(int vehicle_id,
                                             const PlanningResult& result,
                                             const std::string& label,
                                             const std::string& color) {
    addTrajectory(vehicle_id, result.trajectory, result.timestamps, label, color);
}

void TrajectoryVisualizer::clear() {
    trajectories_.clear();
    color_map_.clear();
    color_index_ = 0;
}

void TrajectoryVisualizer::visualize(const std::string& title,
                                      const std::string& save_path,
                                      bool show) {
    if (trajectories_.empty()) {
        std::cerr << "Warning: No trajectories to visualize!" << std::endl;
        return;
    }

    std::cout << "Starting visualization with " << trajectories_.size() << " trajectories..." << std::endl;

    // 设置非交互式后端（用于无头环境）
    // plt::backend("Agg");  // 注释掉，看看是否能工作

    // 创建图表
    plt::figure_size(figure_width_, figure_height_);

    // 绘制路径子图（左侧）
    plt::subplot(1, 2, 1);
    drawPathSubplot();

    // 绘制速度子图（右侧）
    plt::subplot(1, 2, 2);
    drawVelocitySubplot();

    // 设置总标题
    if (!title.empty()) {
        plt::suptitle(title);
    }

    // 保存图表
    if (!save_path.empty()) {
        std::cout << "Saving figure to: " << save_path << std::endl;
        try {
            // 使用 save 函数，并设置 DPI 为 100
            plt::save(save_path, 100);
            std::cout << "Figure saved successfully!" << std::endl;
        } catch (const std::exception& e) {
            std::cerr << "Failed to save figure: " << e.what() << std::endl;
            throw;
        }
    }

    // 显示图表
    if (show) {
        plt::show();
    }

    std::cout << "Visualization completed!" << std::endl;
}

void TrajectoryVisualizer::setFigureSize(double width, double height) {
    figure_width_ = width;
    figure_height_ = height;
}

void TrajectoryVisualizer::setPathTitle(const std::string& title) {
    path_title_ = title;
}

void TrajectoryVisualizer::setVelocityTitle(const std::string& title) {
    velocity_title_ = title;
}

void TrajectoryVisualizer::setDrawStartEndMarkers(bool draw) {
    draw_start_end_markers_ = draw;
}

std::string TrajectoryVisualizer::getColor(int vehicle_id) {
    // 检查是否已经为该车辆分配了颜色
    auto it = color_map_.find(vehicle_id);
    if (it != color_map_.end()) {
        return it->second;
    }

    // 分配新颜色
    std::string color = COLOR_PALETTE[color_index_ % COLOR_PALETTE.size()];
    color_map_[vehicle_id] = color;
    color_index_++;
    return color;
}

void TrajectoryVisualizer::drawPathSubplot() {
    plt::title(path_title_);
    plt::xlabel("X (m)");
    plt::ylabel("Y (m)");
    plt::grid(true);
    plt::axis("equal");

    // 绘制每条轨迹
    for (const auto& traj_data : trajectories_) {
        std::vector<double> x, y;
        x.reserve(traj_data.states.size());
        y.reserve(traj_data.states.size());

        for (const auto& state : traj_data.states) {
            x.push_back(state.x);
            y.push_back(state.y);
        }

        // 绘制轨迹线（使用不同颜色）
        plt::plot(x, y, {
            {"color", traj_data.color},
            {"linewidth", "3"},
            {"label", traj_data.label}
        });

        // 绘制标记点（深灰色圆角矩形）
        if (!traj_data.states.empty()) {
            // 在轨迹上每隔一定距离绘制标记点
            int step = std::max(1, (int)traj_data.states.size() / 10);  // 每 10 个点绘制一个标记
            for (size_t i = 0; i < traj_data.states.size(); i += step) {
                std::vector<double> marker_x = {traj_data.states[i].x};
                std::vector<double> marker_y = {traj_data.states[i].y};
                plt::scatter(marker_x, marker_y, 100.0, {
                    {"color", "#404040"},
                    {"marker", "s"},
                    {"s", "80"}
                });
            }
        }
    }

    // 暂时移除图例（legend 功能有问题）
    // plt::legend();
}

void TrajectoryVisualizer::drawVelocitySubplot() {
    plt::title(velocity_title_);
    plt::xlabel("Time (s)");
    plt::ylabel("Velocity (m/s)");
    plt::grid(true);

    // 绘制每条轨迹的速度曲线
    for (const auto& traj_data : trajectories_) {
        std::vector<double> time, velocity;
        time.reserve(traj_data.timestamps.size());
        velocity.reserve(traj_data.states.size());

        for (size_t i = 0; i < traj_data.states.size() && i < traj_data.timestamps.size(); ++i) {
            time.push_back(traj_data.timestamps[i]);
            velocity.push_back(traj_data.states[i].v);
        }

        // 绘制速度曲线（使用不同颜色）
        plt::plot(time, velocity, {
            {"color", traj_data.color},
            {"linewidth", "3"},
            {"label", traj_data.label}
        });

        // 绘制标记点（深灰色圆角矩形）
        if (!time.empty()) {
            int step = std::max(1, (int)time.size() / 10);  // 每 10 个点绘制一个标记
            for (size_t i = 0; i < time.size(); i += step) {
                std::vector<double> marker_t = {time[i]};
                std::vector<double> marker_v = {velocity[i]};
                plt::scatter(marker_t, marker_v, 100.0, {
                    {"color", "#404040"},
                    {"marker", "s"},
                    {"s", "80"}
                });
            }
        }
    }

    // 暂时移除图例（legend 功能有问题）
    // plt::legend();
}

void TrajectoryVisualizer::drawStartEndMarkers(const std::vector<VehicleState>& states,
                                                const std::string& color) {
    if (states.empty()) {
        return;
    }

    // 起点（绿色圆圈）
    std::vector<double> start_x = {states.front().x};
    std::vector<double> start_y = {states.front().y};
    plt::scatter(start_x, start_y, 100.0, {
        {"color", "green"},
        {"marker", "o"},
        {"zorder", "10"}
    });

    // 终点（红色方块）
    std::vector<double> end_x = {states.back().x};
    std::vector<double> end_y = {states.back().y};
    plt::scatter(end_x, end_y, 100.0, {
        {"color", "red"},
        {"marker", "s"},
        {"zorder", "10"}
    });
}

} // namespace traj_opt