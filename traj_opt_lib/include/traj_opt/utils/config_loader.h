#ifndef TRAJ_OPT_CONFIG_LOADER_H
#define TRAJ_OPT_CONFIG_LOADER_H

#include "traj_opt/interfaces/planner_interface.h"
#include <string>
#include <fstream>
#include <sstream>
#include <map>

// 简单的JSON解析器（不依赖外部库）
namespace traj_opt {
namespace utils {

class ConfigLoader {
public:
    // 从JSON文件加载配置
    static bool loadFromJson(const std::string& filename,
                            VehicleParams& params,
                            PlanningConfig& config);

    // 从JSON字符串加载配置
    static bool loadFromJsonString(const std::string& json_str,
                                   VehicleParams& params,
                                   PlanningConfig& config);

    // 获取JSON值
    static std::string getJsonValue(const std::string& json_str, const std::string& key);

private:
    // 简单的JSON解析辅助函数
    static std::string extractValue(const std::string& json_str, const std::string& key);
    static double parseDouble(const std::string& str);
    static int parseInt(const std::string& str);
};

} // namespace utils
} // namespace traj_opt

#endif // TRAJ_OPT_CONFIG_LOADER_H