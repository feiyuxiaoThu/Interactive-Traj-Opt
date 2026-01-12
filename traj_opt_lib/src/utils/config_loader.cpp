#include "traj_opt/utils/logger.h"
#include "traj_opt/utils/config_loader.h"
#include <iostream>
#include <algorithm>

namespace traj_opt {
namespace utils {

bool ConfigLoader::loadFromJson(const std::string& filename,
                                VehicleParams& params,
                                PlanningConfig& config) {
    // 读取文件
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Failed to open config file: " << filename << std::endl;
        return false;
    }

    std::stringstream buffer;
    buffer << file.rdbuf();
    std::string json_str = buffer.str();

    return loadFromJsonString(json_str, params, config);
}

bool ConfigLoader::loadFromJsonString(const std::string& json_str,
                                       VehicleParams& params,
                                       PlanningConfig& config) {
    // 加载车辆参数
    try {
        params.length = parseDouble(extractValue(json_str, "length"));
        params.width = parseDouble(extractValue(json_str, "width"));
        params.wheelbase = parseDouble(extractValue(json_str, "wheelbase"));
        params.max_velocity = parseDouble(extractValue(json_str, "max_velocity"));
        params.max_acceleration = parseDouble(extractValue(json_str, "max_acceleration"));
        params.max_curvature = parseDouble(extractValue(json_str, "max_curvature"));
        params.d_cr = parseDouble(extractValue(json_str, "d_cr"));
    } catch (...) {
        std::cerr << "Failed to parse vehicle parameters" << std::endl;
        return false;
    }

    // 加载规划参数
    try {
        config.time_budget = parseDouble(extractValue(json_str, "time_budget"));
        config.traj_piece_duration = parseDouble(extractValue(json_str, "traj_piece_duration"));
        config.traj_resolution = parseInt(extractValue(json_str, "traj_resolution"));
    } catch (...) {
        std::cerr << "Failed to parse planning parameters" << std::endl;
        return false;
    }

    // 加载搜索参数
    try {
        config.search_horizon = parseDouble(extractValue(json_str, "horizon"));
        config.yaw_resolution = parseDouble(extractValue(json_str, "yaw_resolution"));
        config.lambda_heuristic = parseDouble(extractValue(json_str, "lambda_heuristic"));
        config.max_search_time = parseDouble(extractValue(json_str, "max_search_time"));
    } catch (...) {
        std::cerr << "Failed to parse search parameters" << std::endl;
        return false;
    }

    // 加载优化参数
    try {
        config.weight_smoothness = parseDouble(extractValue(json_str, "wei_feas"));
        config.weight_feasibility = parseDouble(extractValue(json_str, "wei_sqrvar"));
        config.weight_time = parseDouble(extractValue(json_str, "wei_time"));
        config.dynamic_clearance = parseDouble(extractValue(json_str, "dyn_obs_clearance"));
        config.weight_surround_stage1 = parseDouble(extractValue(json_str, "wei_surround_stage1"));
        config.weight_topology_stage1 = parseDouble(extractValue(json_str, "wei_topo_stage1"));
        config.weight_surround_stage2 = parseDouble(extractValue(json_str, "wei_surround_stage2"));
        config.weight_topology_stage2 = parseDouble(extractValue(json_str, "wei_topo_stage2"));
    } catch (...) {
        std::cerr << "Failed to parse optimization parameters" << std::endl;
        return false;
    }

    return true;
}

std::string ConfigLoader::getJsonValue(const std::string& json_str, const std::string& key) {
    return extractValue(json_str, key);
}

std::string ConfigLoader::extractValue(const std::string& json_str, const std::string& key) {
    // 查找 "key": value 的模式
    std::string search_key = "\"" + key + "\"";
    size_t key_pos = json_str.find(search_key);
    if (key_pos == std::string::npos) {
        return "";
    }

    // 找到冒号
    size_t colon_pos = json_str.find(":", key_pos);
    if (colon_pos == std::string::npos) {
        return "";
    }

    // 跳过冒号和空格
    size_t value_start = colon_pos + 1;
    while (value_start < json_str.size() && (json_str[value_start] == ' ' || json_str[value_start] == '\t')) {
        value_start++;
    }

    // 找到值的结束位置
    size_t value_end = value_start;
    if (json_str[value_start] == '"') {
        // 字符串值
        value_end = json_str.find("\"", value_start + 1);
        if (value_end != std::string::npos) {
            return json_str.substr(value_start + 1, value_end - value_start - 1);
        }
    } else {
        // 数值
        while (value_end < json_str.size() &&
               json_str[value_end] != ',' &&
               json_str[value_end] != '}' &&
               json_str[value_end] != '\n') {
            value_end++;
        }
        return json_str.substr(value_start, value_end - value_start);
    }

    return "";
}

double ConfigLoader::parseDouble(const std::string& str) {
    // 去除空白字符
    std::string trimmed = str;
    trimmed.erase(std::remove_if(trimmed.begin(), trimmed.end(), ::isspace), trimmed.end());
    return std::stod(trimmed);
}

int ConfigLoader::parseInt(const std::string& str) {
    // 去除空白字符
    std::string trimmed = str;
    trimmed.erase(std::remove_if(trimmed.begin(), trimmed.end(), ::isspace), trimmed.end());
    return std::stoi(trimmed);
}

} // namespace utils
} // namespace traj_opt