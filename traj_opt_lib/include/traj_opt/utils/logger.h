#ifndef TRAJ_OPT_LOGGER_H
#define TRAJ_OPT_LOGGER_H

#include <glog/logging.h>
#include <string>

namespace traj_opt {

/**
 * @brief 日志系统初始化
 * @param program_name 程序名称
 * @param log_dir 日志目录（可选，默认为当前目录下的logs）
 */
inline void initLogger(const std::string& program_name, const std::string& log_dir = "") {
    google::InitGoogleLogging(program_name.c_str());

    if (!log_dir.empty()) {
        google::SetLogDestination(google::INFO, (log_dir + "/INFO_").c_str());
        google::SetLogDestination(google::WARNING, (log_dir + "/WARNING_").c_str());
        google::SetLogDestination(google::ERROR, (log_dir + "/ERROR_").c_str());
        google::SetLogDestination(google::FATAL, (log_dir + "/FATAL_").c_str());
    }

    // 设置日志级别
    google::SetStderrLogging(google::INFO);

    // 设置日志输出到标准错误
    FLAGS_colorlogtostderr = true;

    // 设置日志格式
    FLAGS_log_prefix = true;

    // 设置日志缓冲区大小
    FLAGS_logbuflevel = google::INFO;

    // 设置日志文件最大大小
    FLAGS_max_log_size = 10;  // 10MB

    // 设置是否在磁盘上保留日志文件
    FLAGS_logtostderr = false;  // 不只输出到标准错误
}

/**
 * @brief 关闭日志系统
 */
inline void shutdownLogger() {
    google::ShutdownGoogleLogging();
}

} // namespace traj_opt

// 便捷宏定义 - 使用 TRAJ_ 前缀避免与 OMPL 冲突
#define TRAJ_LOG_INFO LOG(INFO)
#define TRAJ_LOG_WARNING LOG(WARNING)
#define TRAJ_LOG_ERROR LOG(ERROR)
#define TRAJ_LOG_FATAL LOG(FATAL)

// 条件日志
#define TRAJ_LOG_IF_INFO(condition) LOG_IF(INFO, condition)
#define TRAJ_LOG_IF_WARNING(condition) LOG_IF(WARNING, condition)
#define TRAJ_LOG_IF_ERROR(condition) LOG_IF(ERROR, condition)

// 每N次日志
#define TRAJ_LOG_EVERY_N_INFO(n) LOG_EVERY_N(INFO, n)
#define TRAJ_LOG_EVERY_N_WARNING(n) LOG_EVERY_N(WARNING, n)
#define TRAJ_LOG_EVERY_N_ERROR(n) LOG_EVERY_N(ERROR, n)

#endif // TRAJ_OPT_LOGGER_H