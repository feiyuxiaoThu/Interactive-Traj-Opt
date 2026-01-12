cmake_minimum_required(VERSION 3.10)
project(traj_opt_lib VERSION 1.0.0 LANGUAGES CXX)

# C++标准
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 编译选项
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra")
set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -g -O0")
set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3 -DNDEBUG")

# 查找依赖
find_package(OpenMP REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ompl REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GLOG REQUIRED libglog)

# 包含目录
include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty
    ${EIGEN3_INCLUDE_DIRS}
    ${OMPL_INCLUDE_DIRS}
    ${GLOG_INCLUDE_DIRS}
)

# 第三方库（lbfgs.hpp是模板库，不需要编译）

# 路径搜索源文件
set(PATH_SEARCHING_SOURCES
    src/path_searching/raycast.cpp
    src/path_searching/kino_astar.cpp
)

# 几何工具源文件
set(GEOMETRY_SOURCES
    src/geometry/geoutils.cpp
)

# 核心模块源文件
set(CORE_SOURCES
    src/core/planner.cpp
)

# 优化模块源文件
set(OPTIMIZATION_SOURCES
    src/optimization/traj_optimizer.cpp
)

# 接口源文件
set(INTERFACE_SOURCES
    src/interfaces/grid_map.cpp
)

# 工具源文件
set(UTILS_SOURCES
    src/utils/config_loader.cpp
)

# 创建静态库
add_library(traj_opt STATIC
    ${THIRD_PARTY_SOURCES}
    ${PATH_SEARCHING_SOURCES}
    ${GEOMETRY_SOURCES}
    ${CORE_SOURCES}
    ${OPTIMIZATION_SOURCES}
    ${INTERFACE_SOURCES}
    ${UTILS_SOURCES}
)

# 链接库
target_link_libraries(traj_opt
    Eigen3::Eigen
    ${OMPL_LIBRARIES}
    ${OpenMP_CXX_LIBRARIES}
    ${GLOG_LIBRARIES}
)

# 编译选项
target_compile_options(traj_opt PRIVATE ${OpenMP_CXX_FLAGS})

# 安装
install(TARGETS traj_opt
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
)

install(DIRECTORY include/
    DESTINATION include
)

# 示例程序
add_executable(test_kino_astar examples/test_kino_astar.cpp)
target_link_libraries(test_kino_astar traj_opt)

add_executable(test_config_loader examples/test_config_loader.cpp)
target_link_libraries(test_config_loader traj_opt)

add_executable(test_simple_planning examples/test_simple_planning.cpp)
target_link_libraries(test_simple_planning traj_opt)

add_executable(test_multi_car_planning examples/test_multi_car_planning.cpp)
target_link_libraries(test_multi_car_planning traj_opt)

add_executable(test_kino_simple examples/test_kino_simple.cpp)
target_link_libraries(test_kino_simple traj_opt)

# 打印信息
message(STATUS "C++ Standard: ${CMAKE_CXX_STANDARD}")
message(STATUS "Eigen3 Include: ${EIGEN3_INCLUDE_DIRS}")
message(STATUS "OMPL Include: ${OMPL_INCLUDE_DIRS}")
message(STATUS "OMPL Libraries: ${OMPL_LIBRARIES}")
message(STATUS "OpenMP Found: ${OpenMP_FOUND}")