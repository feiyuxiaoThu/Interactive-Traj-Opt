# Trajectory Optimization Library (traj_opt_lib)

## 项目概述

这是一个从Interactive-Traj-Opt项目中提取的独立C++轨迹优化库，完全移除了ROS依赖。

## 当前状态

### ✅ 已完成（最新更新：2026-01-09）

1. **项目结构**
   - 创建了完整的项目目录结构
   - 包含核心接口、几何工具、路径搜索等模块

2. **核心接口**
   - `planner_interface.h`: 规划器接口和核心数据结构
   - `map_interface.h`: 地图接口
   - `visualization_interface.h`: 可视化接口

3. **几何工具模块**
   - `geoutils.h`: 几何工具函数
   - `quickhull.h`: 凸包算法
   - `root_finder.h`: 根求解器
   - `sdlp.h`: 半定规划

4. **路径搜索模块**
   - `raycast.h/cpp`: 射线检测（已实现）
   - `kino_astar.h/cpp`: Kino A*路径搜索（已实现）

5. **地图实现**
   - `GridMap`: 栅格地图实现，支持从点云构建

6. **配置系统**
   - `default_config.json`: JSON格式配置
   - `default_config.yaml`: YAML格式配置
   - `ConfigLoader`: 配置文件加载器（已实现）

7. **构建系统**
   - `CMakeLists.txt`: 完整的CMake构建配置
   - 库文件编译成功：`libtraj_opt.a`

8. **测试程序**
   - `test_kino_astar`: Kino A*路径搜索测试
   - `test_config_loader`: 配置加载测试（通过）

9. **依赖**
   - Eigen3: 矩阵运算
   - OMPL: 路径搜索
   - OpenMP: 并行计算
   - lbfgs: 优化器（模板库）
   - boost: 系统库（已安装）

1. **项目结构**
   - 创建了完整的项目目录结构
   - 包含核心接口、几何工具、路径搜索等模块

2. **核心接口**
   - `planner_interface.h`: 规划器接口和核心数据结构
   - `map_interface.h`: 地图接口
   - `visualization_interface.h`: 可视化接口

3. **几何工具模块**
   - `geoutils.h`: 几何工具函数
   - `quickhull.h`: 凸包算法
   - `root_finder.h`: 根求解器
   - `sdlp.h`: 半定规划

4. **路径搜索模块**
   - `raycast.h/cpp`: 射线检测（已实现）
   - `kino_astar.h`: Kino A*路径搜索（框架已创建）

5. **地图实现**
   - `GridMap`: 栅格地图实现，支持从点云构建

6. **配置系统**
   - `default_config.json`: JSON格式配置
   - `default_config.yaml`: YAML格式配置

7. **构建系统**
   - `CMakeLists.txt`: 完整的CMake构建配置
   - 库文件编译成功：`libtraj_opt.a`

8. **依赖**
   - Eigen3: 矩阵运算
   - OMPL: 路径搜索
   - OpenMP: 并行计算
   - lbfgs: 优化器（模板库）

### ⚠️ 待完成

1. **轨迹优化器**
   - 提取并重构`traj_optimizer.cpp`
   - 移除ROS通信和消息依赖
   - 实现两阶段优化算法

2. **主规划器**
   - 实现完整的`Planner`类
   - 集成路径搜索和轨迹优化

3. **Kino A*优化**
   - 优化搜索效率（减少节点池耗尽问题）
   - 改进启发式函数
   - 添加更精细的运动学模型

4. **日志系统**
   - 实现简单的日志系统（或集成glog）

5. **测试**
   - 单元测试
   - 集成测试

6. **示例程序**
   - 完善使用示例
   - 添加更多测试场景

## 编译说明

### 依赖安装

```bash
# Ubuntu/Debian
sudo apt-get install libeigen3-dev libompl-dev libboost-system-dev

# OpenMP通常已包含在GCC中
```

### 编译步骤

```bash
cd traj_opt_lib
mkdir build && cd build
cmake ..
make -j4
```

编译成功后会生成：
- 静态库：`libtraj_opt.a`
- 测试程序：`test_kino_astar`, `test_config_loader`

### 运行测试

```bash
cd traj_opt_lib/build

# 运行Kino A*测试
./test_kino_astar

# 运行配置加载测试
./test_config_loader
```

## 项目结构

```
traj_opt_lib/
├── include/traj_opt/           # 头文件
│   ├── core/                   # 核心数据结构（待实现）
│   ├── path_searching/         # 路径搜索算法
│   │   ├── kino_astar.h       # Kino A*算法
│   │   └── raycast.h          # 射线检测
│   ├── optimization/           # 轨迹优化（待实现）
│   ├── geometry/               # 几何工具
│   │   ├── geoutils.h         # 几何工具函数
│   │   ├── quickhull.h        # 凸包算法
│   │   ├── root_finder.h      # 根求解器
│   │   └── sdlp.h             # 线性规划
│   ├── interfaces/             # 接口定义
│   │   ├── planner_interface.h    # 规划器接口
│   │   ├── map_interface.h        # 地图接口
│   │   └── visualization_interface.h # 可视化接口
│   └── utils/                  # 工具类
│       └── config_loader.h    # 配置加载器
├── src/                        # 源文件
│   ├── path_searching/         # 路径搜索实现
│   ├── geometry/               # 几何工具实现
│   ├── interfaces/             # 接口实现
│   │   └── grid_map.cpp       # 栅格地图实现
│   └── utils/                  # 工具类实现
│       └── config_loader.cpp  # 配置加载器实现
├── thirdparty/                 # 第三方库
│   ├── lbfgs/                  # L-BFGS优化器
│   └── odeint-v2/              # ODE求解器
├── config/                     # 配置文件
│   ├── default_config.json
│   └── default_config.yaml
├── examples/                   # 示例程序
│   ├── test_kino_astar.cpp    # Kino A*测试
│   └── test_config_loader.cpp # 配置加载测试
├── tests/                      # 测试（待完善）
│   ├── unit/
│   └── integration/
├── build/                      # 构建目录
│   └── libtraj_opt.a          # 编译生成的静态库
├── CMakeLists.txt
└── README.md
```

## 技术特性

- ✅ **无ROS依赖**：完全独立的C++库
- ✅ **现代C++**：使用C++14标准
- ✅ **模块化设计**：清晰的接口和模块划分
- ✅ **配置灵活**：支持JSON/YAML配置文件
- ✅ **高性能**：使用Eigen、OpenMP优化
- ✅ **易于集成**：清晰的API接口

## 当前状态

### 已完成
- [x] 项目结构搭建
- [x] 核心接口定义
- [x] 几何工具模块
- [x] 路径搜索模块（Kino A*基础实现）
- [x] 地图接口实现
- [x] 配置加载系统
- [x] 构建系统
- [x] 示例程序

### 进行中
- [ ] Kino A*算法优化
- [ ] 轨迹优化器实现
- [ ] 主规划器实现
- [ ] 单元测试
- [ ] 集成测试

### 计划中
- [ ] 可视化接口实现
- [ ] 多车协同规划
- [ ] 动态障碍物处理
- [ ] 性能优化

```
traj_opt_lib/
├── include/traj_opt/
│   ├── interfaces/          # API接口
│   │   ├── planner_interface.h
│   │   ├── map_interface.h
│   │   └── visualization_interface.h
│   ├── geometry/            # 几何工具
│   │   ├── geoutils.h
│   │   ├── quickhull.h
│   │   ├── root_finder.h
│   │   └── sdlp.h
│   └── path_searching/      # 路径搜索
│       ├── kino_astar.h
│       └── raycast.h
├── src/
│   ├── interfaces/
│   │   └── grid_map.cpp
│   └── path_searching/
│       └── raycast.cpp
├── thirdparty/
│   ├── lbfgs/
│   │   └── lbfgs.hpp
│   └── odeint-v2/
├── config/
│   ├── default_config.json
│   └── default_config.yaml
├── examples/
│   └── simple_example.cpp
├── CMakeLists.txt
└── README.md
```

## API使用示例

### 1. 配置加载

```cpp
#include "traj_opt/interfaces/planner_interface.h"
#include "traj_opt/utils/config_loader.h"

using namespace traj_opt;

VehicleParams params;
PlanningConfig config;

// 从JSON文件加载配置
utils::ConfigLoader::loadFromJson("config/default_config.json", params, config);

// 使用配置...
```

### 2. 基本数据结构

```cpp
#include "traj_opt/interfaces/planner_interface.h"

// 车辆状态
traj_opt::VehicleState state;
state.x = 0.0;
state.y = 0.0;
state.yaw = 0.0;
state.v = 5.0;

// 车辆参数
traj_opt::VehicleParams params;
params.length = 4.8;
params.width = 2.1;
params.max_velocity = 6.0;

// 障碍物
traj_opt::Obstacle obs;
obs.type = traj_opt::Obstacle::STATIC;
obs.x = 10.0;
obs.y = 5.0;
obs.width = 2.0;
obs.length = 4.0;
```

### 地图使用

```cpp
#include "traj_opt/interfaces/map_interface.h"

// 创建栅格地图
auto map = std::make_shared<traj_opt::GridMap>();

// 从点云构建
std::vector<Eigen::Vector3d> points;
// ... 填充点云数据 ...
map->buildFromPointCloud(points, 0.1,
                         Eigen::Vector3d(0, 0, 0),
                         Eigen::Vector3d(10, 10, 5));

// 碰撞检测
bool occupied = map->isOccupied(Eigen::Vector2d(5.0, 5.0));
bool collision_free = map->isLineCollisionFree(
    Eigen::Vector2d(0, 0), Eigen::Vector2d(9, 9));
```

### 4. Kino A*路径搜索

```cpp
#include "traj_opt/path_searching/kino_astar.h"

using namespace traj_opt;
using namespace traj_opt::path_searching;

// 创建Kino A*搜索器
KinoAstar astar;

// 初始化
PlanningConfig config;
VehicleParams params;
astar.init(config, params);

// 设置地图
astar.setMap(map);

// 设置起点和终点
VehicleState start_state;
start_state.x = 0.0;
start_state.y = 0.0;
start_state.yaw = 0.0;

VehicleState goal_state;
goal_state.x = 10.0;
goal_state.y = 10.0;
goal_state.yaw = 0.0;

// 执行搜索
int status = astar.search(start_state, goal_state);

if (status == REACH_END) {
    // 获取路径
    auto path = astar.getPath();
    // 使用路径...
}
```

```cpp
#include "traj_opt/interfaces/map_interface.h"

// 创建栅格地图
auto map = std::make_shared<traj_opt::GridMap>();

// 从点云构建
std::vector<Eigen::Vector3d> points;
// ... 填充点云数据 ...
map->buildFromPointCloud(points, 0.1,
                         Eigen::Vector3d(0, 0, 0),
                         Eigen::Vector3d(10, 10, 5));

// 碰撞检测
bool occupied = map->isOccupied(Eigen::Vector2d(5.0, 5.0));
bool collision_free = map->isLineCollisionFree(
    Eigen::Vector2d(0, 0), Eigen::Vector2d(9, 9));
```

## 下一步计划

1. **优化Kino A*算法**
   - 优化搜索策略，提高效率
   - 改进启发式函数
   - 减少节点消耗

2. **实现轨迹优化器**
   - 提取`traj_optimizer.cpp`的核心算法
   - 移除ROS通信代码
   - 保留两阶段优化逻辑

3. **实现主规划器**
   - 创建完整的`Planner`类
   - 集成Kino A*和轨迹优化
   - 提供统一的规划接口

4. **编写测试**
   - 单元测试
   - 集成测试
   - 性能测试

5. **完善文档**
   - API文档
   - 使用指南
   - 示例代码

## 注意事项

- 当前版本是基础框架，核心算法（Kino A*、MINCO优化）需要进一步实现
- 原ROS项目位于`src/`目录，保持不变，作为参考
- 建议先实现GridMap和Raycast，然后逐步实现Kino A*和轨迹优化器

## 参考文档

- 详细重构计划：`/workspace/ros/Interactive-Traj-Opt/refactoring_plan_detailed.md`
- ROS适配器方案：`/workspace/ros/Interactive-Traj-Opt/removeros_gemini.md`
- 原始ROS项目：`src/Minco/traj_planner/`

## 联系方式

如有问题，请参考详细的重构计划文档。