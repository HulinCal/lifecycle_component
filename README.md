# lifecycle_component

> 极简 ROS2 生命周期组件实操项目 —— 模拟图像、模拟 IMU 与图像取反的生命周期组件

本项目演示如何在 ROS2 中使用 **生命周期节点（Lifecycle Node）** 与 **组件化（Component）** 机制，将多个轻量组件（发布者 + 订阅者）装入同一个组件容器（Component Container），通过统一 launch 文件自动完成 `configure → activate` 的全流程，体验单进程内组件的高效通信。

---

## 一、项目目的

### 1.1 解决的问题

在标准 ROS2 节点开发中，节点一启动就立即开始发布/订阅数据，存在以下痛点：

- **启动顺序难以控制**：传感器节点未就绪时，下游处理节点已经开始消费空数据。
- **错误恢复困难**：硬件异常时无法在不重启进程的情况下暂停数据流。
- **资源浪费**：每个节点独占一个进程，进程间通信开销大。

### 1.2 引入的核心机制

| 机制 | 作用 | 带来的收益 |
|------|------|-----------|
| **生命周期节点** | 节点带状态机，只有进入 `active` 状态才真正发布数据 | 启动可控、错误可恢复、资源按需分配 |
| **组件化** | 节点编译为可动态加载的共享库 | 多节点共享进程、进程内零拷贝通信 |

### 1.3 学习目标

通过本项目，你将掌握：

1. 如何编写一个 `rclcpp_lifecycle::LifecycleNode` 子类，实现 `on_configure / on_activate / on_deactivate / on_cleanup / on_error` 等回调。
2. 如何通过 `RCLCPP_COMPONENTS_REGISTER_NODE` 宏将节点注册为可动态加载的组件。
3. 如何用 `ComposableNodeContainer` 将多个组件装入同一进程。
4. 如何在 launch 文件中通过生命周期服务接口自动驱动组件从 `unconfigured` 推进到 `active`。
5. 如何编写生命周期订阅者组件，在 `active` 状态下处理数据、`inactive` 状态下暂停处理。
6. 如何在同一进程内实现发布者 → 订阅者 → 发布者的数据流水线，体验进程内零拷贝通信。
7. 如何通过 `on_error` 回调与生命周期服务实现异常自动恢复（`deactivate → activate`）。
8. 如何通过参数订阅机制（`add_on_set_parameters_callback`）实现运行时动态调整发布周期。
9. 如何使用 `nav2_lifecycle_manager` 统一管理多个生命周期节点的状态迁移，实现运行时 pause/resume/reset。

---

## 二、功能概览

本项目实现三个轻量生命周期组件，构成 **发布者 → 处理者 → 发布者** 的数据流水线：

### 2.1 模拟图像发布组件（LifecycleImagePublisher）

- 话题：`/lifecycle_image_publisher/image`
- 消息类型：`sensor_msgs/msg/Image`（mono8 灰度图）
- 默认参数：320×240 分辨率，5Hz 发布（200ms 周期）
- 数据特点：每帧像素值按 `(row + col + frame_id) % 256` 形成滚动渐变，便于观察帧序号变化。
- **异常恢复**：通过参数 `simulate_error_after_frames` 设定帧数阈值，发布指定帧数后模拟发布失败，自动执行 `deactivate → 等待 2 秒 → activate` 恢复。
- **参数动态调整**：运行时通过 `ros2 param set` 修改 `image_publish_rate_ms`，定时器周期立即生效。

### 2.2 模拟 IMU 发布组件（LifecycleImuPublisher）

- 话题：`/lifecycle_imu_publisher/imu`
- 消息类型：`sensor_msgs/msg/Imu`
- 默认参数：20Hz 发布（50ms 周期）
- 数据特点：角速度按正弦变化、线加速度按余弦变化，模拟绕三轴的旋转与重力叠加。
- **异常恢复**：通过参数 `simulate_error_after_samples` 设定样本数阈值，发布指定样本数后模拟发布失败，自动执行 `deactivate → 等待 2 秒 → activate` 恢复。
- **参数动态调整**：运行时通过 `ros2 param set` 修改 `imu_publish_rate_ms`，定时器周期立即生效。

### 2.3 图像取反组件（LifecycleImageInverter）

- 输入话题：`/lifecycle_image_publisher/image`（订阅）
- 输出话题：`/lifecycle_image_inverter/image_inverted`（发布）
- 消息类型：`sensor_msgs/msg/Image`（mono8 灰度图）
- 处理逻辑：对每个像素取反 `new_pixel = 255 - old_pixel`
- 生命周期行为：
  - `on_configure`：创建订阅者与发布者，但暂不处理数据（`is_active_ = false`）
  - `on_activate`：激活发布者，打开处理开关（`is_active_ = true`）
  - `on_deactivate`：反激活发布者，关闭处理开关（`is_active_ = false`）
- 数据流：
  ```
  LifecycleImagePublisher --image--> LifecycleImageInverter --image_inverted--> 下游节点
  ```
- 由于本组件与图像发布组件运行在同一组件容器中，订阅与发布通过进程内通信（intra-process）完成，效率极高。

### 2.4 统一 launch 文件

- 将三个组件装入同一个 `component_container` 进程。
- 通过 `TimerAction` + `ros2 lifecycle set` 命令按时序自动触发：
  - `t=2.0s`：configure 图像组件
  - `t=2.5s`：configure IMU 组件
  - `t=3.0s`：configure 图像取反组件
  - `t=4.0s`：activate 图像组件
  - `t=4.5s`：activate IMU 组件
  - `t=5.0s`：activate 图像取反组件
- 时序约束：图像取反组件的 configure 需在图像发布组件 configure 之后（订阅话题需存在），activate 需在图像发布组件 activate 之后（才有数据可处理）。

---

## 三、生命周期状态机说明

ROS2 生命周期节点的状态机如下：

```
                 ┌──────────────────┐
                 │   unconfigured   │  ← 节点构造后的初始状态
                 └────────┬─────────┘
                          │ configure (1)
                          ▼
                 ┌──────────────────┐
        ┌────────│     inactive     │────────┐
        │        └────────┬─────────┘        │
        │ cleanup (5)      │ activate (3)     │ deactivate (4)
        │                  ▼                  │
        │           ┌──────────────────┐      │
        │           │      active      │      │
        │           └──────────────────┘      │
        │                                      │
        └──────────────────────────────────────┘
                          │ shutdown (6)
                          ▼
                 ┌──────────────────┐
                 │     finalized    │
                 └──────────────────┘
```

本项目中各回调的职责：

| 回调 | 功能 | 资源变化 |
|------|------|---------|
| `on_configure` | 创建发布者、服务客户端 | 话题就绪，但不发数据 |
| `on_activate` | 启动定时器，激活发布者 | 开始周期性发布 |
| `on_deactivate` | 停止定时器，反激活发布者 | 暂停发布，话题保留 |
| `on_cleanup` | 销毁发布者、定时器、服务客户端 | 回到未配置状态 |
| `on_shutdown` | 关闭清理 | 节点退出 |
| `on_error` | 生命周期迁移失败时清理资源 | 回到未配置状态（可重新配置） |

---

## 四、项目结构

```
lifecycle_component/
├── package.xml                                       # 包配置与依赖声明
├── CMakeLists.txt                                    # 构建配置，注册三个组件
├── README.md                                         # 本文档
├── include/lifecycle_component/
│   ├── lifecycle_image_publisher.hpp                 # 模拟图像组件头文件
│   ├── lifecycle_imu_publisher.hpp                   # 模拟IMU组件头文件
│   └── lifecycle_image_inverter.hpp                  # 图像取反组件头文件
├── src/
│   ├── lifecycle_image_publisher.cpp                 # 图像组件实现
│   ├── lifecycle_imu_publisher.cpp                   # IMU组件实现
│   └── lifecycle_image_inverter.cpp                  # 图像取反组件实现
└── launch/
    └── lifecycle_components.launch.py                # 统一 launch 文件
```

---

## 五、实现过程

### 5.1 第一步：创建包结构与配置文件

#### package.xml

声明核心依赖：

- `rclcpp`：ROS2 C++ 客户端核心库
- `rclcpp_lifecycle`：生命周期节点支持
- `rclcpp_components`：组件化支持（可被容器动态加载）
- `std_msgs` / `sensor_msgs`：消息类型
- `lifecycle_msgs`：生命周期状态与迁移消息（异常恢复中调用 `change_state` 服务）

#### CMakeLists.txt

关键点：

```cmake
# 编译为共享库
add_library(lifecycle_image_publisher SHARED src/lifecycle_image_publisher.cpp)

# 注册为可被组件容器加载的组件
rclcpp_components_register_nodes(lifecycle_image_publisher
  "lifecycle_component::LifecycleImagePublisher"
)
```

### 5.2 第二步：实现模拟图像生命周期组件

#### 头文件设计（`lifecycle_image_publisher.hpp`）

继承 `rclcpp_lifecycle::LifecycleNode`，声明：

- 5 个生命周期回调函数
- 生命周期发布者：`rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Image>::SharedPtr`
- 定时器：`rclcpp::TimerBase::SharedPtr`
- 参数成员：发布周期、图像宽高、帧计数

**关键点**：构造函数必须接受 `const rclcpp::NodeOptions &` 参数，这是组件加载器（NodeFactory）要求的接口形式：

```cpp
explicit LifecycleImagePublisher(const rclcpp::NodeOptions & options);
```

#### 实现文件（`lifecycle_image_publisher.cpp`）

各回调的核心逻辑：

```cpp
// on_configure: 创建发布者（话题就绪但不发数据）
pub_ = this->create_publisher<sensor_msgs::msg::Image>("~/image", 10);

// on_activate: 启动定时器，激活发布者
timer_ = this->create_wall_timer(publish_rate_ms_,
    std::bind(&LifecycleImagePublisher::on_timer, this));
pub_->on_activate();  // 关键：将发布者切换为 active 状态

// on_deactivate: 停止定时器，反激活发布者
timer_->cancel();
pub_->on_deactivate();

// on_cleanup: 销毁所有资源
timer_.reset();
pub_.reset();
```

定时器回调中构造一帧渐变灰度图并发布：

```cpp
image_msg.data[row * image_msg.step + col] =
    static_cast<uint8_t>((row + col + frame_id_) % 256);
```

#### 组件注册宏

文件末尾通过宏将节点注册为组件：

```cpp
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(lifecycle_component::LifecycleImagePublisher)
```

### 5.3 第三步：实现模拟 IMU 生命周期组件

与图像组件结构相同，区别在于：

- 消息类型：`sensor_msgs/msg/Imu`
- 数据生成：角速度按 `sin(sim_time_)` 变化，线加速度按 `cos(sim_time_)` 变化
- 周期更快（50ms / 20Hz）

```cpp
imu_msg.angular_velocity.x = 1.0 * std::sin(sim_time_);
imu_msg.angular_velocity.y = 1.0 * std::sin(2.0 * sim_time_);
imu_msg.linear_acceleration.z = 9.81;  // 模拟重力
```

### 5.4 第四步：实现图像取反生命周期组件

与发布者组件不同，本组件同时包含**订阅者**与**发布者**，演示生命周期订阅者组件的处理开关控制。

#### 头文件设计（`lifecycle_image_inverter.hpp`）

声明：
- 普通订阅者：`rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr`
- 生命周期发布者：`rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Image>::SharedPtr`
- 处理开关：`bool is_active_`（仅 active 状态下为 true）

#### 实现文件（`lifecycle_image_inverter.cpp`）

关键设计：订阅者在 `on_configure` 时创建，但通过 `is_active_` 标志控制是否处理数据：

```cpp
// on_configure: 创建订阅者与发布者，处理开关关闭
sub_ = this->create_subscription<sensor_msgs::msg::Image>(
    input_topic, 10, std::bind(&LifecycleImageInverter::on_image_received, this, _1));
pub_ = this->create_publisher<sensor_msgs::msg::Image>("~/image_inverted", 10);
is_active_ = false;

// on_activate: 激活发布者，打开处理开关
pub_->on_activate();
is_active_ = true;

// on_deactivate: 关闭处理开关，反激活发布者
is_active_ = false;
pub_->on_deactivate();
```

订阅回调中通过 `is_active_` 控制处理，并对每个像素取反：

```cpp
void on_image_received(const sensor_msgs::msg::Image::ConstSharedPtr msg) {
  if (!is_active_) return;  // 非活跃状态下不处理

  sensor_msgs::msg::Image inverted;
  // ... 拷贝 header、尺寸、编码 ...
  for (size_t i = 0; i < msg->data.size(); ++i) {
    inverted.data[i] = static_cast<uint8_t>(255 - msg->data[i]);  // 像素取反
  }
  pub_->publish(inverted);
}
```

### 5.5 第五步：编写统一 launch 文件

#### 容器创建

使用 `ComposableNodeContainer` 将三个组件一次性加载到同一进程：

```python
container = ComposableNodeContainer(
    name='lifecycle_container',
    namespace='',
    package='rclcpp_components',
    executable='component_container',
    composable_node_descriptions=[
        ComposableNode(
            package='lifecycle_component',
            plugin='lifecycle_component::LifecycleImagePublisher',
            name='lifecycle_image_publisher',
            parameters=[{'image_publish_rate_ms': 200, ...}],
        ),
        ComposableNode(
            package='lifecycle_component',
            plugin='lifecycle_component::LifecycleImuPublisher',
            name='lifecycle_imu_publisher',
            parameters=[{'imu_publish_rate_ms': 50}],
        ),
        ComposableNode(
            package='lifecycle_component',
            plugin='lifecycle_component::LifecycleImageInverter',
            name='lifecycle_image_inverter',
            parameters=[{'input_topic': '/lifecycle_image_publisher/image'}],
        ),
    ],
    output='screen',
)
```

#### 状态迁移驱动

**踩坑说明**：ROS2 Jazzy 中，`ChangeState` 事件与 `OnStateTransition` 处理器无法直接匹配到容器内的可组合生命周期节点（它们不是独立的 `LifecycleNode` action）。因此本项目采用更可靠的方式 —— 通过 `ExecuteProcess` 调用 `ros2 lifecycle set` 命令，借助 ROS2 生命周期服务接口触发状态迁移：

```python
def lifecycle_set(node_name, transition):
    return ExecuteProcess(
        cmd=['ros2', 'lifecycle', 'set', node_name, transition],
        output='screen',
    )

# 时序触发
TimerAction(period=2.0, actions=[
    lifecycle_set('/lifecycle_image_publisher', 'configure'),    # 图像发布者
])
TimerAction(period=3.0, actions=[
    lifecycle_set('/lifecycle_image_inverter', 'configure'),     # 图像取反（订阅话题需存在）
])
TimerAction(period=4.0, actions=[
    lifecycle_set('/lifecycle_image_publisher', 'activate'),     # 图像发布者开始发数据
])
TimerAction(period=5.0, actions=[
    lifecycle_set('/lifecycle_image_inverter', 'activate'),      # 图像取反开始处理（需有数据可处理）
])
```

---

## 六、使用方法

### 6.1 环境要求

- ROS2 Jazzy（或 Humble / Iron 等较新版本）
- 操作系统：Ubuntu 22.04 / 24.04

### 6.2 构建

> ⚠️ 注意：若系统装有 conda，构建时需指定系统 Python 以避免 `catkin_pkg` 模块缺失问题。

```bash
cd /your_workspace
source /opt/ros/jazzy/setup.bash
PATH="/usr/bin:/usr/local/bin:/bin:$PATH" 
colcon build \
    --packages-select lifecycle_component \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

### 6.3 启动

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch lifecycle_component lifecycle_components.launch.py
```

启动后预期输出（关键日志）：

```
[launch] 容器已启动，2 秒后开始配置生命周期组件...
[lifecycle_image_publisher] LifecycleImagePublisher 构造完成（unconfigured 状态），等待配置...
[lifecycle_imu_publisher]   LifecycleImuPublisher 构造完成（unconfigured 状态），等待配置...
[lifecycle_image_inverter]  LifecycleImageInverter 构造完成（unconfigured 状态），等待配置...
[launch] 配置 lifecycle_image_publisher (configure)...
[lifecycle_image_publisher] on_configure: 已创建发布者话题 [/lifecycle_image_publisher/image]...
[launch] 配置 lifecycle_imu_publisher (configure)...
[lifecycle_imu_publisher]   on_configure: 已创建发布者话题 [/lifecycle_imu_publisher/imu]...
[launch] 配置 lifecycle_image_inverter (configure)...
[lifecycle_image_inverter]  on_configure: 订阅话题 [/lifecycle_image_publisher/image]，发布话题 [/lifecycle_image_inverter/image_inverted]
[launch] 激活 lifecycle_image_publisher (activate)...
[lifecycle_image_publisher] on_activate: 定时器已启动，开始周期性发布模拟图像（active 状态）
[lifecycle_image_publisher] 发布图像帧 #0 (320x240, mono8)
[launch] 激活 lifecycle_imu_publisher (activate)...
[lifecycle_imu_publisher]   on_activate: 定时器已启动，开始发布模拟 IMU 数据（active 状态）
[launch] 激活 lifecycle_image_inverter (activate)...
[lifecycle_image_inverter]  on_activate: 已激活，开始接收图像并取反发布（active 状态）
[lifecycle_image_inverter]  已取反并发布 10 帧图像 (输入帧 #...)
[launch] 所有生命周期组件已激活，开始正常发布数据 ✅
```

### 6.4 验证

在另一个终端检查节点状态与话题：

```bash
source /opt/ros/jazzy/setup.bash

# 查看所有节点
ros2 node list
# 输出：
# /lifecycle_container
# /lifecycle_image_publisher
# /lifecycle_imu_publisher
# /lifecycle_image_inverter

# 查看生命周期状态（均应为 active [3]）
ros2 lifecycle get /lifecycle_image_publisher
ros2 lifecycle get /lifecycle_imu_publisher
ros2 lifecycle get /lifecycle_image_inverter

# 查看话题
ros2 topic list
# 输出包含：
# /lifecycle_image_publisher/image
# /lifecycle_imu_publisher/imu
# /lifecycle_image_inverter/image_inverted

# 查看取反图像话题频率（应与源图像一致，5Hz）
ros2 topic hz /lifecycle_image_inverter/image_inverted

# 查看话题数据
ros2 topic echo /lifecycle_imu_publisher/imu
ros2 topic echo /lifecycle_image_inverter/image_inverted
```

### 6.5 手动控制生命周期（可选）

启动容器后不运行 launch，可手动驱动状态迁移，体验生命周期机制：

```bash
# 终端1：仅启动容器与组件（注释掉 launch 中的 TimerAction 部分）
ros2 run rclcpp_components component_container

# 终端2：手动加载组件（略）

# 终端3：手动驱动状态
ros2 lifecycle set /lifecycle_image_publisher configure
ros2 lifecycle set /lifecycle_image_publisher activate
ros2 lifecycle set /lifecycle_image_publisher deactivate   # 暂停发布
ros2 lifecycle set /lifecycle_image_publisher activate     # 恢复发布
ros2 lifecycle set /lifecycle_image_publisher cleanup      # 清理资源
```

---

## 七、关键设计要点总结

### 7.1 生命周期发布者 vs 普通发布者

```cpp
// 生命周期发布者：只有 active 状态下 publish 才会真正发送数据
rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Image>::SharedPtr pub_;
pub_ = this->create_publisher<sensor_msgs::msg::Image>("~/image", 10);

// on_activate 中必须调用：
pub_->on_activate();

// on_deactivate 中必须调用：
pub_->on_deactivate();
```

### 7.2 组件构造函数签名

组件加载器（NodeFactory）要求构造函数接受 `NodeOptions` 参数：

```cpp
explicit LifecycleImagePublisher(const rclcpp::NodeOptions & options);
```

否则会报错：`no matching function for call to ... LifecycleImagePublisher(const rclcpp::NodeOptions&)`。

### 7.3 生命周期订阅者的处理开关

对于订阅者组件，订阅者在 `on_configure` 时即创建并开始接收消息，但通过 `is_active_` 标志控制是否处理数据，避免 inactive 状态下产生不必要的计算：

```cpp
void on_image_received(const sensor_msgs::msg::Image::ConstSharedPtr msg) {
  if (!is_active_) return;  // 非活跃状态下直接丢弃
  // ... 处理并发布 ...
}
```

### 7.4 单进程多组件的通信优势

三个组件运行在同一 `component_container` 进程中，ROS2 会自动启用进程内通信（intra-process communication），发布/订阅数据通过进程内指针传递而非序列化/网络传输，大幅降低延迟。图像发布者 → 图像取反者的图像数据无需经过网络，直接在进程内传递。

### 7.5 launch 自动化驱动生命周期的取舍

本项目先后采用过三种生命周期驱动方案，最终选用 `nav2_lifecycle_manager`：

| 方式 | 优点 | 缺点 | 适用场景 |
|------|------|------|---------|
| `ChangeState` 事件 | 原生、无额外进程 | Jazzy 中无法匹配容器内可组合节点 | 独立 LifecycleNode 进程 |
| `ros2 lifecycle set` 命令 | 通用、可靠 | 启动额外短进程、时序靠硬编码延时 | 容器内可组合节点（旧方案） |
| `nav2_lifecycle_manager` | 自动等服务就绪、按序配置激活、支持运行时 pause/resume/reset | 需禁用 bond（设 `bond_timeout=0.0`） | 容器内可组合节点（**本项目**） |

> **bond 机制说明**：nav2 的生命周期节点（`nav2_util::LifecycleNode`）自带 bond 心跳服务器，lifecycle_manager 通过 bond 实时监控节点存活状态。本项目使用原生 `rclcpp_lifecycle::LifecycleNode`，没有 bond 服务器，因此将 `bond_timeout` 设为 `0.0` 禁用 bond 心跳。configure/activate 流程不受影响，仅不进行存活心跳监控。

---

## 八、扩展功能：异常恢复、参数动态调整与 Lifecycle Manager

本项目在基础生命周期组件之上，实现了三项关键的高可用功能：**异常自动恢复**、**参数动态调整** 和 **nav2_lifecycle_manager 集成**。

### 8.1 异常恢复逻辑

#### 设计思路

当发布过程中出现异常（如硬件故障、数据溢出等），节点需要能够自动恢复到正常工作状态。本项目通过以下机制实现：

1. **异常模拟**：通过参数 `simulate_error_after_frames`（图像）/ `simulate_error_after_samples`（IMU）设定阈值，发布指定数量后模拟发布失败。
2. **自动恢复**：检测到异常后，自动执行 `deactivate → 等待 2 秒 → activate` 恢复流程。
3. **恢复机制**：通过调用自身的 `change_state` 生命周期服务实现状态迁移，使用 `lifecycle_msgs::srv::ChangeState` 服务接口。
4. **on_error 回调**：当生命周期迁移回调返回 FAILURE/ERROR 时，状态机调用 `on_error`，清理资源后回到 `unconfigured` 状态，可重新配置。

#### 核心代码

**on_error 回调**（清理资源，返回 unconfigured）：

```cpp
CallbackReturn LifecycleImagePublisher::on_error(const State & /*previous_state*/)
{
  RCLCPP_ERROR(this->get_logger(), "on_error: 生命周期迁移失败，正在清理资源...");
  if (timer_) { timer_->cancel(); timer_.reset(); }
  if (recovery_timer_) { recovery_timer_->cancel(); recovery_timer_.reset(); }
  pub_.reset();
  return CallbackReturn::SUCCESS;  // SUCCESS → 回到 unconfigured，可重新配置
}
```

**异常检测与恢复触发**（在定时器回调中）：

```cpp
void LifecycleImagePublisher::on_timer()
{
  // 帧计数达到阈值时模拟发布失败
  if (simulate_error_after_frames_ > 0 &&
      frame_id_ >= static_cast<size_t>(simulate_error_after_frames_) &&
      !recovering_) {
    RCLCPP_ERROR(this->get_logger(), "模拟发布失败！触发自动恢复流程...");
    trigger_recovery();
    return;
  }
  // ... 正常发布逻辑 ...
}
```

**恢复流程**（deactivate → 等待 → activate）：

```cpp
void LifecycleImagePublisher::trigger_recovery()
{
  recovering_ = true;  // 防止重复触发
  timer_->cancel();    // 停止当前定时器

  // 第一步：发送 deactivate 请求
  auto deactivate_req = std::make_shared<lifecycle_msgs::srv::ChangeState::Request>();
  deactivate_req->transition.id = lifecycle_msgs::msg::Transition::TRANSITION_DEACTIVATE;
  change_state_client_->async_send_request(deactivate_req,
      [this](SharedFuture future) {
          // 第二步：等待 2 秒后发送 activate 请求
          recovery_timer_ = this->create_wall_timer(std::chrono::seconds(2),
              [this]() {
                  recovery_timer_->cancel();
                  auto activate_req = std::make_shared<...>();
                  activate_req->transition.id = lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE;
                  change_state_client_->async_send_request(activate_req, ...);
              });
      });
}
```

#### 验证方法

在 launch 文件中启用异常模拟：

```python
ComposableNode(
    package='lifecycle_component',
    plugin='lifecycle_component::LifecycleImagePublisher',
    name='lifecycle_image_publisher',
    parameters=[{
        'image_publish_rate_ms': 200,
        'simulate_error_after_frames': 10,  # 发布 10 帧后触发恢复
    }],
),
```

启动后预期日志：

```
[lifecycle_image_publisher] 发布图像帧 #9 (320x240, mono8)
[lifecycle_image_publisher] 模拟发布失败！已发布 10 帧，触发自动恢复流程...
[lifecycle_image_publisher] 恢复步骤 1/2：发送 deactivate 请求...
[lifecycle_image_publisher] on_deactivate: 定时器已停止，暂停发布图像（inactive 状态）
[lifecycle_image_publisher] 已 deactivate，等待 2 秒后重新 activate...
[lifecycle_image_publisher] 恢复步骤 2/2：发送 activate 请求...
[lifecycle_image_publisher] on_activate: 定时器已启动，开始周期性发布模拟图像（active 状态）
[lifecycle_image_publisher] 自动恢复成功！已重新激活，继续发布数据
```

### 8.2 参数动态调整

#### 设计思路

在节点运行过程中，可能需要根据系统负载或应用需求动态调整发布频率，而不希望重启节点。本项目通过 ROS2 的**参数订阅机制**（`add_on_set_parameters_callback`）实现：

1. 在构造函数中注册参数变更回调。
2. 当用户通过 `ros2 param set` 修改参数时，回调被触发。
3. 回调中校验参数值，更新内部变量，并在定时器运行时用新周期重建定时器。

#### 核心代码

```cpp
// 构造函数中注册回调
param_callback_handle_ = this->add_on_set_parameters_callback(
    std::bind(&LifecycleImagePublisher::on_parameter_changed, this, _1));

// 参数变更回调实现
rcl_interfaces::msg::SetParametersResult
LifecycleImagePublisher::on_parameter_changed(
    const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  for (const auto & param : parameters) {
    if (param.get_name() == "image_publish_rate_ms") {
      if (param.as_int() <= 0) {
        result.successful = false;
        result.reason = "image_publish_rate_ms 必须为正数";
        break;
      }
      publish_rate_ms_ = std::chrono::milliseconds(param.as_int());

      // 如果定时器正在运行，用新周期重建
      if (timer_ && !timer_->is_canceled()) {
        timer_->cancel();
        timer_ = this->create_wall_timer(
            publish_rate_ms_, std::bind(&LifecycleImagePublisher::on_timer, this));
        RCLCPP_INFO(this->get_logger(),
          "运行时动态调整发布周期为 %ld ms，定时器已重建", publish_rate_ms_.count());
      }
    }
  }
  return result;
}
```

#### 验证方法

节点运行时，在另一个终端动态修改发布周期：

```bash
# 将图像发布周期从 200ms 改为 1000ms（5Hz → 1Hz）
ros2 param set /lifecycle_image_publisher image_publish_rate_ms 1000

# 将 IMU 发布周期从 50ms 改为 200ms（20Hz → 5Hz）
ros2 param set /lifecycle_imu_publisher imu_publish_rate_ms 200

# 验证频率变化
ros2 topic hz /lifecycle_image_publisher/image
# 输出：average rate: 1.000
```

节点日志将显示：

```
[lifecycle_image_publisher] 运行时动态调整发布周期为 1000 ms，定时器已重建
```

### 8.3 可配置参数汇总

| 组件 | 参数名 | 类型 | 默认值 | 说明 |
|------|--------|------|--------|------|
| ImagePublisher | `image_publish_rate_ms` | int | 100 | 图像发布周期（毫秒），支持运行时动态调整 |
| ImagePublisher | `image_width` | int | 320 | 图像宽度 |
| ImagePublisher | `image_height` | int | 240 | 图像高度 |
| ImagePublisher | `simulate_error_after_frames` | int | 0 | 异常模拟阈值（0=禁用） |
| ImuPublisher | `imu_publish_rate_ms` | int | 50 | IMU 发布周期（毫秒），支持运行时动态调整 |
| ImuPublisher | `simulate_error_after_samples` | int | 0 | 异常模拟阈值（0=禁用） |
| ImageInverter | `input_topic` | string | `/lifecycle_image_publisher/image` | 订阅的输入话题 |
| LifecycleManager | `node_names` | string[] | — | 管理的节点列表（按启动顺序） |
| LifecycleManager | `autostart` | bool | true | launch 时自动 configure → activate |
| LifecycleManager | `bond_timeout` | double | 0.0 | bond 心跳超时（0=禁用，本项目禁用） |

### 8.4 nav2_lifecycle_manager 集成

#### 设计思路

本项目使用 `nav2_lifecycle_manager` 包的 `lifecycle_manager` 节点统一管理三个生命周期组件的状态迁移，替代之前 `TimerAction` + `ros2 lifecycle set` 的时序方案。

**lifecycle_manager 的工作流程**：

1. 启动后等待 `node_names` 中各节点的 `change_state` 服务就绪（自动重试，无需手动延时）。
2. 按顺序对每个节点调用 `configure`（`unconfigured → inactive`）。
3. 按顺序对每个节点调用 `activate`（`inactive → active`）。
4. 提供管理服务 `/lifecycle_manager/manage_nodes`，支持运行时对整组节点进行 pause/resume/reset/shutdown。
5. 提供查询服务 `/lifecycle_manager/is_active`，返回整组节点是否全部 active。

**node_names 顺序的意义**：列表顺序决定了配置与激活的先后，保证依赖关系。本项目顺序为图像发布者 → IMU 发布者 → 图像取反者，确保图像取反者在图像发布者 activate 后才开始接收数据。

#### launch 配置

```python
from launch_ros.actions import Node

lifecycle_manager = Node(
    package='nav2_lifecycle_manager',
    executable='lifecycle_manager',
    name='lifecycle_manager',
    output='screen',
    parameters=[{
        # 按启动顺序列出要管理的节点
        'node_names': [
            '/lifecycle_image_publisher',
            '/lifecycle_imu_publisher',
            '/lifecycle_image_inverter',
        ],
        'autostart': True,        # launch 时自动 configure → activate
        'bond_timeout': 0.0,      # 禁用 bond 心跳（本项目节点无 bond 服务器）
        'attempt_respawn_reconnection': False,
    }],
)
```

#### 运行时管理服务

lifecycle_manager 启动后，可通过 `/lifecycle_manager/manage_nodes` 服务运行时管理整组节点：

```bash
# command 取值：
#   0 = STARTUP  (configure + activate)
#   1 = PAUSE    (deactivate 所有节点)
#   2 = RESUME   (activate 所有节点)
#   3 = RESET    (deactivate + cleanup + configure)
#   4 = SHUTDOWN (deactivate + cleanup + shutdown)

# 暂停所有节点（deactivate）
ros2 service call /lifecycle_manager/manage_nodes \
    nav2_msgs/srv/ManageLifecycleNodes "{command: 1}"

# 查询是否全部 active
ros2 service call /lifecycle_manager/is_active std_srvs/srv/Trigger "{}"
# → success=True  表示全部 active
# → success=False 表示有节点未 active

# 恢复所有节点（activate）
ros2 service call /lifecycle_manager/manage_nodes \
    nav2_msgs/srv/ManageLifecycleNodes "{command: 2}"

# 重置所有节点（deactivate → cleanup → configure）
ros2 service call /lifecycle_manager/manage_nodes \
    nav2_msgs/srv/ManageLifecycleNodes "{command: 3}"
```

#### 启动日志

```
[lifecycle_manager] Creating
[lifecycle_manager] Creating and initializing lifecycle service clients
[lifecycle_manager] Starting managed nodes bringup...
[lifecycle_manager] Configuring /lifecycle_image_publisher
[lifecycle_image_publisher] on_configure: 已创建发布者话题...
[lifecycle_manager] Configuring /lifecycle_imu_publisher
[lifecycle_imu_publisher] on_configure: 已创建发布者话题...
[lifecycle_manager] Configuring /lifecycle_image_inverter
[lifecycle_image_inverter] on_configure: 订阅话题...
[lifecycle_manager] Activating /lifecycle_image_publisher
[lifecycle_image_publisher] on_activate: 定时器已启动...
[lifecycle_manager] Activating /lifecycle_imu_publisher
[lifecycle_imu_publisher] on_activate: 定时器已启动...
[lifecycle_manager] Activating /lifecycle_image_inverter
[lifecycle_image_inverter] on_activate: 已激活...
[lifecycle_manager] Managed nodes are active
```

#### 与旧方案（TimerAction + ros2 lifecycle set）的对比

| 特性 | TimerAction + ros2 lifecycle set | nav2_lifecycle_manager |
|------|----------------------------------|------------------------|
| 服务就绪等待 | 靠硬编码延时（1.5s 等） | 自动等待服务就绪 |
| 配置/激活顺序 | 靠多条 ExecuteProcess 串联 | `node_names` 列表顺序 |
| 运行时管理 | 需手动逐个 `ros2 lifecycle set` | `manage_nodes` 服务一键操作 |
| 状态查询 | 需逐个 `ros2 lifecycle get` | `is_active` 服务一键查询 |
| 额外依赖 | 无 | 需要 `nav2_lifecycle_manager` 包 |
| Bond 心跳监控 | 无 | 可选（本项目禁用） |

---

## 九、常见问题

### Q1: 构建报错 `No module named 'catkin_pkg'`

**原因**：系统装有 conda，CMake 找到的是 conda 的 Python 而非系统 Python。

**解决**：构建时指定系统 Python：

```bash
PATH="/usr/bin:/usr/local/bin:/bin:$PATH" colcon build \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

### Q2: 构建报错 `no matching function for call to ... (const rclcpp::NodeOptions&)`

**原因**：组件构造函数未接受 `NodeOptions` 参数。

**解决**：将构造函数改为 `explicit LifecycleXxx(const rclcpp::NodeOptions & options)`，并传递给基类。

### Q3: launch 报错 `OnStateTransition requires a lifecycle enabled node as the target`

**原因**：ROS2 Jazzy 中 `OnStateTransition` 无法直接跟踪容器内可组合生命周期节点的状态。

**解决**：本项目改用 `nav2_lifecycle_manager`（见第八章 8.4），由 lifecycle_manager 节点通过 `change_state` 服务统一驱动状态迁移，无需依赖 `OnStateTransition` 事件。

### Q4: 节点一直停留在 `unconfigured` 状态

**原因**：lifecycle_manager 的 `node_names` 中节点名不匹配，或容器未成功加载组件。

**解决**：检查 `node_names` 中的节点名是否与 `ComposableNode` 的 `name` 参数一致（需带 `/` 前缀，如 `/lifecycle_image_publisher`），并确认容器日志中已出现 `Loaded node` 提示。

### Q5: lifecycle_manager 日志出现 bond 相关错误

**原因**：本项目使用原生 `rclcpp_lifecycle::LifecycleNode`，没有 bond 服务器，而 lifecycle_manager 默认会尝试创建 bond 连接。

**解决**：将 `bond_timeout` 参数设为 `0.0` 禁用 bond 心跳监控（见第八章 8.4 的 launch 配置）。

---