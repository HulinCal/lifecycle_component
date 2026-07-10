// Copyright 2026 hl
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef LIFECYCLE_COMPONENT__LIFECYCLE_IMAGE_PUBLISHER_HPP_
#define LIFECYCLE_COMPONENT__LIFECYCLE_IMAGE_PUBLISHER_HPP_

#include <chrono>  // 用于定时器周期、时间间隔计算

#include "rclcpp/rclcpp.hpp"                  // ROS2 C++ 客户端核心库
#include "rclcpp_lifecycle/lifecycle_node.hpp"  // 生命周期节点基类
#include "sensor_msgs/msg/image.hpp"           // 图像消息类型
#include "rclcpp/node_options.hpp"             // NodeOptions，组件构造所需
#include "lifecycle_msgs/srv/change_state.hpp" // 生命周期状态迁移服务（异常恢复用）

namespace lifecycle_component
{

/**
 * @brief 模拟图像生命周期发布组件
 *
 * 演示一个最简的生命周期节点流程：
 *   - on_configure: 创建发布者（话题就绪，但还不发数据）
 *   - on_activate:  启动定时器，开始周期性发布模拟图像
 *   - on_deactivate: 停止定时器，暂停发布（话题与发布者仍然存在）
 *   - on_cleanup:   销毁发布者与定时器，回到未配置状态
 *   - on_shutdown:  节点关闭清理
 *   - on_error:     生命周期迁移失败时的错误处理，清理后回到 unconfigured
 *
 * 扩展功能：
 *   1. 异常恢复：通过参数 simulate_error_after_frames 设定帧数阈值，
 *      发布指定帧数后模拟发布失败，自动执行 deactivate → 等待 → activate 恢复。
 *      恢复通过调用自身的 change_state 生命周期服务实现。
 *   2. 参数动态调整：运行时通过 ros2 param set 修改 image_publish_rate_ms，
 *      定时器周期立即生效，无需重启节点。
 *
 * 通过 RCLCPP_COMPONENTS_REGISTER_NODE 注册为组件，
 * 可被组件容器（Component Container）动态加载。
 */
class LifecycleImagePublisher : public rclcpp_lifecycle::LifecycleNode
{
public:
  /// 构造函数：声明参数、初始化状态变量
  /// 接受 NodeOptions 参数，是组件加载器（NodeFactory）要求的接口形式
  explicit LifecycleImagePublisher(const rclcpp::NodeOptions & options);

protected:
  // ---- 生命周期回调函数 ----
  /// on_configure: 创建发布者，进入 inactive 状态
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State & previous_state);

  /// on_activate: 启动定时器，进入 active 状态
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State & previous_state);

  /// on_deactivate: 停止定时器，进入 inactive 状态
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State & previous_state);

  /// on_cleanup: 销毁发布者与定时器，回到 unconfigured 状态
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_cleanup(const rclcpp_lifecycle::State & previous_state);

  /// on_shutdown: 节点关闭时的清理工作
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_shutdown(const rclcpp_lifecycle::State & previous_state);

  /// on_error: 生命周期迁移失败时的错误处理
  /// 返回 SUCCESS 表示节点回到 unconfigured 状态（可重新配置）
  /// 返回 FAILURE 表示节点进入 finalized 状态（不可恢复）
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_error(const rclcpp_lifecycle::State & previous_state);

private:
  /// 定时器回调：生成一帧模拟图像并发布
  void on_timer();

  /// 触发异常恢复流程：deactivate → 等待 2 秒 → activate
  void trigger_recovery();

  /// 参数变更回调：运行时修改发布周期时重建定时器
  rcl_interfaces::msg::SetParametersResult
  on_parameter_changed(const std::vector<rclcpp::Parameter> & parameters);

  // 生命周期发布者：只有 active 状态下 publish 才会真正发送数据
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Image>::SharedPtr pub_;

  // 定时器：驱动周期性发布
  rclcpp::TimerBase::SharedPtr timer_;

  // 发布周期（毫秒），通过参数 image_publish_rate_ms 配置
  std::chrono::milliseconds publish_rate_ms_;

  // 模拟图像的宽高，通过参数 image_width / image_height 配置
  int image_width_;
  int image_height_;

  // 帧计数，用于在日志中区分不同帧
  size_t frame_id_;

  // ---- 异常恢复相关成员 ----
  // 模拟错误阈值：发布该帧数后触发异常（0 = 禁用模拟）
  int simulate_error_after_frames_;

  // 是否正在恢复中（防止重复触发）
  bool recovering_;

  // 生命周期状态迁移服务客户端（用于自我 deactivate/activate）
  rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedPtr change_state_client_;

  // 恢复等待定时器（deactivate 后等待 2 秒再 activate）
  rclcpp::TimerBase::SharedPtr recovery_timer_;

  // ---- 参数回调句柄 ----
  // 保存回调句柄以保持参数监听存活
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
};

}  // namespace lifecycle_component

#endif  // LIFECYCLE_COMPONENT__LIFECYCLE_IMAGE_PUBLISHER_HPP_
