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

#ifndef LIFECYCLE_COMPONENT__LIFECYCLE_IMU_PUBLISHER_HPP_
#define LIFECYCLE_COMPONENT__LIFECYCLE_IMU_PUBLISHER_HPP_

#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/imu.hpp"  // IMU 消息类型
#include "rclcpp/node_options.hpp"  // NodeOptions，组件构造所需
#include "lifecycle_msgs/srv/change_state.hpp"  // 生命周期状态迁移服务（异常恢复用）

namespace lifecycle_component
{

/**
 * @brief 模拟 IMU 生命周期发布组件
 *
 * 与 LifecycleImagePublisher 类似的生命周期流程：
 *   - on_configure: 创建话题
 *   - on_activate:  启动定时器开始发布
 *   - on_deactivate: 停止发布
 *   - on_error:     生命周期迁移失败时的错误处理
 *
 * 模拟一个简单的正弦运动 IMU 数据：
 *   - 角速度与线加速度按正弦/余弦变化
 *   - 用于演示同一组件容器内多组件协同工作
 *
 * 扩展功能：
 *   1. 异常恢复：通过参数 simulate_error_after_samples 设定样本数阈值，
 *      发布指定样本数后模拟发布失败，自动执行 deactivate → 等待 → activate 恢复。
 *   2. 参数动态调整：运行时通过 ros2 param set 修改 imu_publish_rate_ms，
 *      定时器周期立即生效，无需重启节点。
 */
class LifecycleImuPublisher : public rclcpp_lifecycle::LifecycleNode
{
public:
  /// 接受 NodeOptions 参数，组件加载器要求的接口形式
  explicit LifecycleImuPublisher(const rclcpp::NodeOptions & options);

protected:
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State & previous_state);

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State & previous_state);

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State & previous_state);

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_cleanup(const rclcpp_lifecycle::State & previous_state);

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_shutdown(const rclcpp_lifecycle::State & previous_state);

  /// on_error: 生命周期迁移失败时的错误处理
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_error(const rclcpp_lifecycle::State & previous_state);

private:
  /// 定时器回调：构造一帧模拟 IMU 数据并发布
  void on_timer();

  /// 触发异常恢复流程：deactivate → 等待 2 秒 → activate
  void trigger_recovery();

  /// 参数变更回调：运行时修改发布周期时重建定时器
  rcl_interfaces::msg::SetParametersResult
  on_parameter_changed(const std::vector<rclcpp::Parameter> & parameters);

  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // 发布周期（毫秒）
  std::chrono::milliseconds publish_rate_ms_;

  // 模拟时间累积（秒），用于生成正弦数据
  double sim_time_;

  // ---- 异常恢复相关成员 ----
  // 模拟错误阈值：发布该样本数后触发异常（0 = 禁用模拟）
  int simulate_error_after_samples_;

  // 样本计数
  size_t sample_id_;

  // 是否正在恢复中（防止重复触发）
  bool recovering_;

  // 生命周期状态迁移服务客户端（用于自我 deactivate/activate）
  rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedPtr change_state_client_;

  // 恢复等待定时器（deactivate 后等待 2 秒再 activate）
  rclcpp::TimerBase::SharedPtr recovery_timer_;

  // ---- 参数回调句柄 ----
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
};

}  // namespace lifecycle_component

#endif  // LIFECYCLE_COMPONENT__LIFECYCLE_IMU_PUBLISHER_HPP_
