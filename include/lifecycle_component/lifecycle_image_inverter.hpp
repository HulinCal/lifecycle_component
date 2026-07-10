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

#ifndef LIFECYCLE_COMPONENT__LIFECYCLE_IMAGE_INVERTER_HPP_
#define LIFECYCLE_COMPONENT__LIFECYCLE_IMAGE_INVERTER_HPP_

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp/node_options.hpp"             // NodeOptions，组件构造所需
#include "sensor_msgs/msg/image.hpp"           // 图像消息类型

namespace lifecycle_component
{

/**
 * @brief 图像取反生命周期组件（订阅者 + 发布者）
 *
 * 演示生命周期节点作为订阅者的使用方式：
 *   - on_configure: 创建订阅者与发布者，但暂不处理数据
 *   - on_activate:  激活发布者，打开处理开关
 *   - on_deactivate: 反激活发布者，关闭处理开关
 *
 * 工作流程：
 *   订阅 /lifecycle_image_publisher/image
 *     -> 对每个像素取反 (255 - pixel)
 *     -> 发布到 ~/image_inverted 话题
 *
 * 由于本组件与图像发布组件运行在同一组件容器中，
 * 订阅与发布通过进程内通信（intra-process）完成，效率极高。
 */
class LifecycleImageInverter : public rclcpp_lifecycle::LifecycleNode
{
public:
  /// 接受 NodeOptions 参数，组件加载器要求的接口形式
  explicit LifecycleImageInverter(const rclcpp::NodeOptions & options);

protected:
  // ---- 生命周期回调函数 ----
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

private:
  /// 订阅回调：收到图像后取反并发布
  void on_image_received(const sensor_msgs::msg::Image::ConstSharedPtr msg);

  // 订阅者：监听输入图像话题
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;

  // 生命周期发布者：发布取反后的图像
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Image>::SharedPtr pub_;

  // 处理开关：仅 active 状态下为 true，避免 inactive 时处理数据
  bool is_active_;

  // 已处理的帧计数，用于日志统计
  size_t processed_count_;
};

}  // namespace lifecycle_component

#endif  // LIFECYCLE_COMPONENT__LIFECYCLE_IMAGE_INVERTER_HPP_
