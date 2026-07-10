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

#include "lifecycle_component/lifecycle_image_inverter.hpp"

#include <cstdint>  // uint8_t

namespace lifecycle_component
{

LifecycleImageInverter::LifecycleImageInverter(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("lifecycle_image_inverter", options),
  is_active_(false),
  processed_count_(0)
{
  // 声明参数：输入话题名，方便从 launch 中配置
  this->declare_parameter<std::string>("input_topic", "/lifecycle_image_publisher/image");

  RCLCPP_INFO(this->get_logger(),
    "LifecycleImageInverter 构造完成（unconfigured 状态），等待配置...");
}

// ---- on_configure: 创建订阅者与发布者 ----
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LifecycleImageInverter::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 读取输入话题参数
  std::string input_topic = this->get_parameter("input_topic").as_string();

  // 创建订阅者：监听输入图像话题
  // 注意：订阅者一创建即开始接收消息，但回调中通过 is_active_ 控制是否处理
  sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      input_topic, 10,
      std::bind(&LifecycleImageInverter::on_image_received, this, std::placeholders::_1));

  // 创建生命周期发布者：发布取反后的图像
  // 话题名 ~/image_inverted => /lifecycle_image_inverter/image_inverted
  pub_ = this->create_publisher<sensor_msgs::msg::Image>("~/image_inverted", 10);

  RCLCPP_INFO(this->get_logger(),
    "on_configure: 订阅话题 [%s]，发布话题 [%s]（inactive 状态，暂不处理）",
    input_topic.c_str(), pub_->get_topic_name());

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

// ---- on_activate: 激活发布者，打开处理开关 ----
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LifecycleImageInverter::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 将发布者切换为 active 状态，此后 publish 才会真正发送数据
  pub_->on_activate();

  // 打开处理开关：此后收到的图像将被取反并发布
  is_active_ = true;

  RCLCPP_INFO(this->get_logger(),
    "on_activate: 已激活，开始接收图像并取反发布（active 状态）");

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

// ---- on_deactivate: 反激活发布者，关闭处理开关 ----
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LifecycleImageInverter::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 关闭处理开关：暂停数据处理
  is_active_ = false;

  // 将发布者切换为 inactive 状态
  pub_->on_deactivate();

  RCLCPP_INFO(this->get_logger(),
    "on_deactivate: 已反激活，暂停图像取反处理（inactive 状态）");

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

// ---- on_cleanup: 销毁资源 ----
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LifecycleImageInverter::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/)
{
  sub_.reset();
  pub_.reset();

  RCLCPP_INFO(this->get_logger(),
    "on_cleanup: 已销毁订阅者与发布者（回到 unconfigured 状态）");

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

// ---- on_shutdown: 关闭清理 ----
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LifecycleImageInverter::on_shutdown(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(this->get_logger(), "on_shutdown: 节点即将关闭");
  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

// ---- 订阅回调：对图像像素取反后发布 ----
void LifecycleImageInverter::on_image_received(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  // 非活跃状态下不处理数据，直接丢弃
  if (!is_active_) {
    return;
  }

  // 拷贝输入图像作为输出（保留 header、尺寸、编码等信息）
  sensor_msgs::msg::Image inverted;
  inverted.header = msg->header;          // 保留原时间戳与坐标系
  inverted.height = msg->height;
  inverted.width = msg->width;
  inverted.encoding = msg->encoding;      // 保持 mono8 编码
  inverted.is_bigendian = msg->is_bigendian;
  inverted.step = msg->step;

  // 对每个像素取反：new_pixel = 255 - old_pixel
  // mono8 编码下每个像素为 1 字节，直接逐字节取反
  inverted.data.resize(msg->data.size());
  for (size_t i = 0; i < msg->data.size(); ++i) {
    inverted.data[i] = static_cast<uint8_t>(255 - msg->data[i]);
  }

  // 发布取反后的图像
  pub_->publish(inverted);

  ++processed_count_;
  // 每处理 10 帧打印一次日志，避免刷屏
  if (processed_count_ % 10 == 0) {
    RCLCPP_INFO(this->get_logger(),
      "已取反并发布 %zu 帧图像 (输入帧 #%u)",
      processed_count_, msg->header.stamp.sec);
  }
}

}  // namespace lifecycle_component

// 将节点注册为可被组件容器动态加载的组件
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(lifecycle_component::LifecycleImageInverter)
