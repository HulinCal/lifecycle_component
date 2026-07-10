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

#include "lifecycle_component/lifecycle_image_publisher.hpp"

#include <cstdint>  // uint8_t
#include <functional>  // std::bind, std::placeholders::_1

namespace lifecycle_component
{

LifecycleImagePublisher::LifecycleImagePublisher(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("lifecycle_image_publisher", options),  // 节点名 + options
  publish_rate_ms_(100),  // 默认 100ms（10Hz）发布周期
  image_width_(320),
  image_height_(240),
  frame_id_(0),
  simulate_error_after_frames_(0),  // 默认禁用错误模拟
  recovering_(false)
{
  // 声明参数，方便在 launch / 命令行中覆盖配置
  this->declare_parameter<int>("image_publish_rate_ms", 100);
  this->declare_parameter<int>("image_width", 320);
  this->declare_parameter<int>("image_height", 240);
  // 异常模拟参数：发布指定帧数后触发模拟发布失败（0 = 禁用）
  this->declare_parameter<int>("simulate_error_after_frames", 0);

  // ---- 注册参数动态变更回调 ----
  // 当用户通过 `ros2 param set` 修改参数时，此回调被触发
  // 用于运行时动态调整发布周期，无需重启节点
  param_callback_handle_ = this->add_on_set_parameters_callback(
      std::bind(&LifecycleImagePublisher::on_parameter_changed, this, std::placeholders::_1));

  RCLCPP_INFO(this->get_logger(),
    "LifecycleImagePublisher 构造完成（unconfigured 状态），等待配置...");
}

// ---- on_configure: 创建话题发布者 ----
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LifecycleImagePublisher::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 从参数读取配置
  publish_rate_ms_ = std::chrono::milliseconds(
      this->get_parameter("image_publish_rate_ms").as_int());
  image_width_ = this->get_parameter("image_width").as_int();
  image_height_ = this->get_parameter("image_height").as_int();
  simulate_error_after_frames_ = this->get_parameter("simulate_error_after_frames").as_int();

  // 创建生命周期发布者，话题名 /lifecycle_image_publisher/image
  // 注意：此处仅创建发布者对象，但处于 inactive 状态时 publish 不会真正发出数据
  pub_ = this->create_publisher<sensor_msgs::msg::Image>("~/image", 10);

  // 创建生命周期状态迁移服务客户端（用于异常恢复时自我调用 deactivate/activate）
  // 服务名格式：<节点名>/change_state
  change_state_client_ = this->create_client<lifecycle_msgs::srv::ChangeState>(
      this->get_name() + std::string("/change_state"));

  RCLCPP_INFO(this->get_logger(),
    "on_configure: 已创建发布者话题 [%s]，图像尺寸 %dx%d，周期 %ld ms（inactive 状态）",
    pub_->get_topic_name(), image_width_, image_height_, publish_rate_ms_.count());

  if (simulate_error_after_frames_ > 0) {
    RCLCPP_INFO(this->get_logger(),
      "on_configure: 异常模拟已启用，将在发布 %d 帧后触发自动恢复",
      simulate_error_after_frames_);
  }

  // 返回 SUCCESS 表示配置成功，节点进入 inactive 状态
  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

// ---- on_activate: 启动定时器开始发布 ----
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LifecycleImagePublisher::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 创建定时器，绑定回调函数
  // 注意：定时器一旦创建即开始触发，需在 active 状态下才创建
  timer_ = this->create_wall_timer(
      publish_rate_ms_, std::bind(&LifecycleImagePublisher::on_timer, this));

  // 调用基类的 on_activate，将发布者切换为 active 状态
  // 这样后续 publish 才会真正把数据发送给订阅者
  pub_->on_activate();

  // 恢复完成后清除标志
  recovering_ = false;

  RCLCPP_INFO(this->get_logger(),
    "on_activate: 定时器已启动，开始周期性发布模拟图像（active 状态）");

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

// ---- on_deactivate: 停止发布 ----
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LifecycleImagePublisher::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 取消定时器，停止周期性发布
  if (timer_) {
    timer_->cancel();
    timer_.reset();  // 释放定时器资源
  }

  // 调用基类的 on_deactivate，将发布者切换为 inactive 状态
  pub_->on_deactivate();

  RCLCPP_INFO(this->get_logger(),
    "on_deactivate: 定时器已停止，暂停发布图像（inactive 状态）");

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

// ---- on_cleanup: 销毁资源回到未配置状态 ----
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LifecycleImagePublisher::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 销毁发布者与定时器，释放所有资源
  timer_.reset();
  pub_.reset();
  change_state_client_.reset();
  recovery_timer_.reset();

  RCLCPP_INFO(this->get_logger(),
    "on_cleanup: 已销毁发布者与定时器（回到 unconfigured 状态）");

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

// ---- on_shutdown: 关闭清理 ----
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LifecycleImagePublisher::on_shutdown(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(this->get_logger(), "on_shutdown: 节点即将关闭");
  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

// ---- on_error: 生命周期迁移失败时的错误处理 ----
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LifecycleImagePublisher::on_error(const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 当任意生命周期迁移回调（on_configure/on_activate 等）返回 FAILURE 或 ERROR 时，
  // 状态机会调用 on_error 回调。
  //
  // 返回 SUCCESS：节点回到 unconfigured 状态，可重新 configure
  // 返回 FAILURE：节点进入 finalized 状态，不可恢复，只能销毁

  RCLCPP_ERROR(this->get_logger(),
    "on_error: 生命周期迁移失败，正在清理资源...");

  // 清理已分配的资源
  if (timer_) {
    timer_->cancel();
    timer_.reset();
  }
  if (recovery_timer_) {
    recovery_timer_->cancel();
    recovery_timer_.reset();
  }
  pub_.reset();

  RCLCPP_INFO(this->get_logger(),
    "on_error: 资源已清理，节点将回到 unconfigured 状态等待重新配置");

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

// ---- 定时器回调：构造并发布一帧模拟图像 ----
void LifecycleImagePublisher::on_timer()
{
  // ---- 异常模拟检测 ----
  // 当帧计数达到阈值且未在恢复中时，模拟发布失败并触发恢复
  if (simulate_error_after_frames_ > 0 &&
      frame_id_ >= static_cast<size_t>(simulate_error_after_frames_) &&
      !recovering_) {
    RCLCPP_ERROR(this->get_logger(),
      "模拟发布失败！已发布 %zu 帧，触发自动恢复流程...", frame_id_);
    trigger_recovery();
    return;  // 本次不发布，进入恢复流程
  }

  // 如果正在恢复中，不发布
  if (recovering_) {
    return;
  }

  // 构造一帧模拟图像
  sensor_msgs::msg::Image image_msg;
  image_msg.header.stamp = this->now();               // 时间戳
  image_msg.header.frame_id = "camera_link";          // 坐标系
  image_msg.height = image_height_;
  image_msg.width = image_width_;
  image_msg.encoding = "mono8";                       // 单通道灰度图
  image_msg.is_bigendian = false;
  image_msg.step = image_width_;                      // mono8 每像素1字节，step = width

  // 用简单的渐变填充图像数据，让每一帧都不一样（便于观察）
  // 大小为 height * step
  image_msg.data.resize(image_height_ * image_msg.step);
  for (int row = 0; row < image_height_; ++row) {
    for (int col = 0; col < image_width_; ++col) {
      // 像素值 = (row + col + frame_id) % 256，形成滚动渐变效果
      image_msg.data[row * image_msg.step + col] =
        static_cast<uint8_t>((row + col + frame_id_) % 256);
    }
  }

  // 发布图像
  pub_->publish(image_msg);

  RCLCPP_INFO(this->get_logger(), "发布图像帧 #%zu (%dx%d, mono8)",
    frame_id_, image_width_, image_height_);
  ++frame_id_;
}

// ---- 触发异常恢复流程：deactivate → 等待 2 秒 → activate ----
void LifecycleImagePublisher::trigger_recovery()
{
  recovering_ = true;

  // 停止当前定时器，防止恢复期间继续触发
  if (timer_) {
    timer_->cancel();
    timer_.reset();
  }

  // 检查生命周期服务是否可用
  if (!change_state_client_ || !change_state_client_->service_is_ready()) {
    RCLCPP_ERROR(this->get_logger(),
      "恢复失败：生命周期 change_state 服务不可用");
    recovering_ = false;
    return;
  }

  // ---- 第一步：发送 deactivate 请求 ----
  auto deactivate_req = std::make_shared<lifecycle_msgs::srv::ChangeState::Request>();
  deactivate_req->transition.id = lifecycle_msgs::msg::Transition::TRANSITION_DEACTIVATE;

  RCLCPP_INFO(this->get_logger(), "恢复步骤 1/2：发送 deactivate 请求...");

  change_state_client_->async_send_request(deactivate_req,
      [this](rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedFuture future) {
          auto response = future.get();
          if (!response->success) {
            RCLCPP_ERROR(this->get_logger(),
              "恢复失败：deactivate 请求未成功");
            recovering_ = false;
            return;
          }

          RCLCPP_INFO(this->get_logger(),
            "已 deactivate，等待 2 秒后重新 activate...");

          // ---- 第二步：等待 2 秒后发送 activate 请求 ----
          // 使用一次性定时器实现延迟
          recovery_timer_ = this->create_wall_timer(
              std::chrono::seconds(2),
              [this]() {
                  // 取消并销毁恢复定时器（一次性使用）
                  recovery_timer_->cancel();
                  recovery_timer_.reset();

                  auto activate_req =
                    std::make_shared<lifecycle_msgs::srv::ChangeState::Request>();
                  activate_req->transition.id =
                    lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE;

                  RCLCPP_INFO(this->get_logger(), "恢复步骤 2/2：发送 activate 请求...");

                  change_state_client_->async_send_request(activate_req,
                      [this](rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedFuture f) {
                          auto resp = f.get();
                          if (resp->success) {
                            // on_activate 回调会重建定时器并清除 recovering_ 标志
                            RCLCPP_INFO(this->get_logger(),
                              "自动恢复成功！已重新激活，继续发布数据");
                          } else {
                            RCLCPP_ERROR(this->get_logger(),
                              "恢复失败：activate 请求未成功");
                            recovering_ = false;
                          }
                      });
              });
      });
}

// ---- 参数变更回调：运行时修改发布周期时重建定时器 ----
rcl_interfaces::msg::SetParametersResult
LifecycleImagePublisher::on_parameter_changed(
    const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  for (const auto & param : parameters) {
    if (param.get_name() == "image_publish_rate_ms") {
      // 校验参数值必须为正数
      if (param.as_int() <= 0) {
        result.successful = false;
        result.reason = "image_publish_rate_ms 必须为正数";
        break;
      }
      // 更新发布周期
      publish_rate_ms_ = std::chrono::milliseconds(param.as_int());

      // 如果定时器正在运行（active 状态），用新周期重建定时器
      if (timer_ && !timer_->is_canceled()) {
        timer_->cancel();
        timer_ = this->create_wall_timer(
            publish_rate_ms_, std::bind(&LifecycleImagePublisher::on_timer, this));
        RCLCPP_INFO(this->get_logger(),
          "运行时动态调整发布周期为 %ld ms，定时器已重建", publish_rate_ms_.count());
      } else {
        RCLCPP_INFO(this->get_logger(),
          "发布周期已更新为 %ld ms（定时器未运行，下次 activate 时生效）",
          publish_rate_ms_.count());
      }
    }
  }

  return result;
}

}  // namespace lifecycle_component

// 将节点注册为可被组件容器动态加载的组件
// 参数：类全名 lifecycle_component::LifecycleImagePublisher
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(lifecycle_component::LifecycleImagePublisher)
