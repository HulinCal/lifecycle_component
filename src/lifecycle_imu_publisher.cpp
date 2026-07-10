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

#include "lifecycle_component/lifecycle_imu_publisher.hpp"

#include <cmath>  // sin, cos
#include <functional>  // std::bind, std::placeholders::_1

namespace lifecycle_component
{

LifecycleImuPublisher::LifecycleImuPublisher(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("lifecycle_imu_publisher", options),
  publish_rate_ms_(50),  // 默认 50ms（20Hz）
  sim_time_(0.0),
  simulate_error_after_samples_(0),  // 默认禁用错误模拟
  sample_id_(0),
  recovering_(false)
{
  // 声明参数：发布周期
  this->declare_parameter<int>("imu_publish_rate_ms", 50);
  // 异常模拟参数：发布指定样本数后触发模拟发布失败（0 = 禁用）
  this->declare_parameter<int>("simulate_error_after_samples", 0);

  // ---- 注册参数动态变更回调 ----
  param_callback_handle_ = this->add_on_set_parameters_callback(
      std::bind(&LifecycleImuPublisher::on_parameter_changed, this, std::placeholders::_1));

  RCLCPP_INFO(this->get_logger(),
    "LifecycleImuPublisher 构造完成（unconfigured 状态），等待配置...");
}

// ---- on_configure: 创建话题发布者 ----
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LifecycleImuPublisher::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 读取发布周期参数
  publish_rate_ms_ = std::chrono::milliseconds(
      this->get_parameter("imu_publish_rate_ms").as_int());
  simulate_error_after_samples_ =
    this->get_parameter("simulate_error_after_samples").as_int();

  // 创建生命周期发布者，话题名 /lifecycle_imu_publisher/imu
  pub_ = this->create_publisher<sensor_msgs::msg::Imu>("~/imu", 10);

  // 创建生命周期状态迁移服务客户端（用于异常恢复时自我调用 deactivate/activate）
  change_state_client_ = this->create_client<lifecycle_msgs::srv::ChangeState>(
      this->get_name() + std::string("/change_state"));

  RCLCPP_INFO(this->get_logger(),
    "on_configure: 已创建发布者话题 [%s]，周期 %ld ms（inactive 状态）",
    pub_->get_topic_name(), publish_rate_ms_.count());

  if (simulate_error_after_samples_ > 0) {
    RCLCPP_INFO(this->get_logger(),
      "on_configure: 异常模拟已启用，将在发布 %d 个样本后触发自动恢复",
      simulate_error_after_samples_);
  }

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

// ---- on_activate: 启动定时器 ----
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LifecycleImuPublisher::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 创建定时器
  timer_ = this->create_wall_timer(
      publish_rate_ms_, std::bind(&LifecycleImuPublisher::on_timer, this));

  // 将发布者切换为 active 状态
  pub_->on_activate();

  // 恢复完成后清除标志
  recovering_ = false;

  RCLCPP_INFO(this->get_logger(),
    "on_activate: 定时器已启动，开始发布模拟 IMU 数据（active 状态）");

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

// ---- on_deactivate: 停止发布 ----
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LifecycleImuPublisher::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (timer_) {
    timer_->cancel();
    timer_.reset();
  }
  pub_->on_deactivate();

  RCLCPP_INFO(this->get_logger(),
    "on_deactivate: 定时器已停止，暂停发布 IMU 数据（inactive 状态）");

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

// ---- on_cleanup: 销毁资源 ----
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LifecycleImuPublisher::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/)
{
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
LifecycleImuPublisher::on_shutdown(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(this->get_logger(), "on_shutdown: 节点即将关闭");
  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

// ---- on_error: 生命周期迁移失败时的错误处理 ----
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
LifecycleImuPublisher::on_error(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_ERROR(this->get_logger(),
    "on_error: 生命周期迁移失败，正在清理资源...");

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

// ---- 定时器回调：构造并发布一帧模拟 IMU 数据 ----
void LifecycleImuPublisher::on_timer()
{
  // ---- 异常模拟检测 ----
  if (simulate_error_after_samples_ > 0 &&
      sample_id_ >= static_cast<size_t>(simulate_error_after_samples_) &&
      !recovering_) {
    RCLCPP_ERROR(this->get_logger(),
      "模拟发布失败！已发布 %zu 个样本，触发自动恢复流程...", sample_id_);
    trigger_recovery();
    return;
  }

  // 如果正在恢复中，不发布
  if (recovering_) {
    return;
  }

  sensor_msgs::msg::Imu imu_msg;

  // 时间戳与坐标系
  imu_msg.header.stamp = this->now();
  imu_msg.header.frame_id = "imu_link";

  // 方向（quaternion）在示例中不使用，置为 0 且 covariance 第一项为 -1
  // 表示该字段无数据（按 ROS 约定）
  imu_msg.orientation.x = 0.0;
  imu_msg.orientation.y = 0.0;
  imu_msg.orientation.z = 0.0;
  imu_msg.orientation.w = 0.0;
  imu_msg.orientation_covariance[0] = -1.0;

  // 角速度：按正弦变化，模拟绕三轴的旋转
  imu_msg.angular_velocity.x = 1.0 * std::sin(sim_time_);
  imu_msg.angular_velocity.y = 1.0 * std::sin(2.0 * sim_time_);
  imu_msg.angular_velocity.z = 1.0 * std::sin(0.5 * sim_time_);

  // 线加速度：按余弦变化
  imu_msg.linear_acceleration.x = 0.5 * std::cos(sim_time_);
  imu_msg.linear_acceleration.y = 0.5 * std::cos(2.0 * sim_time_);
  imu_msg.linear_acceleration.z = 9.81;  // 模拟重力

  // 发布
  pub_->publish(imu_msg);

  RCLCPP_INFO(this->get_logger(),
    "发布 IMU #%zu: ang_vel=[%.3f, %.3f, %.3f], lin_acc=[%.3f, %.3f, %.3f]",
    sample_id_,
    imu_msg.angular_velocity.x, imu_msg.angular_velocity.y, imu_msg.angular_velocity.z,
    imu_msg.linear_acceleration.x, imu_msg.linear_acceleration.y, imu_msg.linear_acceleration.z);

  // 累加模拟时间（按发布周期推进）
  sim_time_ += publish_rate_ms_.count() / 1000.0;
  ++sample_id_;
}

// ---- 触发异常恢复流程：deactivate → 等待 2 秒 → activate ----
void LifecycleImuPublisher::trigger_recovery()
{
  recovering_ = true;

  // 停止当前定时器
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
          recovery_timer_ = this->create_wall_timer(
              std::chrono::seconds(2),
              [this]() {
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
LifecycleImuPublisher::on_parameter_changed(
    const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  for (const auto & param : parameters) {
    if (param.get_name() == "imu_publish_rate_ms") {
      if (param.as_int() <= 0) {
        result.successful = false;
        result.reason = "imu_publish_rate_ms 必须为正数";
        break;
      }
      publish_rate_ms_ = std::chrono::milliseconds(param.as_int());

      if (timer_ && !timer_->is_canceled()) {
        timer_->cancel();
        timer_ = this->create_wall_timer(
            publish_rate_ms_, std::bind(&LifecycleImuPublisher::on_timer, this));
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

// 注册为组件
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(lifecycle_component::LifecycleImuPublisher)
