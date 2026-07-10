"""
统一 launch 文件：将模拟图像、模拟IMU、图像取反三个生命周期组件
装入同一个组件容器，并使用 nav2_lifecycle_manager 统一管理生命周期，
自动完成 configure -> activate 的全流程。

启动方式：
    ros2 launch lifecycle_component lifecycle_components.launch.py

体验要点：
    1. 三个组件运行在同一个 ComposableNodeContainer 进程中，
       通过进程内通信（intra-process communication）实现高效数据传输。
    2. 使用 nav2_lifecycle_manager 的 lifecycle_manager 节点统一管理
       三个生命周期组件的状态迁移。相比之前 TimerAction + ros2 lifecycle set
       的方案，该方案具有以下优势：
         - 自动等待 change_state 服务就绪，无需手动设置时序延迟
         - 按 node_names 顺序依次 configure → activate，保证依赖关系
         - 提供管理服务（/lifecycle_manager/manage_nodes）可运行时
           pause/resume/reset/shutdown 整组节点
         - 提供 is_active 服务查询整体状态
    3. 由于本项目使用原生 rclcpp_lifecycle::LifecycleNode（非 nav2_util::LifecycleNode），
       组件没有 bond 服务器，因此将 bond_timeout 设为 0.0 禁用 bond 心跳监控。
    4. 图像取反组件 (inverter) 订阅图像发布组件 (publisher) 的话题，
       两者在同一进程内通过进程内通信直接传递图像数据（零拷贝）。

设计说明：
    - lifecycle_manager 的 node_names 参数指定要管理的节点及其启动顺序。
    - autostart=true 表示 launch 时自动执行 configure → activate。
    - bond_timeout=0.0 禁用 bond 心跳（适用于非 nav2 生命周期节点）。
    - lifecycle_manager 内部通过 LifecycleServiceClient 调用各节点的
      change_state 服务，会自动等待服务就绪。
"""

from launch import LaunchDescription
from launch.actions import (
    RegisterEventHandler,
    LogInfo,
    TimerAction,
)
from launch.event_handlers import OnProcessStart
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    """生成 launch 描述"""

    # ---- 1. 创建组件容器，并在其中加载三个生命周期组件 ----
    # ComposableNodeContainer 启动一个 component_container 进程，
    # 把所有 ComposableNode 通过 composable_node_descriptions 一次性加载。
    # 加载完成后，三个生命周期节点处于 unconfigured 状态，等待配置与激活。
    container = ComposableNodeContainer(
        name='lifecycle_container',
        namespace='',
        package='rclcpp_components',        # 通用组件容器所在包
        executable='component_container',   # 通用组件容器可执行文件
        composable_node_descriptions=[
            # ---- 模拟图像组件 ----
            ComposableNode(
                package='lifecycle_component',
                plugin='lifecycle_component::LifecycleImagePublisher',
                name='lifecycle_image_publisher',
                parameters=[{
                    'image_publish_rate_ms': 200,  # 图像发布周期 200ms（5Hz）
                    'image_width': 320,
                    'image_height': 240,
                    # 异常模拟：发布 10 帧后触发自动 deactivate→activate 恢复（0=禁用）
                    'simulate_error_after_frames': 0,
                }],
            ),
            # ---- 模拟 IMU 组件 ----
            ComposableNode(
                package='lifecycle_component',
                plugin='lifecycle_component::LifecycleImuPublisher',
                name='lifecycle_imu_publisher',
                parameters=[{
                    'imu_publish_rate_ms': 50,  # IMU 发布周期 50ms（20Hz）
                    # 异常模拟：发布 30 个样本后触发自动恢复（0=禁用）
                    'simulate_error_after_samples': 0,
                }],
            ),
            # ---- 图像取反组件（订阅者 + 发布者）----
            # 订阅 /lifecycle_image_publisher/image，取反后发布到 ~/image_inverted
            ComposableNode(
                package='lifecycle_component',
                plugin='lifecycle_component::LifecycleImageInverter',
                name='lifecycle_image_inverter',
                parameters=[{
                    'input_topic': '/lifecycle_image_publisher/image',
                }],
            ),
        ],
        output='screen',
    )

    # ------------------------------------------------------------------
    # 2. 创建 nav2_lifecycle_manager 节点统一管理生命周期
    #
    # lifecycle_manager 会：
    #   a) 等待 node_names 中各节点的 change_state 服务就绪
    #   b) 按顺序对每个节点执行 configure（unconfigured → inactive）
    #   c) 按顺序对每个节点执行 activate（inactive → active）
    #
    # node_names 的顺序决定了配置与激活的先后，保证依赖关系：
    #   图像发布者 → IMU 发布者 → 图像取反者
    # （图像取反者需要在图像发布者 activate 后才有数据可处理）
    #
    # bond_timeout=0.0：禁用 bond 心跳监控。nav2 的生命周期节点自带 bond 服务器，
    # 而本项目使用原生 rclcpp_lifecycle::LifecycleNode，没有 bond 服务器，
    # 因此必须禁用 bond，否则 lifecycle_manager 会误判节点已死亡。
    # ------------------------------------------------------------------
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager',
        output='screen',
        parameters=[{
            # 按启动顺序列出要管理的节点（全名含命名空间）
            'node_names': [
                '/lifecycle_image_publisher',
                '/lifecycle_imu_publisher',
                '/lifecycle_image_inverter',
            ],
            # autostart=true：launch 时自动执行 configure → activate
            'autostart': True,
            # 禁用 bond 心跳监控（本项目的生命周期节点无 bond 服务器）
            'bond_timeout': 0.0,
            # 禁用 bond 恢复重连尝试
            'attempt_respawn_reconnection': False,
        }],
    )

    # ------------------------------------------------------------------
    # 3. 时序控制：确保容器启动并加载组件后再启动 lifecycle_manager
    #
    # 虽然 lifecycle_manager 内部会等待 change_state 服务就绪，
    # 但为了日志清晰、避免服务发现竞争，延迟 1.5 秒启动 lifecycle_manager。
    # ------------------------------------------------------------------

    # 当容器进程启动时，打印提示
    on_container_start = RegisterEventHandler(
        OnProcessStart(
            target_action=container,
            on_start=[
                LogInfo(
                    msg='[launch] 组件容器已启动，1.5 秒后启动 lifecycle_manager '
                        '自动配置并激活所有组件...'),
            ],
        )
    )

    # 延迟 1.5 秒启动 lifecycle_manager，确保组件已加载到容器中
    start_lifecycle_manager = TimerAction(
        period=1.5,
        actions=[
            LogInfo(msg='[launch] 启动 nav2_lifecycle_manager，'
                        '将按顺序 configure → activate 所有组件...'),
            lifecycle_manager,
        ],
    )

    return LaunchDescription([
        container,
        on_container_start,
        start_lifecycle_manager,
    ])
