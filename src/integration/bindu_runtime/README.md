# bindu_runtime

把 Bindu 的执行器、设备和可选能力装配成 ROS 2 节点。机器人包提供本体、通道映射和现场配方。[节点入口](setup.py) · [启动文件](launch/)

## 独立接入算法和设备

| 任务 | 从哪里接入 |
|---|---|
| 加控制算法 | 在自己的 ROS 包创建 `ExecutionClient(node, profile=profile, runtime_mode=mode)`。读取 `execution/state`，用 `client.leases` 申请、续租资源，用 `client.submit` 提交目标。[客户端](bindu_runtime/execution_client.py) |
| 换任务策略 | 实现 `async plan(profile, group, start, target)`，在 `strategy_providers` 里登记，例如 `{"pick":"my_pkg.planner:Planner"}`。[策略示例](../../capabilities/bindu_planning/bindu_planning/simulated.py) |
| 换模拟设备 | 用 `joint_group_providers` 注册关节组驱动，用 `base_driver_provider` 选择底盘。纯底盘 profile 声明 `base_velocity`，`groups` 和 `limits` 填 `{}`。[设备装配](bindu_runtime/device_assembly.py) |

控制源收尾时用原租约通过 `client.control` 请求 `stop`，等同一执行实例、任务和命令的终态，再释放仍持有的租约。[执行契约](../../../动作执行契约.md#6-执行状态与停止)

## 配置目录

`robot_config` 指向本体文件，选择模型和执行 profile。部署配置选择启动项与后端。可用 `ros2 run bindu_runtime check_robot <配置文件>` 离线检查本体。[本体示例](config/robots/) · [部署示例](config/deployments/) · [G1 仿真](launch/g1_sim.launch.py) · [Snowbot 现场运行](https://github.com/WXB1870/snowbot#现场运行)

## 编译与运行

从已加载 ROS 2 的仓库根目录构建。只运行执行层时，在解析依赖、构建和启动的终端使用同一个 `BINDU_EXECUTION_ONLY` 设置。

```bash
export BINDU_EXECUTION_ONLY=1
colcon build --base-paths src --packages-up-to bindu_runtime
source install/local_setup.bash
ros2 run bindu_runtime execution --ros-args -p runtime_mode:=simulation
```

### 依赖准备

完整任务仿真中，`skeleton.launch.py` 默认一并启动记录器。构建完整环境时取消 `BINDU_EXECUTION_ONLY`，加载与 ROS 的 Python ABI 匹配的数值库。[数值依赖](../../capabilities/bindu_bimanual_qp/README.md#数值依赖) · [任务仿真](../../tasks/bindu_tasks/README.md#编译与运行) · [历史 G1 验证与旧四节点配方](https://github.com/WXB1870/bindu/blob/32f4601e71e1aa2840766b341c537e763ef9c2d6/src/integration/bindu_runtime/README.md#运行与专项验证)
