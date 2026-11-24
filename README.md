# Webots 视觉自动驾驶 Demo

基于 Webots + 阿克曼车辆的视觉自动驾驶 demo。当前完成 **M0：client/server 骨架与 TCP 直通链路**；感知与控制算法从 M1 开始接入。

## 目录

```text
client/
  webots.yaml                     # Webots R2025a 项目标记
  worlds/track.wbt                # M0 直道测试场景（M1 换成封闭环道）
  protos/                         # 本地化的 Car/AckermannVehicle/VehicleWheel/VehicleLights
  protos/VisionCar.proto          # 继承 Car，挂相机/GPS/IMU/Gyro
  controllers/autopilot/          # 20 Hz 取图 + TCP + Driver 执行 + 断连降级
  config/client.json
server/
  config.json
  src/main.py                     # TCP 服务、握手、日志、可选预览窗口
  src/protocol.py                 # 长度前缀协议（与 client 侧保持同步）
  src/pipeline.py                 # M0 直通：teleop -> 限幅控制
  src/safety.py
  src/teleop.py                   # 终端命令遥控
  src/logger.py                   # control.jsonl / latest.jpg / metrics.json
  tests/                          # 协议、速度单位、限幅、管线单测
docs/
  design.md                       # 方案设计
  prototypes/camera_smoke/        # 最小相机冒烟工程
```

## 运行

### 1. 启动 server

```bash
cd /Users/moks/Develop/git/webots/one
python3 server/src/main.py
```

可选参数：

- `--speed 2`：启动即给 2 m/s 目标速度（适合无 TTY 的自动化验证）。
- `--steer 0.05`：初始转向角（rad，正=右）。
- `--display`：用 OpenCV 窗口显示回传画面。
- `--no-preview`：不写 `latest.jpg`。

server 终端支持命令（需要 TTY）：

```text
start            # 目标速度 3 m/s
speed 2.0        # 目标速度 m/s
steer 0.1        # 转向角 rad，正=右
stop             # 目标速度 0、制动 1
status
q                # 退出
```

### 2. 启动 Webots

GUI 直接打开 `client/worlds/track.wbt`，或命令行：

```bash
export WEBOTS_HOME=/Applications/Webots.app/Contents
/Applications/Webots.app/Contents/MacOS/webots \
  --mode=realtime --stdout --stderr \
  client/worlds/track.wbt
```

> `--mode=fast` 只适合批量回归；M0 的 20 Hz 链路请用 `realtime`。
> 如果本机已有 Webots 实例占用默认端口，追加 `--port=1340`。

### 3. 观察

- client 终端（Webots 的 stdout）每秒输出链路状态：`link=up/down`、`fps`、`rtt`、车速、指令。
- server 终端每秒输出帧序号、server 处理时延、回传指令。
- `server/artifacts/run_<时间戳>/latest.jpg` 是最新回传画面（默认每 5 帧刷新）。
- `control.jsonl` 记录每帧输入/输出；正常退出时写 `metrics.json`。

## M0 已验证

- 640×480 @ 20 Hz 取图、JPEG 编码、TCP 往返：RTT 约 0.9–1.6 ms，server 处理 p50 ≈0.7–1.1 ms / p95 ≈1.0–1.5 ms。
- teleop 可起步/停车；车辆按阿克曼模型行驶。实测 2 m/s、转向 +0.1 rad 时横摆角速度约 -0.076 rad/s，与 `v·tan(δ)/L` 的 0.077 rad/s 一致。
- 杀掉 server：client 在约 1 s 内从 `degraded` 收敛到 `stop`（实测车速 2 m/s → 0）。
- server 重启：client 自动重连并恢复行驶；启动晚于 client 也能连上。
- `server/tests` 11 个单测覆盖协议编解码、两端协议一致性、速度单位换算、限幅与 M0 管线。

```bash
python3 -m unittest discover -s server/tests -v
```

## 已知事项

- 速度单位：协议、server、算法统一 **m/s**；Webots `vehicle.Driver` 的 `setCruisingSpeed/getCurrentSpeed` 使用 **km/h**，client 在边界换算（`units.py`，已有单测）。
- 车辆相机安装在车头（`translation 3.2 0 0.9`），俯仰 `rotation 0 1 0 0.20`；Webots 中该旋转为低头，视野约 0.20 rad。
- `VehicleWheel.proto` 是本地化副本，`tireAppearance` 改成了纯 `PBRAppearance`，避免依赖轮胎贴图。
- `track.wbt` 目前是 80 m 直道，M1 会换成带弯道的封闭环道，并加入车道检测 + Pure Pursuit。
