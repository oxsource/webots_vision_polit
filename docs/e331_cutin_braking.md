# E3.3.1 设计方案：雷达路径上的切入 + 前车急刹（1–4 s TTC）

- 状态：Archived v0.1（2026-11-27 归档；设计留档，未实施。初期目标验证通路——雷达融合/场景/审计——已达成）
- 日期：2026-11-27
- 前置：E3.3.0 动态跟车（`run_20261127-144402` 雷达基线）、雷达融合原型（`radar_fusion.md`）、感知契约（`perception.md`）、单目/雷达审计（`perception_audit.md`）
- 定位：**AEB 的纵向子集演示**。只做前向雷达可覆盖的切入与前车急刹，不做转向避让、不做行人/交通灯、不做轨迹预测。

## 1. 目标与非目标

### 1.1 目标

1. 两个脚本场景，把 **1–4 s TTC** 区间真正跑出来：
   - 前车急刹（同车道，雷达+相机融合，复用现有前车）；
   - 相邻车道车辆切入 ego 车道（先只有雷达轨迹，进入车道后相机补类别）。
2. 在雷达路径（`--follow --radar`）上增加一个 opt-in 的 TTC 制动决策：早于 E3.3.0 的间距律触发、按所需减速度分级制动、风险解除后释放回跟随。
3. 用真值只做评测：测量 1–4 s 区间的 TTC 误差、制动触发时延、最小间距、复起步；验证不引入相邻车道误刹车。
4. 保持旧基线：E3.1/E3.2/E3.3.0 及既有黄金回放在 `emergency.enabled=false` 时逐位不变。

### 1.2 非目标（明确边界）

- 不做转向/变道避让：单前视雷达没有后/侧覆盖，切入响应只能是纵向制动。
- 不做行人、交通灯、斑马线、轨迹预测（E3.3.2+）。
- 不宣称完整 AEB：无独立制动执行器、无冗余、无失效运行；执行链路仍是“server 决策 → client Driver”。
- 不新增真值输入：场景真值只进 `eval/` 与审计脚本。

## 2. 现状与证据（为什么现在做、还缺什么）

| 事实 | 数值 / 来源 |
| --- | --- |
| 融合距离（10–50 m） | MAE 0.15 m / p95 0.59 m，已达契约（≤0.5/≤1.0） |
| 融合距离率 | RMSE 0.31 m/s（契约 ≤0.3，处于边界） |
| TTC 4–10 s | MAE 0.43 s / p95 1.2 s（5 m/s）、0.38/1.35 s（3 m/s） |
| TTC 1–4 s | **无样本**（当前前车 3 s 缓减速，闭合速度低） |
| 雷达速度噪声 | 配置 0.05 m/s，对遥移前车实测 sd≈0.66 m/s，融合 EMA(α=0.3) 后 0.2–0.5 m/s |
| 雷达视野 | ±45.8°、1–80 m、遮挡开；相机类别只在 ~32 m 内（`obstacle.max_forward_m`） |
| 执行限速 | client `speed_rate_mps2=3.0` 对目标速度变化率限幅；制动强度 `brake∈[0,1]` 已支持，最大减速度未实测 |
| 现有跟停 | 间距律 + hold 在间距 ≤9 m 左右才全制动；ACC 上限加速度 1.2 m/s²，急刹场景不够早 |

结论：

- 感知纵向量够用，**1–4 s 区间的 TTC 误差与场景缺失是主要空白**；
- 决策缺“按 TTC/所需减速度提前制动”的层，现有间距律只能覆盖舒适减速；
- 执行端最大减速度未知，**必须先实测**再定阈值，不能拍脑袋。

## 3. 验收指标

### 3.1 感知（1–4 s 区间）

- 场景内每个 run 至少 40 帧真值 TTC ∈ [1, 4) s 且仍在闭合；[1,2) 与 [2,4) 各 ≥ 10 帧。
- TTC 误差（融合估计 − 真值）：
  - [2,4) s：p95 ≤ 0.2 s（契约目标）；
  - [1,2) s：先测量并如实报告。若传感器噪声（距离率 RMSE 0.31 m/s）使 p95 > 0.2 s，给出原因与改法（自适应 EMA / 距离历史斜率），**不得直接改口径**。
- 切入期间 radar-only 轨迹的横向误差（对真值）p95 ≤ 0.5 m，用于路径门控。
- E3.3.0 雷达跟车 run 上，相邻车道车辆产生 **0 次** emergency 触发（无 false brake）。

### 3.2 决策/闭环

| 指标 | 目标 |
| --- | --- |
| 制动触发 | 真值 TTC 首次 < 4 s 后 ≤ 0.2 s 内出现 brake > 0 |
| 最小真值间距 | ≥ 3 m（rear-face along-path），无接触 |
| 停车后保持 | 威胁仍在路径内时保持制动，不蠕行 |
| 释放/复起步 | 威胁离开路径或 TTC > 释放阈值持续 0.5 s 后回到跟随/停车律 |
| 越界 | `off_road_frames = 0`；`off_lane` 不作判据（切入会压线） |
| 回放 | 新场景 400 帧 record-all 回放 0.000000；旧黄金 `141340`/`144402` 不变 |

## 4. 场景设计

两个独立世界（避免雷达遮挡与真值耦合；单世界单 actor 在前方同方位时，近车会遮挡远车）：

### 4.1 前车急刹 `e331_lead_brake.json` → `track_lead_brake.wbt`

- 前车：lane 0，s0≈20 m，4.0 m/s 巡航；t=8 s 起 8 m/s² 减速到 0（时长 0.5 s），t=14 s 保持 0，t=15 s 起 2.0 m/s 再起步。
- ego：5 m/s 跟随（ACC 稳态间距约 17.5 m）；t≈8.5 s 后闭合速度升到 ~5 m/s，真值 TTC 从 >10 s 穿过 4→1 s 区间。
- 验收：TTC 1–4 s 帧数；最小间距；制动提前于 hold；停车保持后随前车复起步。

### 4.2 切入 `e331_cutin.json` → `track_cutin.wbt`

- 切入车：起始 lane 1（左），s0≈20 m，4.5 m/s；t=8 s 起用 1.2 s 平滑（smoothstep）横移到 lane 0；t=9.5 s 起 1.0 s 内减速到 1.0 m/s（制造闭合），t=14 s 加速到 4.0 m/s 离开。
- ego：6 m/s；切入完成时沿路间距 ≈12 m、闭合 ≈1.5 m/s → 减速后闭合升到 ~5 m/s，真值 TTC 落入 1–3 s。
- 切入车颜色/包围盒复用现有前车 actor 模板（相机可分类）；车道横移期间只有雷达轨迹（radar-only），进入车道后相机融合补类别。
- 验收：切入检测时延（首次 trusted radar track 在路径内）、TTC 1–4 s 帧数、误刹车 0（在上一世界/E3.3.0 世界验证）、停/复起步。

### 4.3 actor 控制器扩展（仅场景）

`client/controllers/lead_car/lead_car.py` 增加第 5 个可选参数 `lane_profile`（`t:lane,...`，连续插值）：

- 车道中心用连续 lane offset 计算：`offset = lane_width·(lane_c − (n−1)/2)`，位置 `(x − offset·sinψ, y + offset·cosψ)`（与 `Track.lane_pose` 同一公式，只是 lane_c 连续）；
- 横向用 smoothstep 过渡；航向按 `yaw_track + atan2(lateral_rate, speed)` 计算，保证雷达方位角/相机横向可见；
- 无 `lane_profile` 时行为与现有完全一致（E3.3.0 世界不受影响）；
- 期望横移率 ~2.9 m/s、时 1.2 s（设计值，生成后用真值审计核对）。

真值重建：审计脚本按同一份 scenario 规格（速度线性插值 + 车道 smoothstep）离线积分，与在线 actor 逐帧一致；不从 server 侧读取 actor 姿态。

## 5. 感知改动（最小）

1. **radar-only 轨迹确认**：切入威胁进入路径门控后需连续 N 帧（默认 3 帧 / 0.15 s）才允许触发决策，抗单帧鬼影；`radar.coast_s` 维持 0.3 s。
2. **轨迹切换平滑**：radar-only（id≥10000）与相机轨迹融合后 id 会变；emergency 不绑定 id，按“最近在路径内、带 `sigma_rate` 的 track”选威胁，并允许 0.2 s 的位置连续交接。
3. **切入横向门控**：路径判定用现有 `obstacle_in_path` + 收紧的横向余量（切入专用，默认 lane_half + 0.0 m，可配）；弯道上 20 m 外车道模型外推误差大，因此**只有横向已进车道才算威胁**，避免把相邻车道直行车当切入。
4. **TTC 只认 sensor-backed**：`sigma_rate is not None`（fusion/radar），单目轨迹不进入 emergency；TTC 用 `closing = −range_rate`、`ttc = gap / closing`，`closing ≤ 0.5 m/s` 不报 TTC。
5. 不新增传感器、不改雷达几何常量；距离率 EMA 沿用 α=0.3，若 1–2 s 区间误差不达标，再评估自适应 α（有数据再加，不预先调参）。

## 6. 决策层：新增 `decision/emergency.py`

### 6.1 接口

```python
@dataclass
class EmergencyPlan:
    active: bool = False
    stop: bool = False          # 目标速度 0
    brake: float = 0.0          # 0..1
    threat: TrackedObstacle | None = None
    reason: str = ""
    debug: dict = field(default_factory=dict)

class TtcBrakeGovernor:
    def reset(self) -> None: ...
    def update(self, tracks, lane, lane_width, ego_speed, now) -> EmergencyPlan: ...
```

### 6.2 判据（物理量，不直接写死 TTC 阈值）

- `gap = threat.forward`，`closing = −threat.range_rate`；
- 按“前车保持当前速度”所需减速度：`a_req = closing² / (2·max(gap − gap_floor, ε))`；
- 状态机：
  - `monitor`：`a_req ≤ comfort_decel`（默认 2.0 m/s²）→ 不干预，跟随器负责；
  - `braking`：`a_req > comfort_decel` 或 `ttc < ttc_warn`（默认 4 s）→ `stop=true`，`brake = clamp(a_req / a_max, brake_min, 1)`；`ttc < ttc_full`（默认 1.0 s）强制 `brake=1`；
  - `holding`：ego 近停且威胁仍在路径内（`gap ≤ hold_gap`）→ 保持制动；
  - 释放：威胁离开路径 5 帧，或 `closing < 0`（远离）且 TTC > `ttc_release`（默认 5 s）持续 `release_hold_s`（0.5 s）→ 回 `monitor`。
- 迟滞：进入用 `ttc_warn`/`a_req`，退出必须同时满足远离与 TTC 释放阈值，避免阈值抖动。
- `a_max` 来自实测（见 §7），不在代码里写死；`gap_floor` 默认 3 m（目标最小间距的制动余量）。

### 6.3 与跟随器/静态门控的仲裁

- 只在 `following_enabled and radar_enabled and emergency.enabled` 时启用；与 `--avoid` 互斥。
- pipeline：`target = min(follow_cap, emergency.cap)`；`brake = max(policy_brake, emergency.brake)`；emergency 触发时 `mode="emergency"`。
- 不触碰 E3.1 的 `obstacle_gate` 锁存与 E3.3.0 的 `hold/resume`；跟随器仍每帧计算，释放后无扰动接管。
- 威胁选取：最近的在路径内、`sigma_rate` 非空、`missed_s` 未超时、横向已进车道的轨迹。

## 7. 执行链路与“先测量”

1. **E3.3.1.0 实测执行能力**：直道 5 m/s，开环下发 `brake∈{0.3,0.6,1.0}` + 目标 0，记录 GPS 减速度；
   - 若 max decel < 4 m/s²，client 端在 `brake ≥ emergency_threshold` 时**旁路目标速度速率限幅**（`speed_rate_mps2` 只约束舒适指令）；
   - 不改 `VisionCar.proto` 物理（避免动 E3.3.0 基线），除非实测不足且旁路无效；
   - 实测值写入 config `emergency.a_max_mps2` 与文档，不写进代码常量。
2. Webots `Driver` 的 `setBrakeIntensity` 与 `setCruisingSpeed(0)` 的叠加效果以实测为准；分级制动的映射 `brake → decel` 用同一组实测插值。

## 8. 配置与开关

`server/config.json` 新增（默认全关，旧行为不变）：

```json
"emergency": {
  "enabled": false,
  "comfort_decel_mps2": 2.0,
  "gap_floor_m": 3.0,
  "ttc_warn_s": 4.0,
  "ttc_full_s": 1.0,
  "ttc_release_s": 5.0,
  "release_hold_s": 0.5,
  "hold_gap_m": 9.0,
  "confirm_frames": 3,
  "brake_min": 0.2,
  "a_max_mps2": null,
  "path_margin_m": 0.0,
  "track_handoff_s": 0.2
}
```

- CLI：`--emergency`（隐含要求 `--follow --radar`，与 `--avoid` 互斥）；`a_max_mps2=null` 时未实测则拒绝启用（fail-fast，避免拍脑袋制动）。
- 场景世界与 flag 解耦：同一 `--emergency` 可用于任意 follow 世界；新世界通过 `gen-cutin/gen-brake` 生成。
- `Makefile`：`gen-brake`、`gen-cutin`、`smoke-brake`、`smoke-cutin`、`regression-brake`、`regression-cutin`、`demo-brake`、`demo-cutin`；smoke 带 `--max-sim-seconds` 固定窗口。

## 9. 日志、指标与审计

- trace `debug.emergency`：`state/reason/gap/closing/ttc/req_decel/brake/threat source/id`；
- `metrics.json` 新增 `emergency` 块：触发次数、制动帧数、最小估计 TTC、最小间距（跟随器已有）、最大减速度、释放次数；
- `perception_audit.py` 扩展：
  - `--scenario <scenario.json>`：按场景规格重建 actor 真值（含车道横移）；
  - 1–4 s TTC 分带误差、切入期间 radar-only 横向误差、威胁漏检帧；
  - 制动响应：真值 TTC 首次 < 4 s → brake>0 的时延、减速度曲线、最小间距；
- 真值只在审计/评测读取；trace 不新增真值字段。

## 10. 测试计划

| 层级 | 用例 |
| --- | --- |
| 单元 | TTC/所需减速度公式、状态机进入/保持/释放迟滞、单目轨迹被排除、radar-only 确认帧、id 交接平滑、相邻车道不触发、a_max 未配置时 fail-fast |
| 管线 | stub 雷达 targets（切入/急刹）→ emergency stop + brake；释放后跟随器接管；`--follow --radar` 无 emergency 时行为不变 |
| actor/场景 | lane_profile 插值与真值重建一致（单元） |
| smoke | `smoke-brake`、`smoke-cutin`：≥1 次紧急制动、真值 TTC 1–4 s 帧数达标、最小间距 ≥3 m、off_road 0、停/复起步 |
| 回归 | 新场景 record-all 回放 0.000000；旧黄金 141340/144402 0.000000；E3.3.0 世界 emergency 关闭时 smoke 不变 |
| 审计 | 1–4 s 分带 TTC 误差、切入横向误差、无 false brake |

## 11. 里程碑（评审后实施）

| 阶段 | 内容 | 产出/闸门 | 估时 |
| --- | --- | --- | --- |
| E3.3.1.0 | actor 车道扩展 + 两个场景 + 审计扩展；**不改 ego 行为** | 1–4 s 帧数与 TTC 误差首次实测；执行减速度实测表 | 1 天 |
| E3.3.1.1 | `decision/emergency.py` + `--emergency` + client 旁路（若需要） | `smoke-brake` 通过；单测；旧基线不变 | 1 天 |
| E3.3.1.2 | 切入感知加固（确认/门控/id 交接） | `smoke-cutin` 通过；无 false brake | 1 天 |
| E3.3.1.3 | 验收数据、文档、黄金 | 验收表 + `perception.md` 状态更新 | 0.5 天 |

## 12. 风险与待确认

1. **1–2 s 区间的 TTC 精度受传感器噪声限制**：距离率 RMSE 0.31 m/s 在 1 s TTC 附近对应 ~0.2 s 误差量级；先测，再决定是否做自适应滤波，不预先改口径。
2. **执行减速度未知**：client 目标速度限幅 3 m/s²；若制动强度不足以提供 4–6 m/s²，需要旁路限幅（只影响 emergency 帧）。需确认可接受。
3. **actor 是运动学移动**（Supervisor 直写位姿），横向切入的雷达距离率噪声可能高于直线（实测前车 sd 0.66）；确认接受“以实测噪声设计、必要时加确认帧”的路线。
4. **单前视雷达遮挡**：同车道两车同时存在会互相遮挡；本阶段每个世界只放一个 actor，不做多目标。
5. **待你拍板**：
   - 场景拆分（急刹、切入各一个世界）是否认可，还是希望再加一个组合世界；
   - 分级制动（按所需减速度）vs 直接全力制动；
   - emergency 帧旁路 client 速度限幅是否可接受；
   - 行人/交通灯确认继续留在 E3.3.2。
