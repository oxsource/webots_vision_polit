# SR 行车环境渲染：初步可行性分析

- 分支：`feat/sr-road-reconstruction`
- 状态：可行性分析 + **F0/F1 已实现并验证**（three.js 主路径）
- 日期：2026-11-27
- 决策：**three.js 负责 SR 主渲染；Rerun 仅作离线 Debug 数据视图**（不承担 SR 画面与量产 HMI）
- 输入：Webots 相机 + 雷达（现有感知/跟踪/决策输出），three.js 场景渲染，Kit Cidade Low Poly 低模城市资产

> **渲染器无关的约束见 [sr_render_contract.md](sr_render_contract.md)**：坐标/单位、`scene.json` 字段语义、几何规则 G1–G6、视觉规则 V1–V6、性能预算与 Filament 移植待验证项。本文档记录"为什么这么选"，契约记录"换实现时什么不能变"。

## 0. 需求解读

**已确认（2026-11-27，用户口径）**：SR = 车载 HMI 式周边环境渲染——把感知输出变成可看的 3D 周边画面（自车、道路/车道、目标、雷达点、相机画面），属于**展示/交互层**，不是摄影测量的稠密几何重建，也不是量产 HMI 运行时。

边界先说明：

- **能做**：离线/近实时的 HMI 风格场景（数字孪生风格）、感知调试界面、数据一致性检查。
- **不能宣称**：从单目+前向雷达恢复稠密 3D 几何；Rerun 是原型/调试工具，量产 HMI 需移植到游戏引擎。
- 真值边界不变：场景真值只进评测/渲染脚手架，不回灌感知、规划、控制。

### 0.1 HMI 呈现契约（展示态与研发态分离）

HMI 的目标是“一眼看懂”，不是“看到所有中间量”。因此固定两套视图，互不混用：

| 视图 | 用途 | 内容 | 视角 |
| --- | --- | --- | --- |
| `SR`（展示态） | 演示/HMI 原型 | 自车、道路/车道、目标框（类别色）、雷达点（距离率色）、覆盖扇区、少量 HUD（速度/模式/间距） | **固定**第三人称追尾或俯视，自车居中，切换可复现 |
| `Debug`（研发态） | 调参/核对 | 相机原始画面、e/ψ/κ、track/obstacle id 与 source、TTC、时序曲线、雷达 FOV 楔形 | 自由视角 |

展示态的硬要求：

1. **覆盖诚实**：3D 场景只画前相机 ±34°、雷达 ±45.8° 的观测扇区；后/侧方向画“历史轨迹/未知”而不是虚构目标。SR 不宣称 360° 3D 目标感知；右下角 `surround` 是四路相机地面 BEV，只补地面覆盖。
2. **视觉稳定**：固定 entity path、固定颜色/尺寸；目标出现/消失做短暂滞回，避免闪烁；自车姿态平滑，追尾相机固定阻尼。
3. **刷新节奏**：数据 20 Hz；回放 ≥20 Hz 不掉帧；不因 Rerun 重绘抖动。
4. **零调试噪声**：展示态不出现 id、sigma、debug 文本；这些只在 `Debug` 视图。
5. **可复现**：同一 run 导出两次，视角、资产布点、颜色一致（固定种子）。
6. **姿态口径**：`gps/yaw` 作为“仿真定位”只用于渲染脚手架，界面注明；不进入控制。

其中 **座舱局部**（V3）：行车视图只画自车附近（前 80 m / 后 40 m）的路面和环境，窗口外由雾淡出；完整路径不塞进行车视图，另用 `R` 的“全路径演示”一次性展示整条重建路面。

这 6 条的可执行版本（V1–V6，含阈值与实现要点）在 [sr_render_contract.md §5](sr_render_contract.md#5-视觉规则hmi-呈现契约)。

**BEV 回放（2026-12-01）**：viewer 右下角叠放 `frame.surround`（四路相机地面环视 BEV，`SR_OVERLAY_EVERY=2` 约 10 Hz），并叠加 `frame.bev` 的车道模型；前相机仍负责车道检测，左/右/后相机只补地面覆盖。`surround` 不参与 3D 几何。

**广角测试（2026-12-01）**：`VisionCar.proto` 的 `fieldOfView` 1.2 → 1.6、server `camera.fov` 同步复录；第一个弯仍进左车道（真值 `e` 0 → 3.7，弯中 κ 只有 −0.012）。根因是车道模型在弯中滑到左车道（`e` → −3.0），控制跟着走，不是 FOV 不足；已回退 1.2。下一步应限制车道模型/控制的跨道漂移（连续 `e` 门限，或把车道锚定在起步车道），而不是继续加广角。

## 1. 现有数据够不够

一次雷达跟车运行（`run_20261127-144402`，29 s，1889 帧 trace、400 张 JPEG）已经包含渲染所需的全部通道：

| 通道 | 内容 | 频率/规模 |
| --- | --- | --- |
| 相机 | 前 1280×960 + 左/右/后 640×480，JPEG（默认每 20 帧存前相机，`--record-all` 每帧） | 20 Hz 采集；四路帧装在同一个 payload，`header.cameras` 给偏移 |
| 雷达 | `radar_raw.targets`：`[distance, speed, azimuth, power]`，≤12 目标 | 20 Hz |
| 自车运动 | `gps [x,y,z]`、`yaw`、`yaw_rate`、`client_v`、`client_steer` | 每帧 |
| 车道 | `debug.e/psi/kappa`、`ego_lane`、`path_offset` | 每帧 |
| 障碍/跟踪 | `debug.obstacles`、`debug.tracks`（id/kind/forward/lateral/width/source/sigma/range_rate）、`leader` | 每帧 |
| 决策 | `control.mode/steer/speed/brake/confidence`、`following`、`avoidance` | 每帧 |
| 评测 | `gt`（s/e/laps/off_road）、`metrics.json` | 每帧/每次运行 |

结论：**数据面无缺口**。渲染器不需要改 client/server 协议；离线工具读 `control.jsonl` + `frames/` 即可。线上模式可选，另行 flag-gated。

## 2. 组件可行性

### 2.1 three.js（SR 主渲染器）

- 定位：WebGL/WebGPU 场景库，浏览器/Electron/车机 WebView 都能跑；MIT 许可；glTF/GLB 原生加载（`GLTFLoader`）。
- 直接满足 HMI 观感所需：PBR 材质、平行光/环境光、阴影、天空盒/雾、DOM 叠加 HUD、固定相机与插值、截图/录屏。
- 工程形态：单页 `viewer_three/`（`index.html` + ES module），不强制 Node 构建；three.js 与加载器**按版本 vendored 到本地**，保持离线可复现（当前 `three@0.187.0`，MIT）。
- 性能：129 个低模、几百个 `InstancedMesh` 实例、20 Hz 数据插值到 60 fps，属于轻负载；目标普通笔记本集显即可。
- 限制：不是车规引擎；正式量产 HMI 若要求原生 Android/PBR 功耗/启动时间，再评估 Filament/Unity 移植，场景数据契约不变。

### 2.2 Rerun（Debug 数据视图，不承担 SR）

- SDK：`rerun-sdk 0.44.0` 在 PyPI 提供 `cp311-abi3` 的 macOS arm64 wheel，当前 Python 3.14 可直接用（abi3 向前兼容）；本机尚未安装，Homebrew Python 受 PEP 668 管理，需 venv 或独立环境。
- 3D 能力：
  - `Asset3D` 直接加载 `.gltf/.glb/.obj/.stl`；同一实体上叠加 `InstancePoses3D` 可对同一个网格做多实例绘制（官方文档明确）。
  - `Mesh3D`/`LineStrips3D`/`Points3D`/`Boxes3D` 覆盖道路网格、车道线、雷达点、目标框。
  - `Pinhole` + `Image` 可以把相机画面投影到 3D 视锥/像平面。
  - Blueprint 可固定布局：3D 主视图 + 相机 2D + TTC/间距时序 + 文本面板。
  - 时间轴原生支持多速率数据；可导出 `.rrd` 离线回放，也可 SDK 直连 viewer。
- 用途边界：**只读 trace 原文做核对**（id/source/sigma/真值叠加/时序），不参与 SR 画面；平面着色、无阴影/天空盒，不作为 HMI 渲染器。

### 2.3 Kit Cidade Low Poly 资产

- 仓库：`kayquer/kit-cidade-lowpoly`，**CC0 1.0**（可商用、无署名义务），129 个 glTF/GLB。
- 规格：单模型 ≤1500 三角形、≤150 KB；无贴图、纯色 PBR；Y-up、模型朝 `-Z`（glTF 约定）。
- 内容：住宅/商业/公共服务/工业、**模块化道路与地形 2×2 tile**（12+9 个）、车辆 10、街道家具 20、树木 7、滨水 6。
- 尺度：1 lot = 2×2 单位；道路 tile 路面宽 1.3 单位（单车道尺度）；属于“玩具比例”。
- 适配方式：不要把它的路面直接铺到 8 m 双车道上；**道路用我们自己的几何按真实尺度生成**（车道 4 m、双车道 8 m），Kit 只提供建筑、树木、街具、地形；建筑按 3× 左右缩放到 lot≈6 m。坐标需要做一次统一变换（见 2.4）。
- 许可风险低；但仓库资产不应纳入版本库，下载到 `assets/`（gitignore），保留 LICENSE。

### 2.4 坐标与尺度

- Webots / ego：X 前、Y 左、Z 上（右手系）。
- three.js：默认 Y-up，但可设 `camera.up = (0,0,1)` 直接在 **Webots 世界系**（X/Y 地面、Z 上）里渲染，避免引入转换误差；自车、雷达点、目标框全部用世界系 + `yaw` 旋转到世界。
- Rerun（Debug）：可设 `ViewCoordinates.RIGHT_HAND_Z_UP`；如与 three.js 共用世界坐标，导出时做 `(x_r, y_r, z_r) = (-y_w, x_w, z_w)` 的纯旋转即可。
- glTF 资产：Y-up、面朝 -Z；在“资产根”上做一次固定旋转 + 缩放，**先用一个标定场景实测**再固化常量，不写死进渲染代码。
- 已知坑：`Asset3D` + `InstancePoses3D` 的多实例以官方文档为准；three.js 用 `InstancedMesh`，首次接入先用 1 个 glb × 多个位姿验证。

## 3. 技术方案

### 3.1 数据流（渲染器中立）

```
control.jsonl + frames/ ──► tools/sr_scene_export.py ──► viewer_three/data/<run>/scene.json
        │                                              └► frames/（被引用的 JPEG 拷贝）
        │
        └── 同一 trace：tools/rerun_export.py（可选，Debug）──► run.rrd

viewer_three/（three.js，SR 主视图）         rerun viewer（Debug：3D/2D/时序/真值叠加）
```

关键：`scene.json` 只含**中立场景语义**（世界坐标、车道/道路几何、目标框、雷达点、自车轨迹、资产位姿、HUD 字段），不含任何渲染器 API；three.js 和 Rerun 都只是消费者。

### 3.2 场景内容（由易到难）

1. **自车与轨迹**：`gps+yaw` 画车体框与历史轨迹（Webots GPS 是仿真定位真值；仅作为“仿真定位/渲染脚手架”，回灌控制禁止）。
2. **道路与车道**：两档：
   - `map`（F0/F1 已实现路面/路肩/边界/中心线）：用 `track/track.json` 生成环道网格（8 m 路面 + 路肩），与真实世界一致；
   - `sensor`（F1 已叠加车道带）：用逐帧 `e/psi/kappa` 生成前方 ~30 m 的车道带，随时间更新，展示单目感知的实际覆盖与抖动。
3. **雷达点**：`radar_raw` 经生产常量（`RadarFusion.to_ego`）转 ego 坐标，落在地面稍上方，按距离率着色；显示 FOV 楔形。
4. **目标框**：`debug.obstacles`（单目）与 `debug.tracks`（融合/radar-only）分别着色；标签带 source、id、TTC。
5. **相机**：SR 里只做小窗 PIP（原始画面，默认每 20 帧刷新）；Rerun Debug 里做完整 2D 面板/像平面/视锥。
6. **城市资产**：沿道路两侧确定性布点（固定种子）：建筑/树木/街具/地形；three.js 用 `InstancedMesh` 控制 draw call；自车前方 60–100 m 内可见即可。
7. **HUD**：SR 只放速度/模式/目标间距；id/source/sigma/TTC 曲线只在 Rerun Debug。

### 3.3 两种接入方式

- **离线导出（先做）**：`tools/sr_scene_export.py --run <dir>` 生成 `scene.json` + 帧，`viewer_three/` 静态页面回放。零运行时风险、可复现、可用历史 run 和黄金回放。
- **在线直连（可选，后做）**：server `--sr`；后台线程 + 有界队列（丢帧不阻塞），10–20 Hz 抽样，输出同格式场景流。必须测 `pipeline` p95 不退化、黄金回放不变，否则只保留离线。
- Rerun Debug 导出（可选，半天）：同一 run 直接读 trace 原文，供调参与场景层核对，不进入 SR 交付物。

## 4. 可行性判断

| 项 | 判断 | 依据/风险 |
| --- | --- | --- |
| 数据完备性（相机/雷达/跟踪/姿态） | **高** | 现有 trace 全都有；离线即可 |
| three.js 主渲染（HMI 观感、glTF、固定视角） | **高** | MIT、无构建单页、`InstancedMesh`、PBR/阴影/天空盒；需本地 vendor 固定版本 |
| 场景流解耦（scene.json 中立格式） | **高** | 导出器一次实现，three.js/Rerun/Filament 均可消费 |
| Rerun Debug（trace 原文/时序/真值叠加） | **高** | 0.44 abi3 wheel 适配 Py3.14；Asset3D/InstancePoses3D/Mesh3D/Points3D 齐全 |
| 低模城市资产 | **高** | CC0、129 glb、≤150 KB/≤1500 tri；需缩放/坐标适配 |
| 道路/车道可视化 | **高** | 车道模型与 `track.json` 都有；map 模式零风险 |
| 雷达点/目标框可视化 | **高** | 数据已在 trace，转换常量已标定 |
| 相机 PIP / Debug 像平面 | **高** | PIP 直接贴 JPEG；Debug 像平面用 Rerun Pinhole |
| “感知驱动”道路重建（不靠地图） | **中** | 30 m 前向可用；全环道依赖 map 或长时间累积；弯道/遮挡有断带 |
| 稠密 3D 重建（NeRF/点云级） | **低** | 单目无深度、雷达仅前向 2.5D 稀疏点；需要深度相机/ML 深度，超出当前“无 ML”边界 |
| 量产 HMI/真实感渲染 | **中** | three.js 可先跑 WebView/Electron 原型；原生 Android 量产可评估 Filament/Unity，场景契约不变 |
| HMI 视觉稳定（20 Hz、无闪烁、固定视角） | **中高** | 需要固定 entity path、类别色、出现滞回、相机阻尼；在 F2 验收 |
| 在线直连且不影响控制 | **中高** | 后台队列可行，必须实测 p95 与黄金回放 |

综合：**离线 SR 风格可视化可行性高**，1–2 天可出可看原型；“传感器稠密重建”不可行；在线直连作为第二阶段可选。

## 5. 里程碑（若继续）

| 阶段 | 内容 | 验收 | 估时 |
| --- | --- | --- | --- |
| F0（已完成） | `sr_scene_export.py`：trace → `scene.json`（自车/轨迹、雷达点、目标框、道路面/边界/中心线、HUD）；`viewer_three/`（固定追尾/俯视、播放/暂停/步进） | 历史 run 浏览器回放、无 console 错误；SR 视图固定；不碰控制链路 | 0.5–1 天 |
| F1（已完成） | 覆盖扇区（相机/雷达）+ 路肩与车道标线细化 + `sensor` 车道带（`e/ψ/κ`，可开关）；越肩追尾视角 | 与 `track.json` 几何一致；SR 只显示观测扇区；浏览器回放无 console 错误 | 1 天 |
| F2a（已完成，2026-11-30） | Kit 资产落地 + **道路改为感知重建**（`--road sensor` 默认，去掉 `track.json` 依赖） | 重建道路闭合、覆盖连续、偏差可量化；map 模式保留对照 | 1 天 |
| F2b（已完成，2026-11-30） | 路面横断面扫掠 + Kit 资产布点（导出器出 `static.props`，渲染器只摆 InstancedMesh） | 路面 10,516 三角形、站位路宽恒 3.500 m；36 项街景 / 15 个模型 | 1 天 |
| F3 | Rerun Debug 导出；目标框朝向改用感知航向 | Debug 时序与 SR 对齐 | 0.5–1 天 |
| F4（可选） | 在线 `--sr` 后台场景流 | p95 不退化、黄金回放不变 | 1 天 |

### 5.1 进展与交接（2026-11-27）

- 分支 `feat/sr-road-reconstruction`；F0 提交 `10cbf57`（`feat: add SR HMI scene export and three.js viewer (F0)`），F1 随本提交引入。
- 已落地：
  - `server/tools/sr_scene_export.py`：trace → `scene.json`（世界系自车/轨迹、map 路面/路肩/边界/虚线中心线、`meta.sensors`、逐帧 `lane{e,psi,kappa,valid,confidence}`、雷达世界点、融合/radar-only 目标框、HUD、帧拷贝、`--stride`）。
  - `viewer_three/`：three@0.187.0 本地 vendored（MIT），无构建；固定追尾（越肩）/俯视视角、20 Hz 插值回放、覆盖扇区、感知车道带（`L` 开关）、目标框、雷达点、相机/四路环视 BEV PIP、HUD、单帧步进；`window.__sr` 供调试。
  - `make sr-export|sr-view|sr-demo`；`viewer_three/data/` 与 `assets/` gitignored。
  - 测试：`test_sr_scene_export.py`（坐标换算/雷达世界点/路肩/车道字段/帧拷贝/stride），全套 138 通过。
- 验证：雷达 `run_20261127-144402`（1889 采样、400 图、scene 1.07 MB）与单目 `run_20261127-141340` 浏览器回放；追尾/俯视截图正常；无 console 错误；未触碰 server/控制链路与黄金回放。
- 复现：

```bash
make sr-export SR_RUN=server/artifacts/run_20261127-144402
make sr-view   SR_RUN=server/artifacts/run_20261127-144402
# http://localhost:8000/?scene=data/<run>/scene.json
```

- 下一步 F2 清单：
  1. ~~取资产子集到 `assets/`~~ **已完成（2026-11-30）**：`tools/fetch_kit_assets.py` 固定上游 commit `d9de7e2`，落地 49 个 glb / 2.30 MB / 35,458 三角形（`veiculos` 10、`residencial` 5、`comercial` 8、`publicos` 12、`industrial` 4、`vegetacao` 4、信号灯+路牌+路灯 6），只读 `catalogo.json` 做校验，`assets/kit-cidade-lowpoly/SOURCE.md` 记来源/许可/实测尺寸。两个缺口待决：**kit 无交通锥**（129 个模型里没有，仅 `publicos/bombeiros` 内嵌不可拆）；**路牌只有 `placa_pare`（空白八边形）与 `placa_educativa`（木质提示板）**，无限速/警告/车道控制牌。
  2. 先拿 1 个 GLB 校准：glTF Y-up、front `-Z` → 世界 Z-up 的固定旋转 + ~3× 玩具比例缩放（常量进导出器/查看器配置，不写死在布点逻辑）；实测 49 个模型全部单节点、无节点变换，故一次全局旋转成立，但**缩放必须按类别分表**——`carro` 长 0.92 单位，按 3× 只有 2.76 m，按 4.5 m 需 ~4.9×（车宽随之变 2.35 m，kit 车辆偏宽）；
  3. 用固定种子沿 `track.json` 两侧确定性布点，`InstancedMesh` 控制 draw call；
  4. 加天空/雾/光照与类别色，验收 ≥20 Hz 回放、无闪烁、同 run 两次导出一致；
  5. 文档与验收数据更新（F2 行、README 边界）。

### 5.2 道路改为感知重建（2026-11-30）

**需求变更**：F1 的 `static.road_*` 直接由 `Track.load()` 读 `track/track.json` 生成，一次性画出完整环道，跟自车开过哪里无关——看上去就像"预先同步了地图"。要求改成道路由感知生成、不依赖具体道路。

先确认泄漏范围：`perception/lanes.py` 只做 BEV 白线检测 + 二次拟合，服务端对 `track.json` 的唯一引用是 `eval/track.py`（评测），**感知链路本身没有 map 泄漏**；问题只在导出器的 `Centerline`。

**实现**（`server/tools/sr_scene_export.py`）：

1. `TracedRoad`：逐帧把车道模型从 `reference_x = 7 m` 起沿**等曲率弧长**采样，用 `gps/yaw` 变换到世界，落 0.5 m 栅格；同格多帧观测取平均并保留观测次数。
2. `segments()`：把每个栅格**投影到自车轨迹折线**得到单调弧长（"首次经过"在多圈和 12 m 前瞻时会给出多个弧长，把相距几十米的点排到一起）；按弧长分箱时保留**离自车轨迹最近**的样本（中值会把偏出车道的前瞻样本平均进来），把两格宽的点带压回单条中心线。弧长上超过 2.5 m 没有任何观测才断开（弯道上车道模型横向漂移几米是噪声，不是洞，曾因此把一条路切成两段）；分箱后的中心线沿路做 ±2.5 m 中值滤波消折角（折角曲率可达 0.36 1/m，真实弯道只有 0.067）；拟合后再按 0.5 m **等距重采样**——中值会把点挤成 1 cm 间隔，扫掠到 +6.2 m 外侧剖面时等效曲率可达 3 1/m，会把人行道外缘翻折盖回路面（viewer 里那条扭曲的灰带）；最后丢弃少于 3 点的碎段——**洞就是洞，不用假路面填**。
3. `--road sensor|map`，默认 `sensor`：该模式下 `Centerline` 根本不构造，`track.json` 不参与生成；`--score` 才读真值做离线评估，只打印、不落盘。
4. 目标框朝向：map 模式仍用 `nearest_yaw`；sensor 模式改用 `ego yaw + ψ`（近似，F3 再改）。

**实测**（`run_20261127-144402`，1889 帧，雷达跟车）：

| 项 | 值 |
| --- | --- |
| 栅格 / 重采样后 | 779 格 → 429 点 |
| 重建长度 | 238.8 m（环道周长 234 m） |
| 与真值车道中心横向偏差 | p50 0.317 m、p95 0.878 m、max 1.69 m |
| 覆盖间隙 | 最大 0.57 m；闭环接缝 0.50 m |

**视距是量出来的**，不是拍的：

| 采样视距 | p50 | p95 | 判断 |
| --- | --- | --- | --- |
| 10 m | 0.28 | 0.50 | 可信 |
| 15 m | 0.52 | 2.02 | 弯道开始掉 |
| 20 m | 1.26 | 5.19 | 不可信 |
| 28 m | 3.01 | 11.06 | 不可用 |

取 12 m。注意 28 m 正是 F1 车道带外推的距离，弯道处会甩到路外——同一个错误在 viewer 的 `updateLaneBand` 里也一并修掉。

**修掉的两个错误**（记录在案）：

1. 最初把 `e + tan(ψ)·s + 0.5κ·s²` 直接加到"沿车头直线前移 s"的点上。这是 s 的横向多项式，不是弧长参数化；在 15 m 半径弯道上外推 21 m，点跑到弧外 20 m 以上（实测 max 26.5 m）。改为沿弧长积分后 p50 从 4.76 m → 0.317 m。
2. 排序最初用"最近路径点的弧长"。绕多圈后同一位置有多个弧长，一段直道被切成 5 段。改为首次经过弧长 + 分箱中值。

**边界（不宣称）**：位姿仍是 `gps/yaw` 仿真真值，所以是"感知几何 + 仿真位姿"，不是纯感知 SLAM；只覆盖车走过且看到过的走廊，第一圈之前没有路；单目只看到本车道（路面宽 3.5 m），不画对向车道；四路相机只做地面 BEV，侧后目标仍未接入 3D 感知。

**中心线拟合（2026-11-30 追加）**：栅格累积线的曲率 sd 0.2337、范围 [−0.73, +0.91] 1/m。赛道最紧的弯只有 0.0667 1/m，这个数字相当于 1.4 m 半径的急弯——画面上就是看到的那圈锯齿。三条路都试了：

| 方案 | 结果 | 判断 |
| --- | --- | --- |
| 曲率域积分（平滑 κ 后重新积分） | κ 分布好，但闭合漂移 99–154 m | 否，除非做闭环平差 |
| 全局高斯平滑位置 | 切角，弯道曲率被压低 | 否 |
| 逐点 ±7.5 m 邻域二次最小二乘 | 无漂移，位置/切向/曲率自洽 | 采用 |

拟合前先等距重采样到 0.5 m：分箱取中值后点距在 0.2–0.7 m 之间漂，会直接污染二阶导。闭环段的拟合窗口绕接缝回卷。

结果：相邻点 |Δκ| p95 从 0.566 降到 **0.0045**；κ 的 sd 0.0364（真值 0.0325）；范围 [−0.096, +0.014]（真值 [−0.0667, 0]）。唯一超标的是弯道出口 (−45, −9) 一处 −0.096，那是感知数据本身在这里弯了，不是拟合造出来的。

合成 15 m 圆弧回归测试（`test_sensor_road_preserves_bend_curvature`）要求径向误差 < 0.5 m、κ 中位数 ∈ [0.060, 0.075]。写这条用例时踩过一次坑：`e`/`psi` 不能设 0——车在 15 m 弯里居中时，`reference_x = 7 m` 处的车道中心横向偏移是 `R(1−cos(7/R)) = 1.60 m`、航向偏差 `7/R = 0.467 rad`；设成 0 描述的是直道，测出来的是错数据而不是错拟合。

**局部绘制**：路面与路侧环境按自车前方 80 m / 后方 40 m 用 `drawRange` 裁切，窗口外由**距离雾**淡出（near/far 随相机到自车距离缩放，使裁切边落在雾外）——硬切边在画面里很显眼。感知覆盖带仍由 `L` 开关，并用顶点 alpha 在前 [55,75] / 后 [12,24] m smoothstep 淡出；alpha 管距离、RGB 仍只编码观测次数。闭环段在渲染层把段首复制到段尾，窗口跨接缝不会闪断；接缝按 5.0 m 容差闭合（中间洞仍按 2.5 m 断开）。`R` 键进入“全路径演示”：关闭裁切与雾，用固定三分之四俯视相机框住整条重建路面；再按返回局部视角。

**路面 tile 拼装 → 横断面扫掠（2026-11-30，同日内推翻）**：先试了提取 `ruas/asfalto_reta` 的 `asfalto` primitive（可分离，1.3 × 2.0），按 `3.5/1.3 = 2.692` 放大、每 5.0 m 一块、45 块覆盖全程，重叠 7% 掩盖弯道楔形缝。缝是压住了，但根因还在：**刚性直块贴合曲率的缝宽是 `L²/(8R)`**，5.38 m 段长在 15 m 弯上就是 24 cm，缩小 tile 只是把 24 cm 变 3.3 cm，不会归零。

改为**横断面扫掠**：导出器只给 12 点剖面（路面 3.5、路缘石顶 0.16、人行道 1.5、绿化 1 m），渲染器沿中心线扫掠。实测 10,516 三角形 / 11,472 顶点，**每个站位的路宽都精确等于 3.500 m**，零缝、曲率任意。改风格改剖面表或材质表，不动几何——素材规范见 `docs/asset_spec.md`。

**中心线跟着点列走（2026-12-01 追加）**：剖面沿每个点的 `heading` 扫掠，常偏移条带的位置 = 中心线 + 1.75·n(heading)。拟合出的 `heading` 在弯上最多偏离点列实际走向约 5°，于是这条 1.75 m 的中心线被横向推开 `1.75·tan(5°) ≈ 0.15 m`，画面上就是缓慢摆动。修法是在 0.5 m 重采样之后用 **±2 点弦切向覆盖 `heading`**（`_align_headings`，位置不动）——扫掠方向必须与画出来的中心线一致，曲率仍取自实测航向。同时把中心线从 0.10 m 加宽到 **0.18 m**（`track.json line_width`）、抬到 0.03 m（沥青基准 0.02 m），渲染器对标线材质用负 `polygonOffset`——之前与沥青共面，z-fighting 把线边啃成波浪。实测标线在每个站位的宽度恒为 0.180 m、中心恒在 +1.75 m。

**车道归属 + 全局样条（2026-12-01 追加，原型）**：弯道“折弯”有两个独立来源，分开修。

1. **换道时整条路面横移一条车道**。剖面是 7 m 双车道常量，锚在**右车道中心**（中心线在 +1.75 m）。但 `TracedRoad` 之前直接拿瞬时 ego 车道中心当锚：车跑到左车道时整条路跟着左移 3.5 m，换道处就是一个台阶。修法是用标线颜色判断 ego 在哪条车道——右舵右行时，黄线在左边界 = 右车道，在右边界 = 左车道；带 3 帧滞回。左车道帧的观测沿法向平移 `-lane_width`（3.5 m）再落栅格，于是无论 ego 在哪条车道，累积的都是同一条右车道中心。实测 `run_20261130-175528`（该 run 里车实际跑进了左车道）与真值右车道中心的偏差 **p50 3.538 → 0.337 m**。
2. **局部拟合残留曲率尖峰**。局部二次拟合之后，中心线仍有稀疏的曲率尖峰（`run_20261127-144402` 几何 |κ| p95 0.099、max 0.138，真值最紧弯只有 0.067）。加一层**全局样条**：对每条 segment 的 x/y 解一个二阶差分惩罚的最小二乘

   `min Σ|p_i - q_i|² + λ Σ|q_{i-1} - 2q_i + q_{i+1}|²`

   `A = I + λDᵀD` 是五对角对称正定矩阵，用自写的 LDLᵀ（O(n)，导出器仍不依赖 numpy）。位置只移动厘米级，尖峰被压掉；`heading` 由平滑后位置重新取 ±2 点弦。实测 144402：几何 |κ| p95 **0.099 → 0.085**、max **0.138 → 0.092**，>0.1 的尖峰 **2 → 0**；144402 的逐 0.5 m 横向跳变 p95 0.028 m。

**残留**：175528 是“感知已经锁错车道”的旧录像，导出器只能把整段拉回右车道，换道过渡区仍有一个约 1 m 的鼓包（曲率 max 0.28），因为那几帧的 lane model 本身就在两车道之间。根治在感知侧：新增**重捕门控**（`reassign_max_jump_m=1.5`、`assignment_memory_s=3.0`）——短记忆过期后重捕时，若后轴横向偏移比上次可靠模型跳超过 1.5 m（一条车道 3.5 m），就拒绝该帧，宁可停车也不跟到邻道；只在重捕时生效，正常帧间噪声不受限。另在 `debug.ego_lane` 暴露 `lane_index`（0 右 / 1 左，3 帧滞回）。2026-12-01 复录：先把 `search_half_width` 从 0.75 放宽到 1.2，`run_20261201-142706` 录满 **1.000 圈**（234.25 m / 50.95 s）；第一个弯仍短暂停车 8 帧（0.4 s）后恢复。另发现 `track.wbt` 的黄色中心线会被锥桶检测误判，`sr-record` 用 `--no-obstacle` 关闭门限（SR 只录道路，不验收障碍物行为）。`make sr-record` 现在按“一圈 / 停车 8 s / 硬上限”结束。

`ruas/*` tile 就此退出铺路，只借配色比例。kit 的 2×2 lot 规格（车道 1.3 单位）本就不适配 3.5 m 车道，按新规范重做素材比迁就它更省事。

**路边布点（F2b）**：布点是几何，按契约放在导出器（`place_props`），渲染器只按 `model + x/y/yaw/scale` 摆 `InstancedMesh`——否则换渲染器画出的街道不可能一致。

规则：沿重建中心线按类型间距步进、交替左右，离路距离按类型给（建筑 17–24 m、树 8–12 m、路灯 4.6 m、信号灯 5.5 m、停放车 5 m）；模型与抖动从固定种子 `random.Random(7)` 取，保证可复现。缩放**按类别给常量**，不是套 kit 的 2×2 lot：`carro` 长 0.92 kit 单位，按 4.6× 才到 4.2 m。资产朝向上，glTF 正面在 `-Z`，渲染器先 Rx(+90°) 立起、再按 `yaw − 90°` 转向，"正面朝路"由导出器的 `yaw` 表达。

实测：36 项街景、15 个模型、17,020 三角形，15 个 draw call；被用到的 glb 拷进 `<run>/models/`（612 KB），每个 run 自包含。`assets/` 在 `viewer_three/` 之外，静态服务够不到，所以必须拷。

**识别资产不得压在车道上**：识别布点用世界清单的真值坐标，路面用感知重建——两者可能对不上。典型情形：车在弯道失去车道（`lane_lost` 停车 0.35 s），重新捕获后横向偏差 ~1 m，整条下直道跑在**左车道**，重建路面因此平移 3.5 m，底直道两栋楼和两盏灯就落到了沥青上。导出器最后用 `props_clear_of_road()` 把**底面落在沥青带内**的 prop 丢掉（保留人行道/绿化带上的路灯），保证车道上只有车。这是安全阀，不是把真值布点搬走：根治要修弯道车道保持。

**资产**：`tools/fetch_kit_assets.py` 固定上游 commit `d9de7e2`，落地 61 个 glb / 2.57 MB（含 `ruas` 12 个道路 tile）。kit 无交通锥、路牌只有 `placa_pare`/`placa_educativa` 两块，这两个缺口仍待决（见 `assets/kit-cidade-lowpoly/SOURCE.md`）。

## 6. 风险与待确认

1. **术语已确认**：SR = 车载 HMI 式周边环境渲染；不按稠密重建验收。若后续改成“重建精度”目标，需另立指标与传感器。
2. **视觉预期**：three.js 负责 SR 观感；Rerun 仍是平光调试视图，不用于演示截图/交付。
3. **地图 vs 感知**：map 模式好看但不证明重建能力；sensor 模式更诚实但只有前向 30 m、弯道会断。建议两种都做、在界面标注。
4. **姿态来源**：`gps/yaw` 是仿真真值；作为“仿真定位”用于渲染可以，但必须标注，不得回灌控制；若要做纯传感器定位，需另立题目（VO/DR + 漂移评估）。
5. **资产依赖**：Kit 为巴西小城风格、玩具比例；道路不用其 tile，只取建筑/植被/街具；资产不入库，`assets/` 下载 + gitignore + LICENSE。
6. **前端依赖**：three.js 与加载器按固定版本 vendored（离线可复现、MIT），不跑 CDN；静态页面由本地 `http.server` 提供，`viewer_three/data/` 与 `assets/` 均 gitignore。
7. **前向雷达边界**：±45.8°、遮挡开；3D SR 的后向/侧向只能是空白或轨迹，不做 360° 目标声称；四路相机只补地面 BEV。
8. **渲染一致性**：SR 场景流与 Rerun Debug 都从同一 trace 生成；若将来改用 Filament/Unity，只替换消费端，导出器与坐标契约不变。

## 7. 参考

- three.js（MIT，当前 0.187.0；vendored 到 `viewer_three/vendor/`）：https://threejs.org/
- three.js GLTFLoader：https://threejs.org/docs/#examples/en/loaders/GLTFLoader
- Filament（Android 原生 PBR，量产备选）：https://github.com/google/filament
- Rerun Asset3D（支持 glTF/GLB/OBJ/STL、实例化说明）：https://rerun.io/docs/reference/types/archetypes/asset3d
- Rerun InstancePoses3D（网格实例化示例）：https://rerun.io/docs/reference/types/archetypes/instance_poses3d
- rerun-sdk PyPI（0.44.0，macOS arm64 cp311-abi3 wheel）：https://pypi.org/project/rerun-sdk/
- Kit Cidade Low Poly（CC0，129 glb，2×2 模块化道路/地形）：https://github.com/kayquer/kit-cidade-lowpoly
