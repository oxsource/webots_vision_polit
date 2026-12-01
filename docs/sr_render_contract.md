# SR 渲染契约

> 目的：three.js 只是**当前实现**，Filament / Unity 是可能的替代。这份文档锁定"换渲染器不能变"的东西——数据形状、几何语义、视觉规则、性能边界。
>
> 标注约定：**实测** = 在本仓库跑过并有数字；**推断** = 基于引擎文档/经验、尚未在本仓库验证。

## 0. 一句话

**场景流由导出器算完，渲染器只负责消费。** 任何"需要渲染器自己推导几何"的需求都应退回导出器。

## 1. 分层边界（硬约束）

| 层 | 负责 | 不允许 |
| --- | --- | --- |
| trace（`control.jsonl` + `frames/`） | 记录原始观测与决策 | — |
| 导出器（`server/tools/sr_scene_export.py`） | 感知重建、累积、排序、拟合、曲率、断开判定、观测计数、HUD 字段 | 不做渲染决策；sensor 模式下不得读 `track.json` |
| 场景流（`scene.json`） | 渲染器中立的语义（世界坐标 + 标量 + 拓扑） | 不出现任何渲染器 API、材质、相机、颜色空间概念 |
| 渲染器（three.js / Filament / …） | 把语义变成像素；把标量变成视觉编码 | 不自造几何、不自行排序、不自行平滑、不读地图 |

推论：**渲染器必须能在只看 `scene.json` 的情况下画完**。当前 three.js 版满足这一点（`viewer_three/js/main.js` 不 import 任何服务端模块）。

## 2. 坐标、单位、符号

| 项 | 约定 | 备注 |
| --- | --- | --- |
| 世界系 | Webots：X 前、Y 左、Z 上 | 右手系 |
| yaw | 绕 +Z，从 +X 转向 +Y | 单位 rad，范围不归一化 |
| 单位 | m、m/s、rad、s | 协议与算法统一 m/s；Webots `vehicle.Driver` 是 km/h，换算在 client 边界 |
| 车道法向 | 左法向 = `(-sin ψ, cos ψ)` | 路面带、边界线、布点都用这个 |
| 资产 | glTF 原生 Y-up、正面朝 `-Z` | 需一次固定旋转 + 按类别缩放，**常量必须是配置，不写死在布点逻辑** |

三个最容易在移植时踩的坑：**Y-up 与 Z-up 的转换、`+Y` 是左不是右、yaw 是数学正角而不是罗盘方位角**。

## 3. `scene.json` 契约（version 1）

文件体量（实测，`run_20261127-144402`，1889 帧）：**1.09 MB**。

### 3.1 `meta`

| 字段 | 类型 | 语义 |
| --- | --- | --- |
| `run` | str | run 目录名 |
| `generated_at` | ISO8601 | 唯一的非确定性字段 |
| `coordinate` | str | 坐标描述，供人读 |
| `pose` | str | 位姿来源声明（当前 `simulation localization (gps/yaw); render scaffold only`） |
| `road_source` | `sensor` \| `map` | 道路几何来源，决定 `static` 的形状 |
| `truth_fed_back` | bool | 必须为 `false`——真值未回灌感知/规划/控制 |
| `lane_width_m` | float | 当前 3.5 |
| `lane_reference_m` | float | 车道模型参考点，当前 7.0 |
| `ego_model` | str | 自车用的 kit 模型（相对 `models/`，不含 `.glb`），当前 `veiculos/caminhao` |
| `ego_length_m` | float | 自车模型的目标车长，当前 4.6；渲染器按 glb 长度等比缩放 |
| `sample_stride` | int | 抽帧步长 |
| `frames` | int | 帧数 |
| `sensors` | obj | `camera_hfov_rad`(1.2)、`radar_hfov_rad`(1.6)、`radar_range_m`(80) |

`ego_model` 的 glb 会被拷进 `<run>/models/`（和 props 一样），自车模型缺失时渲染器退回方块。

### 3.2 `static`——与播放进度无关的累积层

**必须满足：`static` 在整段 run 内是常量。** 渲染器不得按帧重建它，也不得让它随 ego 变化（唯一的例外是 §5 的裁切，那属于显示策略）。

```
static.path        [[x, y, z], ...]          自车轨迹（时间有序）
static.road_source "sensor" | "map"

# road_source == "map"（对照模式）
static.centerline       [[x, y, z], ...]     道路轴线
static.road_left/right  [[x, y, z], ...]     路面两侧
static.shoulder_left/right                   路肩外沿

# road_source == "sensor"（默认）
static.traced.cell_m       float             栅格边长，当前 0.5
static.traced.s_max_m      float             单帧可信视距，当前 12.0
static.traced.cells        [[x, y, heading, n], ...]      原始累积栅格
static.traced.segments     [[[x, y, heading, n, kappa], ...], ...]  有序中心线

static.props       [{kind, model, x, y, yaw, scale, side}, ...]  路边资产布点
static.road.profile [[offset, height, kind], ...]  横断面，沿中心线扫掠
```

`segments` 的语义（**这是渲染器唯一需要的道路输入**）：

1. 每条 segment 是一个**有序**点列，点顺序即道路走向。
2. 相邻 segment 之间**不保证连通**——那是数据里的洞，渲染器必须照实断开。
3. 点字段顺序固定：`x, y, heading, n, kappa`。`heading` 单位 rad，`n` = 观测次数（浮点），`kappa` 单位 1/m（左正右负）。
4. `n` 是**必须外露**的信息，用于视觉编码（§5 V2），不是可选字段。
5. **锚点是右车道中心，不是瞬时 ego 车道中心**。剖面是 7 m 双车道常量，所以 ego 换到左车道时，导出器必须用标线颜色（黄线在哪一侧）把观测平移回右车道中心；否则整条路面会随换道横移一条车道（3.5 m 折弯）。车道归属带 3 帧滞回。
6. **每条 segment 做全局平滑**：局部二次拟合后，再用二阶差分惩罚的全局样条（Whittaker）压掉曲率尖峰；位置只移动厘米级，`heading` 由平滑后位置重新取 ±2 点弦。局部拟合保证贴合，全局样条保证不出现“折弯”。

`props` 的语义：

1. **props 来自相机识别**。仿真世界里存在简单实体（`track/scenery_blocks.json` + wbt 里的 `Solid`），相机 `Recognition` 报告实际看到了哪些，导出器**只画被报告过的**。`meta.props_source == "sensor"` 表示如此；`"synthetic"` 是旧 trace 的兜底路径（随机布点），画的是没人感知过的东西，出现它就该重新录一个 run。
2. `model` 是相对 `assets/kit-cidade-lowpoly/models/` 的路径（不含 `.glb`）；导出时被用到的模型会拷进 `<run>/models/`，让 run 自包含（`assets/` 在 `viewer_three/` 之外，静态服务够不到）。
3. `yaw` 是**模型正面朝向**的世界方位角。资产正面在 glTF 的 `-Z`，渲染器要先 Rx(+90°) 立起来，再按 `yaw - 90°` 转向。
4. `scale` = Webots 盒子的目标高度 ÷ 该 glb 的自身高度，**逐个模型算**，保证渲染出的楼与仿真里被识别的那块一样大。不套 2×2 lot。
5. `side` = +1 左侧 / −1 右侧，仅供调试；识别驱动的 props 为 0。
6. 同一 `seed` 必须产生逐项相同的 `props`（§5 V5）——只对 `synthetic` 兜底路径成立，识别路径由世界决定，天然确定。
7. `z` 是离地高度（一般 0，资产锚点在底面中心）。
8. **资产不得铺成路面**。道路是几何，走 `static.road.profile` 扫掠；`ruas/*` tile 只借配色比例，不参与铺装。刚性 tile 拼曲线必然留楔形缝（缝宽 ≈ `L²/(8R)`），这是数学，不是调参能消掉的。
9. `static.blocks_seen` / `static.blocks_total` 是识别覆盖率。两者不等说明车没走完一圈或视野没扫到——这是信息，不是缺陷，不要用随机布点把它补齐。
10. `id` = `scenery_blocks.json` 里的块编号，仅用于区分识别资产与 synthetic 兜底。可见性按**相机识别范围**判断：距自车 ≤ `meta.sensors.recognition_range_m`（80 m）且在水平视场 `camera_hfov_rad` 内才画，离开范围淡出。不要按“首次识别时间”一放到底；synthetic 路径无 `id`，按全程可见处理。

`static.road` 的语义：

1. `profile` 是**横断面常量**，每项 `[offset, height, kind]`：`offset` 为相对车道中心的横向偏移（米，左正）、`height` 为离地高度、`kind` 是该点与**下一点**之间条带的材质槽。
2. 渲染器沿 `traced.segments` 逐段扫掠：对每条 segment 的相邻两点、剖面的相邻两点，生成一个四边形。拓扑固定，几何连续。
3. 材质槽 ∈ {`grass`, `pavement`, `kerb`, `asphalt`, `marking`}，颜色由渲染器的样式表给（换风格改这里，不动几何）。`marking` 必须用**负 `polygonOffset`**（朝相机偏）绘制，否则与沥青共面时 z-fighting 会把线边啃成波浪。
4. 当前剖面：**双车道 7 m**（`+5.25 … -1.75`，中心线在 `+1.75`，因为 ego 在右车道）、路缘石顶 0.16 m、人行道 0.8 m、绿化 1 m。实测扫掠后 14 点 × 13 条带，路面宽度在每个站位都是 **7.000 m**。中心线是独立的 **0.18 m 条带**（`+1.84 … +1.66`，取自 `track.json line_width`），抬到 0.03 m（沥青基准 0.02 m），每个站位的宽度都恒为 0.180 m、中心恒在 +1.75 m。

`bev` 是当前帧对应的最近一张车道 BEV 叠加图（`overlays/`，`SR_OVERLAY_EVERY` 控制保存频率），只用于展示算法识别效果，不参与 3D 几何。`surround` 是四路相机（前/左/右/后）在地面平面上的环视 BEV（`surround/`），用于把车周路面补全；它不是 3D 目标感知，也不改变 3D 场景的覆盖声明。

### 3.3 `frames[]`——逐帧观测

```
t, seq
ego      {x, y, z, yaw, v}
camera   "frames/000123.jpg" | null
bev      "bev/000120.jpg" | null   最近一张车道 BEV 叠加图
surround "surround/000120.jpg" | null  最近一张四路环视地面 BEV
lane     {valid, e, psi, kappa, confidence}
radar    [{x, y, z, rate, range}]            世界坐标，rate = 距离变化率
objects  [{kind, x, y, yaw, w, len, h, conf}]  单目检测
tracks   [{id, kind, source, x, y, yaw, w, len, h, rate, sigma}]
hud      {mode, v, target, gap, ttc}
```

不变量：`frames` 按 `t` 单调递增；`tracks[].id` 在连续帧间稳定（融合跟踪的 id，跨帧沿用）；`tracks[].source` ∈ {`mono`, `radar`, `fusion`}。

实测单帧规模上限：雷达 ≤ 4、tracks ≤ 3、objects ≤ 1（配置上限分别是 12/—/—）。

## 4. 几何规则

| # | 规则 | 现状 | 违反的后果 |
| --- | --- | --- | --- |
| G1 | 道路几何只由"逐帧车道模型 + 位姿"生成；sensor 模式不得读 `track.json` | 实测，`Centerline` 在 sensor 下不构造 | 画面变成"预置地图"，重建能力无从证明 |
| G2 | 没有观测的位置不得生成几何；洞就是洞 | 实测，相邻点 > 2.5 m 即断开 | 用假路面填洞，等于伪造覆盖 |
| G3 | 中心线曲率必须连续 | 实测，相邻点 \|Δκ\| p95 = **0.0045** 1/m | 曲率跳变 = 画面锯齿（原始数据 p95 0.566） |
| G4 | 观测次数必须外露并用于视觉编码 | 实测，`n` 字段 | 无法区分"看过一次"和"几十帧共识" |
| G5 | 位姿是仿真真值，必须标注，不得回灌 | `meta.pose` + `truth_fed_back` | 把真值当感知卖，结论失效 |
| G6 | 重建精度基线 | 实测 p50 **0.317 m**、p95 **0.878 m**（vs 仿真真值车道中心） | 超过基线要先解释数据，不是先调渲染 |
| G7 | 存储的 `heading` 必须是点列位置的实际切向（±2 点弦）；剖面沿它扫掠 | 实测，`_align_headings` 在 0.5 m 重采样后统一为 ±2 点弦切向 | heading 与走向不一致时，常偏移条带（中心线）横移 `offset·tan Δθ`；5° 就能让 1.75 m 线摆 0.15 m |
| G8 | 道路锚点稳定：segments 以**右车道中心**为锚，换道不得平移路面；每段必须过全局平滑，不得有曲率尖峰 | 实测 `run_20261130-175528` 偏差 p50 **3.538 → 0.337 m**；`run_20261127-144402` 几何 \|κ\| p95 **0.099 → 0.085**、max **0.138 → 0.092**，>0.1 尖峰 **2 → 0** | 锚点跟着瞬时 ego 车道走 → 换道处整条路横移一条车道；局部拟合留下曲率尖峰 → 画面上的折弯 |

曲率、精度、覆盖三个数字都可以用 `--score` 复现，不应手工记：

```bash
make sr-export SR_RUN=... SR_SCORE=1
```

## 5. 视觉规则（HMI 呈现契约）

| # | 规则 | 实现要点 |
| --- | --- | --- |
| V1 | **覆盖诚实**：3D 场景只画前相机半角 0.6 rad（34.4°）、雷达半角 0.8 rad（45.8°）的观测扇区；右下角 `surround` 是四路相机的地面 BEV 调试图 | 3D 扇区角度从 `meta.sensors` 读（`camera_hfov_rad=1.2`、`radar_hfov_rad=1.6`），不硬编码；后向/侧向在 3D 里画"未知"或轨迹，不画目标；`surround` 只做地面拼接 |
| V2 | **亮度 = 观测次数**，不做其他语义 | 当前 `dim(0x20262c) → lit(0x39434f)`，`n` 1→13 线性插值；不得用亮度表示置信度或类别。**例外**：路面 tile 覆盖的窗口内（< 78 m）真实路面盖住 ribbon，该区域的观测次数编码不可见——车正在那里，每个点都反复看过，这条信息在近场没有增量价值 |
| V3 | **座舱局部**：路面、路侧环境、覆盖带、tiles、props 都只画自车附近（前 80 m / 后 40 m），窗口外由雾淡出；全路径演示模式（`R`）关闭裁切与雾，一次显示整条重建路径 | 路面和覆盖带都按弧长 `draw range` 裁切；覆盖带仍由 `L` 开关，窗口内 alpha 前 [55,75] / 后 [12,24] 渐变；雾的 near/far 随相机到自车距离缩放，使裁切边落在雾外；闭环段在渲染层把段首接到段尾，跨接缝不闪断；演示模式用固定三分之四俯视相机框住整条路径 |
| V4 | **展示态无调试噪声**：不出现 id / sigma / debug 文本 | 这些只在 Debug 视图（见 `docs/sr_reconstruction_feasibility.md` §0.1） |
| V5 | **可复现**：固定视角、固定颜色、固定布点种子、出现/消失滞回 | 同一 run 两次导出，除 `generated_at` 外应逐字节一致（**推断：未实测**）；布点种子固定，`place_props` 有确定性测试 |
| V6 | **不声称 360° 3D 感知** | 3D SR 仍是前相机 + 前向雷达；`surround` 是四路相机地面 BEV，只证明地面覆盖，不代表侧后目标已被识别 |

## 6. 性能预算

实测几何规模（`run_20261127-144402`，整环）：

| 项 | 量 | 说明 |
| --- | --- | --- |
| 路面（扫掠） | **10,516 三角形 / 11,472 顶点** | 12 点剖面 × 11 条带；本地模式按弧长裁切，全路径演示才画全量 |
| 感知覆盖带 | 478 点 → 954 三角形 / 2862 顶点 | 叠加层，`L` 开关，前 80 / 后 40 m |
| 感知覆盖带（裁切后） | 本地窗口 80 + 40 m | `draw range` 只提交窗口内的顶点 |
| 雷达点 | 单帧 ≤ 4，全程 2657 | `Points` |
| 目标框 | 单帧 ≤ 3 | 池化复用 |
| 相机 PIP | 400 张 JPEG，约 30 KB/张 | 每 20 帧刷新一张 |
| 环视 BEV | 约 509 张 600×600 JPEG，约 40 KB/张 | `SR_OVERLAY_EVERY=2`，四路地面重投影 |
| 路边资产 | **36 项 / 15 个模型 / 17,020 三角形** | 按模型分组 `InstancedMesh`，15 个 draw call |
| 资产库（可选扩大） | 61 个 glb / 39,642 三角形 | 全量同屏是理论上限，实际要按距离剔除 |

**没有测过帧率**。上面只是几何规模，不是性能结论。

每帧**允许**：
- 改相机位姿、改对象 transform
- 改 draw range / 索引范围 / 可见性
- 改 ≤ 64 个小对象的位置（雷达点、目标框）
- 写 ≤ 3000 个顶点的颜色属性（如需按距离调制亮度）

每帧**禁止**：
- 重建 `VertexBuffer` / 重新分配几何（Filament 的 VB 尺寸在创建时固定）
- 重新编译材质、切换材质变体
- 重新上传静态几何（路面、资产）

## 7. 换渲染器要验证的点

| # | 事项 | three.js 现状 | 迁移要求 | 置信度 |
| --- | --- | --- | --- | --- |
| 1 | 顶点色调制 PBR | `MeshStandardMaterial({vertexColors:true})` + vec4 color attribute（RGB = 观测次数，A = 距离淡出） | Filament 需在 MAT 里声明 color attribute（vec4）并乘进 baseColor / alpha，MAT 离线编译 | 推断 |
| 2 | 动态 draw range | `geometry.setDrawRange()` | Filament 无等价 API；改为预分配整环缓冲 + 每帧改索引 count，或按段拆 Renderable 控可见性 | 推断 |
| 3 | 闭环接缝 | 渲染层复制段首到段尾 | 逻辑不变，移到索引生成期 | 实测（three.js） |
| 4 | Z-up | `camera.up = (0,0,1)` | Filament 默认 Y-up 右手；用相机 up 或根节点旋转，**需实测**是否与 three.js 行为一致 | 推断 |
| 5 | HUD / 图例 / PIP | DOM + CSS | 无 DOM；需 View/TextRenderable 或 overlay 层。字段已在 `scene.json` 里数据化，无需改契约 | 推断 |
| 6 | JPEG 解码 | 浏览器原生 | 引擎不提供，需 stb_image 之类 | 推断 |
| 7 | 资产实例化 | `InstancedMesh` | 共享 VB/IB + TransformManager 多实例 | 推断 |
| 8 | 时间轴插值 | JS 线性插值 20 Hz → 60 fps | 可原样搬；插值属于渲染器职责 | — |

注意第 2 条：**它会推翻 V3 的实现方式**。three.js 靠 `drawRange` 裁切，Filament 要么预分配整环然后用索引偏移，要么把 478 点切成固定块（例如 12 块 × 40 点）只显示邻近 3 块。契约要求的是"只画附近"，不是"用 drawRange"。

## 8. 验收清单

换渲染器或改动几何链路后，逐条过：

- [ ] 渲染器不 import 服务端模块，不读 `track.json`
- [ ] `static` 在整段播放中是常量（不随帧重建）
- [ ] `segments` 的洞照实断开，不桥接
- [ ] 相邻点 \|Δκ\| p95 ≤ 0.01 1/m
- [ ] `--score` 复现 p50 ≤ 0.4 m、p95 ≤ 1.0 m
- [ ] 亮度只编码观测次数
- [ ] 覆盖扇区角度取自 `meta.sensors`
- [ ] 局部裁切跨闭环接缝不闪断
- [ ] 路面由 `static.road.profile` 扫掠而成，路宽在每个站位都等于 `lane_width_m`
- [ ] 中心线条带宽度恒为 0.18 m、比沥青高 1 cm，不 z-fighting
- [ ] 窗口两端由雾淡出，看不到硬切边；全路径模式不裁切、不雾化
- [ ] `props` 由导出器给出，渲染器不改位置/间距/朝向
- [ ] 同一 seed 的 `props` 逐项一致
- [ ] `meta.truth_fed_back == false` 且 `meta.pose` 有标注
- [ ] `make check` 174 用例通过

锁定契约的测试（新渲染器接入时这些必须仍然绿）：

| 测试 | 锁定的规则 |
| --- | --- |
| `test_sensor_road_is_built_from_lane_model_only` | G1、G4（sensor 模式无 map 几何） |
| `test_sensor_road_preserves_bend_curvature` | G3（15 m 弯径向误差 < 0.5 m、κ ∈ [0.060, 0.075]） |
| `test_headings_follow_the_position_tangent` | G7（heading 等于点列弦切向） |
| `test_lane_assignment_anchors_the_road_to_the_right_lane` | G8（换道不平移路面） |
| `test_spline_smooth_removes_curvature_spikes` | G8（全局平滑压掉曲率尖峰） |
| `test_sensor_road_skips_invalid_lane_frames` | G2（无效帧不贡献几何） |
| `test_export_minimal_scene`（`road="map"`） | map 对照模式仍可用 |
| `test_stride_keeps_first_sample` | 抽帧语义 |
| `test_props_keep_clear_of_the_carriageway` | 布点不侵入车道 |
| `test_props_are_deterministic` | V5 布点可复现 |

## 9. 变更记录

| 日期 | 变更 | 原因 |
| --- | --- | --- |
| 2026-11-30 | 初版 | 道路改为感知重建、中心线拟合、局部绘制落地；为可能的 Filament 移植固化约束 |
| 2026-11-30 | 增 `static.props`；V3 由硬裁切改为两端渐变 | 路边布点纳入导出器；硬切边在画面里不自然 |
| 2026-11-30 | 路面改为 kit tile 拼装（`kind=="road"` + `parts` + `z`） | 纯色带不像道路；tile 的 `asfalto` primitive 可分离，缩放到 3.5 m 正好等于车道宽 |
| 2026-11-30 | **推翻上一条**：路面改为横断面扫掠（`static.road.profile`），`kind=="road"` 取消 | tile 拼曲线必留楔形缝（`L²/(8R)`，5.38 m 段在 15 m 弯上 24 cm）；素材规范见 `asset_spec.md` |
| 2026-11-30 | `props` 改为相机识别驱动（`meta.props_source`、`blocks_seen/total`） | 景物必须在仿真世界里存在且被扫到；随机布点画的是没人感知过的世界 |
| 2026-12-01 | G7：`heading` 统一为点列切向；中心线加宽到 0.18 m、抬高 1 cm；`marking` 材质槽与负 `polygonOffset` | 拟合 heading 与走向差 ~5°，使 1.75 m 常偏移条带在弯上摆 ~0.18 m；标线 0.10 m 偏窄且与沥青共面 z-fighting |
| 2026-12-01 | G8：道路锚点固定为右车道中心；每段中心线加二阶差分惩罚的全局样条 | 换道时整条路面横移 3.5 m 形成折弯；局部拟合残留曲率尖峰 max 0.138（真值 0.067） |
