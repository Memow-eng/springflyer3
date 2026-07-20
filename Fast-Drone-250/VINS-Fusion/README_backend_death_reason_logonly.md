# VINS-Fusion 后端死因分类记账（log-only）与"存活预测/补点选址"负结果

本文档记录一个 **log-only 记账实验及其结论**：给后端每个特征的"死亡"打上死因标签、并记录其出生帧几何，旁路写入 `backend_death_reason.csv`，用来回答 AGENTS.md 弱纹理工程路线里的一个核心问题——

> 后端"判死"不是一件事。到底哪种死法主导飞行，从而哪个前端/后端信号才值得记？能不能在"提点那一刻"就预测一个新点值不值得补？

**结论先行：**

1. **"90% 死于边缘化"是假路标。** 用 `used_num`（该点被多少帧观测，`>=4` 才进 bundle adjustment）切开后，那 90% 绝大多数是前端提点后很快跟丢、从没进过 BA 的点。把它们叫"后端死亡"是标签把两种机制混在了一起。
2. **"预测点能否存活"没有找到值得改代码的强信号，砍掉。** 出生帧所有可得信号（双目匹配、立体视差、图像位置）对"这个点最终会不会成为真正的 BA 约束"的预测力都很弱：最强的也只有 **~1.3–1.5x lift**。这与 `README_frontend_min_eig_logonly.md` 同一个结局——数据诚实地说"别改"。
3. **唯一真正"进过后端又被判死"的信号是 reproj_outlier**，由 `is_backend_reproj_signal` 列一键 filter。原计划想砍的 fb_error / RANSAC 支线，反而是仅剩的、对准后端真死亡的那条。
4. **死因结构不能解释飞车。** 发散包与正常包的死因分布几乎一致，飞车机制不在"哪些点死了"，前端筛点救不了。

本实验的价值是一个明确的负结果 + 一个默认关闭、零行为影响的记账开关。

> ⚠️ **给后来者（也给我自己）的警告——这份分析被三个统计错误坑过，早期结论一律作废：**
> 1. **awk 混列**：把标志列的 0/1 混进标签分布，造出假的类别占比。
> 2. **行 vs 特征**：`backend_death_reason.csv` 是**每帧每特征一行**，长寿点重复计数会灌爆 `survived`。曾据此伪造出"双目点存活率 60% vs 单目 4%、15x"的假强信号。**决策单位必须是不同 `feature_id`，不是 CSV 行数。**
> 3. **退场标签误判**：`frame_count` 在滑窗填满后永久钉在 `WINDOW_SIZE=10`，**不是时间轴**；一个活满一生、正常滑出的好点，在退场最后一帧 `used_num` 掉到 <4 时也会被打上 `frontend_transient`。实测被标 transient 的特征里 **16.5% 其实进过 BA**。判"是否有用"必须用**该特征一生 `used_num` 的最大值 >=4**，不能用退场帧的标签。
>
> 下面所有数字均为修正这三个 bug 之后、以"不同 feature_id + max(used_num)>=4"为判据重算的结果。

## 做了什么

- 分支 `frontend-quality-logonly-20260702`。
- `parameters.h/.cpp` 新增 `BACKEND_DEATH_REASON_SIDECAR_LOG_ENABLE`（默认 0，读取自 YAML `backend_death_reason_sidecar_log_enable`）。
- `estimator.cpp` 新增 `BackendFeatureSnapshot` + `collectAliveFeatureIds` + `writeBackendDeathReasonFrame`：
  在 flag 保护下，于 NON_LINEAR 主流程按帧批量写入 `backend_death_reason.csv`，列为
  `frame_count,feature_id,start_frame,used_num,estimated_depth,solve_flag,reproj_flagged,diagnostic_reason,is_backend_reproj_signal,extract_uv_x,extract_uv_y,extract_is_stereo,extract_stereo_disp_px`。
- 死因用 `feature_id` 关联，可与前端 `frontend_newpoint_quality.csv`、后端 `backend_feature_fate.csv` 按同一 `feature_id` join。

## 死因是怎么判的（存活集合差分，不改 erase 逻辑）

VINS NON_LINEAR 主流程的移除级联是固定顺序的：

```
triangulate（给病态深度打 solve_flag=2）
  → optimization
  → outliersRejection（填 removeIndex）
  → removeOutlier      ← 剔重投影 outlier
  → slideWindow        ← 边缘化 / 前端跟丢的点在此消失
  → removeFailures     ← 剔 solve_flag==2 的三角化失败点
```

分类器**不复制、不改动** `feature_manager` 的任何 erase 逻辑，而是在级联的每一步之间对"当前存活 feature_id 集合"拍快照，用集合差分反推每个点死在哪一步：

| diagnostic_reason | 判据 | 含义 |
|---|---|---|
| `survived` | 活到 removeFailures 之后 | 当前帧还在滑窗里（注意：非终局，见上警告 3） |
| `reproj_outlier` | 死在 removeOutlier 步（`is_backend_reproj_signal=1`） | 重投影残差 >3px 被剔——**唯一对准后端几何的信号** |
| `frontend_transient` | 死在 slideWindow 步 且 `used_num<4` | 观测数不足 4、退出滑窗（含真·单帧丢 + 正常滑出的短命观测） |
| `window_marginalized` | 死在 slideWindow 步 且 `used_num>=4` | 真进过 BA 后被边缘化（实测极少/为空） |
| `triangulation_fail` | 死在 removeFailures 步 | `solve_flag==2`，深度病态 |

`frontend_transient` 与 `window_marginalized` 按 `used_num` 拆分，是为了不让一个合并标签把"前端提点质量"和"后端存活"两种机制混成假信号。`is_backend_reproj_signal` 列让"唯一真后端死亡"可一键 filter。

出生帧几何（`extract_*`）取自 `feature_per_frame.front()`（该特征第一次被观测那帧）：像素位置 `uv`、是否双目匹配 `is_stereo`、双目视差 `stereo_disp_px`（归一化平面差 × FOCAL_LENGTH，越大越近）。用于测"提点那一刻是否已能预测存活"。

## 边界（没碰什么）

- 不改点集：不动 `n_pts`、`removeIndex`、任何 status 向量或 `feature_index` 枚举集合。
- 不改主观测结构：不碰 `FeatureObservation` / `feature_per_frame` 字段布局，死因与几何只落 CSV；`extract_*` 只读 `feature_per_frame.front()`。
- 不复制 erase 逻辑：只读遍历 `f_manager.feature` 收集 id，真正的删除仍由 `feature_manager` 原样执行。
- 不碰 RANSAC / 后端 selector / 初始化 / px4ctrl。
- 默认关：`backend_death_reason_sidecar_log_enable: 0` 时整段被 `if(FLAG)` 包住，是编译期死代码，轨迹 bit 级不变。
- 每帧一次批量写入，不在热路径逐 feature open/write/close。

具体参数值以 `config/fast_drone_250.yaml` 为准，本文档不冻结数值。

## 验证

- **build**：`catkin_make --source VINS-Fusion --pkg vins -DCMAKE_BUILD_TYPE=Release` 通过（记得确认 `libvins_lib.so` mtime 比源码新——曾出现源码改后未重编、跑到旧二进制的坑）。
- **开关安全（RUNS=3 全量 8 包，log OFF）**：7/8 飞行包 `init=pass=1`；哨兵 `2026-07-01-16-43-33`（expect_init=0）行为未变（仍按已知问题误初始化，说明未碰初始化路径）；`imu_static` 正确不初始化。
- **分类不变量（开 sidecar 单跑，干净单表头文件实测）**：
  - `frontend_transient` 100% 是 `used_num<4`；
  - `reproj_outlier` 100% 是 `used_num>=4` 且 `is_backend_reproj_signal=1`；`is_backend_reproj_signal==1` 计数精确等于 reproj_outlier 计数；
  - `triangulation_fail` 100% `solve_flag==2`；
  - `window_marginalized` 实测 = 0。

## 出生帧信号预测力（修正后的诚实预测表）

判据：6 个飞行包池化，**不同 feature_id**（64952 个），"有用" = 该特征一生 `max(used_num) >= 4`（真的成为过 BA 约束）。基线 P(有用) = **19.1%**。

| 出生帧信号 | P(成为有用约束) | lift |
|---|---|---|
| 双目匹配 (is_stereo=1) | 25.2% | **1.32x** |
| 单目 (is_stereo=0) | 10.3% | 0.54x |
| 双目 + 视差 5–10px | 28.5% | 1.49x |
| 双目 + 视差 >20px | 16.1% | 0.84x |
| 图像下半部 (uv_y ≥ 320) | 27.5% | **1.44x** |
| 图像中部 (160–320) | 19.1% | 1.00x |
| 图像上半部 (uv_y < 160) | 13.5% | 0.71x |

**读法**：没有任何单一出生帧信号是强判据，最强的也只有 ~1.3–1.5x。双目匹配（1.32x）和图像下半部/地面区（1.44x）强度相当，视差在 5–10px 时略好。绝对存活率都低——**绝大多数新点无论单双目、无论位置，都不会成为长期约束**。

## 死因结构与飞车（负结果）

- **只看进过 BA 的点**（用 `used_num>=4` 过滤后的真约束死亡），reproj_outlier 占绝对主导（池化 ~90%），triangulation_fail ~10%，`window_marginalized` ~0。真正被从优化器拿走的约束几乎全是重投影 outlier。
- **死因结构不能解释飞车**：发散包 `16-19-34`（end_norm 可达数百）的死因分布、出生帧几何（双目率、视差、位置）与正常包几乎一致。飞车机制不在"哪些点死了"，而在存活点里的坏约束 / 尺度 / 激励 / 初始化——与 min_eig 一致，指向运行期非确定性，前端筛点救不了。

## 对后续筛点路线的指导

- **砍掉**：后端"存活预测"这条线，以及"用出生帧信号驱动补点选址"——无强靶子。双目 1.3x / 位置 1.4x 都太弱，不足以支撑改 `setMask`/`extractGridFeatures`。
- **结构障碍（即使信号强也要注意）**：右目立体匹配（`trackImage` 里的 right-LK）发生在**新点选择之后**。要把"是否双目可匹配"用作补点偏好，必须把右目匹配**提前到候选阶段**——这是行为改动，不是纯记账，性价比不支持为 1.3x 信号去做。
- **后端信号（对准 reproj_outlier）**：fb_error / RANSAC fate 是仅剩的、对准后端真死亡的 cheap signal，`18-36-17` 是最佳样本。**join 时必须先按 `used_num>=4`（或直接用 `is_backend_reproj_signal`）过滤**，否则大量 `frontend_transient` 观测会稀释任何信号的预测力——这很可能就是"cheap signal 看起来都不强"的机制之一。

## 已知问题 / 注意

- **决策单位**：分析必须以**不同 `feature_id`** 为单位，判"是否有用"用**该特征一生 `max(used_num)>=4`**，不能用 CSV 行数、也不能用退场帧的 `diagnostic_reason` 标签。见文首三个 bug。
- **多线程非确定性**：`multiple_thread: 1` + `rosbag play` 墙钟回放导致每次运行处理的帧集不同（同包两次 odometry 行数 482 vs 470）。因此 bit 级逐帧 diff 在本实时管线上不成立；本 sidecar 的零泄漏保证靠结构性事实（flag-off = 编译期死代码、不进优化、旁路容器），不靠逐帧比对。若将来要做真 bit-diff，需新写 `rosbag::View` 直读 + 单线程同步喂 IMU/图像的离线 node（现有 KITTI 离线入口不喂 IMU，不能直接用）。
- **CSV 跨 run 累加与格式混入**：回归脚本清理列表不含本文件，且不会 copy 到 run_dir；分析前务必 `rm -f /tmp/vins_output/backend_death_reason.csv` 再跑，并确认输出**只有一个表头、列数一致**（曾因累加导致旧 8 列与新 13 列混在一个文件，被 awk 当同一列读出垃圾分布）。分析直接读 `/tmp/vins_output/backend_death_reason.csv`。
- 发散包 `16-19-34` 的飞车独立于本线，应单独立项（按 AGENTS.md 该包 RUNS=5 复测）。

## 如何关掉 / 回退

- 关记账：`backend_death_reason_sidecar_log_enable: 0`（默认值，零成本）。
- 完全回退：checkout 本次改动前的 `estimator.cpp` / `parameters.*` / `fast_drone_250.yaml`。
- 不要基于本实验去建"存活预测"或"出生帧信号补点选址"机制：数据已证明其信号过弱（最强 ~1.5x），且实现需行为改动、非纯记账。
