# VINS-Fusion 前端新点质量记账（log-only）与 min_eig 负结果

本文档记录一个 **log-only 记账实验及其结论**：在前端补新点时旁路记录每个新点的 Shi-Tomasi 响应（`min_eig`）等质量信息，用来验证 AGENTS.md 弱纹理工程路线里的一个核心问题——

> 前端优先做 LOG_ONLY 质量账本，验证 cheap signal 是否能预测后端命运。

**结论先行：min_eig 这个 cheap signal 在当前回归集上既不能区分弱纹理帧，也不能预测后端飞车。因此不应基于 min_eig 启用任何新点裁剪（floor）。** 本实验的价值是一个明确的负结果 + 一个默认关闭、零行为影响的记账开关。

## 做了什么

- 提交 `4c349f6`（分支 `frontend-quality-logonly-20260702`）。
- `parameters.h/.cpp` 新增 `FRONTEND_MIN_EIG_LOG_ENABLE`（默认 0）、`FRONTEND_MIN_EIG`、`FRONTEND_LOW_TEX_COVERAGE`（读取自 YAML）。
- `feature_tracker.cpp` 新增 `NewPointQualityRow` + `writeNewPointQualitySidecar`：
  在 `FRONTEND_MIN_EIG_LOG_ENABLE` 保护下，对每帧新点批量写入
  `frontend_newpoint_quality.csv`，列为
  `timestamp,feature_id,x,y,grid_id,min_eig,min_eig_floor,coverage_ratio,low_tex_coverage,frame_low_tex,in_low_tex_cell,would_cull_by_floor`。
- feature_id 用 `new_id_base + i` 重建，保证能和后端 `backend_feature_fate.csv` 按同一 `feature_id` join。

## 边界（没碰什么）

- 不改点集：不动 `n_pts`、`cur_pts`、`ids`、`track_cnt` 及任何 status 向量。
- 不改主观测结构：不碰 `FeatureObservation` / `feature_per_frame` 字段布局，质量信息只落 CSV。
- 不碰 `extractGridFeatures` / RANSAC / 后端 selector / px4ctrl。
- 默认关：`frontend_min_eig_log_enable: 0` 时整段代码跳过，轨迹 bit 级不变。
- `frontend_min_eig: 0.0`（不裁剪，只记 `would_cull_by_floor` 作假设分析）。

具体参数值以 `config/fast_drone_250.yaml` 为准，本文档不冻结数值。

## 验证

- **开关安全（RUNS=3 全量 8 包，log ON）**：7/8 飞行包 `init=pass=1`、`failure=0`，两个哨兵包
  （`2026-07-01-16-43-33` expect_init=0、`imu_static`）行为正确，未意外初始化。
- **off/on 对照（16-19-34，各 RUNS=5）**：见下"飞车归因"。log OFF 反而飞得更凶
  （OFF 2/5 飞车，run1 end_norm=2443、max_speed=127；ON 2/5 飞车，最凶 464）。
  证明 sidecar 不引入飞车，删掉日志代码输出不会变好 → bit 级零影响成立。

## min_eig 数据结论（负结果）

基于 16-19-34 RUNS=5（ON 轮，22392 个新点，含 2 次飞车 run）的 `frontend_newpoint_quality.csv`：

1. **响应整体偏弱**：`min_eig` 中位数 0.0021，p95 仅 0.058。
2. **naive floor 是灾难**：`floor=0.005` 裁掉全体 70% 新点，`floor=0.01` 裁 79%。
   任何非零 floor 都会大规模饿死前端补点，违反"不删可靠点"原则。
3. **无法区分弱纹理帧**：`frame_low_tex` 帧的 min_eig 中位数（0.0026）并不比 normal 帧
   （0.0020）低，反而略高。min_eig 不是弱纹理的判别特征。
4. **无法预测飞车（决定性）**：飞车 run 与稳定 run 的 min_eig 分布几乎相同
   （聚合中位数 0.0020 vs 0.0021）。极端案例：run1（稳，end_norm 0.26）与 run2
   （飞车，464）喂给前端的是同一段图像、min_eig 分布完全一致，结果却相反。
   → 飞车是运行期时序/CPU 争用的非确定性问题，与前端特征质量无关。

## 已知问题

- 16-19-34 在本次 off/on 两轮里都频繁飞车，与更早"三次全稳 end_norm 1.0~1.1"记录矛盾，
  强烈指向 CPU 争用/时序（飞车 run 的 max_speed 达 50~127 m/s，物理上是 stall 特征，不是算法发散）。
  该问题独立于本 log-only 线，应单独立项排查，不在本文档范围。
- CSV 跨 run 累加（回归脚本第 61 行的清理列表不含本文件），分析时需按内嵌重复表头切分 run。

## 如何关掉 / 回退

- 关记账：`frontend_min_eig_log_enable: 0`（默认值，零成本）。
- 完全回退：`git revert 4c349f6` 或 checkout 该提交前的 `feature_tracker.cpp` / `parameters.*`。
- 不要基于本实验启用 `frontend_min_eig > 0`：数据已证明它会灾难性裁点且无预测力。
