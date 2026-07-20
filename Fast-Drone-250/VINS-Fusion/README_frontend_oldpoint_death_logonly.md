# VINS-Fusion 前端老点死亡记账（log-only）与"让老点多活"负结果

---

## 【2026-07-06 夜 实操复盘：老点保活方向失败记录】

**一句话结论：这一晚投入的"让有效老点多活以提精度/救飞车"方向，最终是负结果——老点死亡账目对飞车和漂移都没有预测力，不能据此调任何前端阈值。**

### 实际做了什么（按时间顺序）

1. **读代码定位死亡通道**：先读 `feature_tracker.cpp` 的 `trackImage`，确认一个已被跟踪的"老点"每帧只可能从 5 条前端通道死亡：
   - 通道 1 = 前向光流 LK 失败
   - 通道 2 = 反向检查 FLOW_BACK（`fb_error > FRONTEND_FB_THRESHOLD`）
   - 通道 3 = 漂出图像边界
   - 通道 4 = `rejectWithF` RANSAC（flyaway 敏感级）
   - 通道 5 = `setMask` MIN_DIST 掩膜抑制

2. **加 log-only 记账开关**：`parameters.h/.cpp` 新增 `FRONTEND_OLDPOINT_DEATH_LOG_ENABLE`（默认 0），`feature_tracker.cpp` 新增 `OldPointDeathRow` + `writeOldPointDeathSidecar`，用"快照 + diff"方式在每条通道归因死亡点，**从不修改 status / rejectWithF / setMask 本身**。关键字段 `age_at_death`（死亡前已存活帧数）五通道统一语义（通道 4/5 减 1 对齐 `track_cnt++` 偏移）。

3. **修回归脚本**：`run_regression.sh` 把 `frontend_oldpoint_death.csv` 加入清理列表与每-run 拷贝列表，避免跨 run 覆盖丢档。

4. **编译 + 跑全量回归**：`catkin_make` 编译通过（`vins_lib` + `vins_node`），打开开关后跑 RUNS=3 全量（8 包，21 个飞行 run 出 CSV）。

5. **分析 CSV**：做"同包飞/稳对照"（16-19-34 三 run）+ 按通道 × age 桶统计 + 归一化每帧死亡率。

### 得到了什么结果

- **决定性对照（16-19-34，同一段图像，飞/稳并存）**：飞 run（73.8 / 91.8）与稳 run（1.13）的 5 通道 × 所有 age 桶死亡分布几乎完全相同；稳 run 的 RANSAC 高龄死亡（338）正好夹在两个飞 run（317、355）中间；归一化每帧死亡率 飞 2.50/2.67 vs 稳 2.51。→ **死亡账目不预测飞车。**
- **我事前的"通道 5 应≈0"判据是错的**：实测每包 age≥10 都有几百个通道 5 死亡，查清是"两个老点自己漂进 MIN_DIST，setMask 保留更老的、丢次老的"——优先级正常工作，不是 bug，是我判据表述错。
- **顺带把 coverage/分布指标也否了**（见下文追加对照节）。

### 教训

- 老点死亡是"事后标签"，提取/跟踪当帧无法预测某点将来会不会死，因此"保活"没有可操作的抓手。
- 这是继 min_eig、存活预测之后第三条被证伪的"前端特征层"线，统一指向：**飞车是运行期时序/CPU 争用，不是特征命运**。
- 代码保留在仓库里，默认关闭，零行为影响；后续不要再基于本账目去调 RANSAC/FB/边界阈值。

---

本文档记录一个 **log-only 记账实验及其结论**：旁路记录每个"老点"（已被跟踪的特征）死亡时的年龄（`age_at_death`）和死亡通道（5 条前端通道），用来验证一个假设——

> B 方向："让有效的老点多活一点"。如果长寿好点因为 RANSAC / 光流 / 边界这些**可修的流程原因**提前流失，那才是精度/稳定性的直接损失，改这些流程可能救飞车。

**结论先行：老点死亡账目对飞车零预测力。同一个包（16-19-34）在飞车 run 与稳定 run 之间，5 条通道 × 所有 age 桶的死亡分布几乎完全相同，归一化每帧死亡率也一致（飞 2.50/2.67 vs 稳 2.51）。因此不应基于本账目去调 RANSAC/FB/边界阈值来"救飞车"——飞车 run 并没有异常多杀老点。** 本实验的价值是又一个明确的负结果 + 一个默认关闭、零行为影响的记账开关。

这和 min_eig 的结论（见 `README_frontend_min_eig_logonly.md`）同性质：**飞车是运行期时序/CPU 争用的非确定性问题，与前端特征命运无关。**

## 做了什么

- 分支 `frontend-quality-logonly-20260702`。
- `parameters.h/.cpp` 新增 `FRONTEND_OLDPOINT_DEATH_LOG_ENABLE`（默认 0），读取自 YAML `frontend_oldpoint_death_log_enable`。
- `feature_tracker.cpp` 新增 `OldPointDeathRow` + `writeOldPointDeathSidecar`：
  在开关保护下，把每帧死亡的老点批量写入 `frontend_oldpoint_death.csv`，列为
  `timestamp,frame_seq,feature_id,age_at_death,death_channel,x,y`。
- 5 条死亡通道全部对准真实代码路径，快照+diff 归因，从不改 status/rejectWithF/setMask：
  - `1` = 前向光流 LK 失败
  - `2` = 反向检查 FLOW_BACK（`fb_error > FRONTEND_FB_THRESHOLD`）
  - `3` = 漂出图像边界
  - `4` = rejectWithF RANSAC（flyaway 敏感级，见 `README_frontend_ransac_reenable.md`）
  - `5` = setMask MIN_DIST 掩膜抑制
- `age_at_death` 五条通道统一语义 = "死亡前已存活帧数"（通道 4/5 在代码里减 1 对齐了 `track_cnt++` 偏移）。
- `frame_seq` 用于把"同帧成批死亡"聚合，可再 join IMU 角速度。

## 边界（没碰什么）

- 不改点集：不动 `cur_pts`/`ids`/`track_cnt`/status，也不碰 rejectWithF/setMask 本身。
- 默认关：`frontend_oldpoint_death_log_enable: 0` 时整段跳过，轨迹 bit 级不变。
- 回归脚本 `run_regression.sh` 已把本 CSV 加入清理列表（第 61 行）和每-run 拷贝列表（第 128 行），避免跨 run 覆盖丢档。

## 数据结论（负结果）

RUNS=3 全量回归（8 包，21 个飞行 run 有 CSV）。

### 天然对照实验（决定性）：16-19-34，飞/稳并存

同一个包 3 个 run：run1 飞（end_norm=73.8, max_speed=23.8）、run2 飞（91.8, 29.6）、run3 稳（1.13）。

| run | 结果 | 总死亡 | RANSAC总 | RANSAC age≥10 | MIN_DIST age≥10 | 每帧死亡率 |
|---|---|---|---|---|---|---|
| run1 | 飞 73.8 | 4233 | 1531 | 317 | 174 | 2.50 |
| run2 | 飞 91.8 | 4493 | 1619 | 355 | 175 | 2.67 |
| run3 | **稳 1.13** | 4224 | 1539 | **338** | 187 | **2.51** |

稳定 run 的 RANSAC 高龄死亡（338）正好夹在两个飞车 run（317、355）中间。所有通道、所有 age 桶，飞和不飞分布几乎相同。**同一段图像喂给前端的老点死亡账目相同，结果却一飞一稳 → 账目不预测飞车。**

### 通道 5（MIN_DIST）不是 bug

事前预测"通道 5 对老点应≈0，成规模即 bug"。实测每个包 age≥10 都有几百个通道 5 死亡。查清机制：这是**两个老点自己漂到 MIN_DIST 内，setMask 保留更老的、丢次老的**——优先级正常工作（保住了更老那个）。事前判据表述有误（把"新点不挤老点"错当成"老点永不死于掩膜"），不是代码缺陷。

## 追加对照：前端分布/覆盖指标同样无预测力（coverage sidecar）

同一批 RUNS=3 回归，复用已有的 `frontend_coverage_stats.csv`，做"漂 vs 稳"对照，验证"点铺得匀不匀 / 是否低视差"是否解释精度差异。

**跨包画像（初看像有信号）**：漂的 17-16-27（end_norm~2.2）相比稳的 16-10-48（~0.4），
coverage 更低（0.72 vs 0.81）、bottom_ratio 更高（0.40 vs 0.30）、low_motion_ratio=1.0 vs 0.9——
看似"近悬停/低视差/点落在地面"。

**但两个交叉检验把这些信号全部杀死**：

1. **同包对照（16-19-34 飞/稳）**：飞 run 与稳 run 的 `low_motion_ratio` 全是 1.000、
   coverage 全是 0.81、bottom 全是 0.35，完全相同 → 这些量对飞车零判别力。
2. **跨包对照**：最稳的包之一 16-23-14（end_norm 0.3）的 `low_motion_ratio` 也是 1.000，
   coverage 0.80 —— 和漂的包一样。所以 low_motion=1.0 既出现在最稳也出现在漂的包。
3. **聚集度（peakedness=max_cell/uniform）**：漂 2.05 vs 稳 2.07，一模一样 →
   "点聚成一团、需要网格化选址"假设当场否掉。

**结论：现有前端 coverage/分布/聚集/底部/低运动指标，没有一个能可复现地区分漂移或飞车。**
17-16-27 唯一偏低的是 coverage，但样本量 1 且被同包对照否掉作为飞车预测量，不能归因。

## 四条"前端特征层"线全部证伪

- 存活预测（window_marginalized=0）
- min_eig 质量下限（无预测力，见对应 README）
- 老点死亡账目（本文档，无预测力）
- 前端分布/覆盖指标（本节，无预测力）

**统一结论：无论"救飞车"还是"提正常精度/降算力"，前端特征层都不是杠杆。**
覆盖率、质量、分布、寿命、死亡通道全部查尽，均为负结果。飞车指向运行期时序/CPU 争用；
正常漂移（如 17-16-27 可复现 ~2.2）指向外参/时间同步/IMU 激励/初始化尺度——都不是筛点能碰的。
后续不要再在"点的筛选/保活/选址"上投入。

## 如何关掉 / 回退

- 关记账：`frontend_oldpoint_death_log_enable: 0`（默认值，零成本）。
- 不要基于本账目启用 RANSAC/FB/边界阈值调整来救飞车：数据已证明飞车 run 未异常多杀老点。
