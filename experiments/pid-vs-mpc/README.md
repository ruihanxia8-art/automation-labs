# PID vs MPC：差速轮轨迹跟踪的量化对比

在同一个差速轮运动学模型、同一条参考路径、同一初始位姿下，对比 **PID** 与 **MPC** 两种轨迹跟踪控制器的表现，用无界面脚本输出可复现的数字，而不是靠肉眼看动画。

## 上游与版权

- 上游项目：[KoKoLates/differential-wheeled-robots](https://github.com/KoKoLates/differential-wheeled-robots)（MIT，作者 Po-Ting Ko）
- 固定 commit：`3be876867d9a914113f05187b19a8d82c31b96fa`
- 本实验**不修改上游代码**：`Robot`、`PID`、`MPC` 与路径生成器全部直接 import 上游实现；扩展只在 `metrics.py`（headless 驱动 + 指标计算）。

## 环境与安装

```powershell
# 1. 拉取上游到 ./upstream（已 gitignore）
pwsh -File setup.ps1

# 2. 安装依赖
pip install -r requirements.txt
```

## 运行

```powershell
python metrics.py --path square     # 方形路径（默认）
python metrics.py --path circle     # 圆形路径
python metrics.py --path map --map upstream/map/maps/map02.txt
```

产物写入 `results/`：`summary.json`、`steps_pid.csv`、`steps_mpc.csv`、`trajectory.png`、`error.png`。

## 指标定义

| 指标 | 定义 | 为什么不用上游自带的 |
|---|---|---|
| `cross_track_error` | 机器人到**参考折线**的最近距离 | 上游演示画的是"到当前目标点的距离"，转过弯后恒为 0，掩盖了切角 |
| `cross_track_mean / rms / max` | 上述误差的均值 / 均方根 / 最大值 | 均值看整体贴合，max 暴露转角超调 |
| `path_inefficiency` | 实际路径长 ÷ 参考路径长 | 小于 1 说明切角，大于 1 说明绕路 |
| `steps / sim_time_s` | 完成全部路点所需步数 / 仿真时间（dt = 0.5 s） | 反映收敛快慢 |

## 基线结果（方形路径，边长 250 px，步距 30，阈值 15 px）

| 控制器 | 步数 | 仿真时长 | 路径长 | 路径效率 | 平均横向误差 | RMS | 最大误差 |
|---|---|---|---|---|---|---|---|
| PID | 217 | 108.0 s | 966.5 px | 0.966 | **0.46 px** | **1.075** | **4.07** |
| MPC | 201 | 100.0 s | 971.6 px | 0.972 | 0.589 px | 1.513 | 5.92 |

> 参考路径为闭合方形（周长 1000 px），路径效率 = 实际路径 / 1000。

![轨迹对比](results/trajectory.png)

## 观察

1. **MPC 收敛更快**：少用 16 步（约 8 s）完成同一路径，说明它对目标点的推进更激进。
2. **但转角更差**：最大横向误差 5.92 px vs 4.07 px，超调集中在四个直角处——上游 MPC 的权重是写死的（`Q=diag(1,1)`、`R=diag(0.01,0.01)`、`window=5`），没有针对本路径整定。
3. **PID 更平滑**：路径效率 0.976 说明它轻微切角，误差分布稳定；这是 `Kp_v=0.5, Kd_v=0.1, Kp_w=0.9, Kd_w=0.1` 的整定结果。

## 调参实验

上游的 MPC 权重是写死的。本实验只动两个旋钮，其余（路径、起点、步长、阈值）全部与基线一致：

- `window`：预测步数（5 → 8）
- `Q`：位置误差权重（1 → 10 / 50 / 200）

```powershell
python tune.py --upstream ..\..\..\probe\pid-mpc   # 或 --upstream upstream
```

### 参数敏感性

`window=8` 时（同一路径）：

| Q | 平均横向误差 | 最大误差 |
|---|---|---|
| 1 | 0.295 px | 3.212 px |
| **10** | **0.235 px** | 3.769 px |
| 50 | 0.299 px | 3.191 px |
| 200 | 0.495 px | 5.054 px |

`window=5` 时，Q 从 1 扫到 200 误差都在 0.589–0.625 px 之间——**预测窗口比权重更关键**；Q 过大（200）反而因为过度惩罚而抖动。

### 改前 / 改后

| 配置 | window | Q | 平均横向误差 | RMS | 最大误差 | 步数 | 仿真时长 |
|---|---|---|---|---|---|---|---|
| PID 基线 | – | – | 0.460 px | 1.075 | 4.067 px | 217 | 108.0 s |
| MPC 基线 | 5 | 1 | 0.589 px | 1.513 | 5.922 px | 201 | 100.0 s |
| **MPC 调参后** | **8** | **10** | **0.235 px** | **0.695** | **3.769 px** | **201** | **100.0 s** |

相对 PID 基线：**平均横向误差 −48.9%**，最大误差 −7.3%，完成时间仍少 7.4%（201 vs 217 步）。

![改前改后轨迹](results/tuned_compare.png)
![参数扫描](results/tuning.png)

### 一个负结果（同样值得记录）

进弯限速（`|w| > 1.0 rad/s` 时把 `v` 按系数降低）在 4 档系数下结果完全相同——说明这条路径上角速度峰值始终低于 1.0 rad/s，阈值从未触发。下一轮要么把阈值降到 0.3，要么改成按参考路径曲率触发。

## 下一轮实验

- [ ] 进弯限速改为按曲率触发，阈值 0.3 rad/s，观察最大误差能否降到 3.5 px 以下
- [ ] 在圆形路径上重复同一组参数，检查结论是否只对方形成立
- [ ] 记录单步求解耗时（`window` 增大带来的算力代价），补一张"误差 vs 耗时"的帕累托图

## 复现清单

- [ ] `pwsh -File setup.ps1` 成功（upstream 到指定 commit）
- [ ] `pip install -r requirements.txt` 成功
- [ ] `python metrics.py --path square` 输出与上表一致（容差 ±0.05 px）
- [ ] `python tune.py --upstream ..\..\..\probe\pid-mpc` 输出与"改前/改后"表一致
- [ ] `results/trajectory.png` 中两条轨迹贴合参考方形

> 数字来自本机 Windows 11 + Python 3.12 的一次运行；控制器是确定性的，重复运行应得到相同结果。
