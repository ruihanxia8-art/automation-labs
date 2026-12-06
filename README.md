# automation-labs

自动化方向的实验合集：每个实验都是「复现一个公开基线 → 做一处自己的改动 → 用同一条路径下的量化指标对比」。

目标不是堆项目，而是让每个实验都能回答三个问题：**基线是什么、我改了什么、数字变化多少**。

## 实验列表

| 实验 | 方向 | 基线 | 状态 |
|---|---|---|---|
| [`pid-vs-mpc`](experiments/pid-vs-mpc) | 差速轮轨迹跟踪控制 | [KoKoLates/differential-wheeled-robots](https://github.com/KoKoLates/differential-wheeled-robots)（MIT） | 基线 + 调参完成：平均横向误差 0.235 px（较 PID 基线低 48.9%） |

## 方法论

1. **复现**：只 clone 公开仓库、按上游 README 跑通，不修改上游代码；
2. **度量**：自己写无界面（headless）的评测脚本，固定路径、固定步长、固定初始位姿，输出可复现的 CSV / JSON / 图片；
3. **改进**：只改一个变量（控制器参数、代价函数、阈值…），其余全部固定；
4. **对比**：同一条路径下跑改前 / 改后，报告均值、RMS、最大值和路径长度；
5. **署名**：所有基于他人的部分在实验 README 里写清 upstream 链接、commit 和 License。

## 环境

- Windows 11 / Ubuntu 22.04，Python 3.12
- 每个实验的依赖见其 `requirements.txt`
- 图形演示需要桌面环境；评测脚本在无界面环境（服务器 / CI）可直接运行

## 目录约定

```
experiments/<name>/
├─ README.md          # 复现说明、改动点、结果表
├─ metrics.py         # headless 评测脚本
├─ setup.ps1          # 拉取上游代码到 upstream/（已被 gitignore）
├─ requirements.txt
└─ results/           # summary.json、CSV、图片
```

## 许可证

本仓库代码 MIT，见 [LICENSE](LICENSE)。各实验引入的第三方代码保留其原始 License，见对应实验的 README。
