# RobotAgent · 双视角机械臂抓取与入篮

**Python · RGB triangulation · LIBERO · Skill execution**

在自定义 LIBERO-10-0 仿真中，机械臂先将番茄酱罐放入篮筐，再放入字母汤罐。系统用外部与腕部 RGB 图像估计目标位置，执行抓取、提升复核与投放，最后读取仿真环境的任务判定。

[40 秒演示 · MP4](docs/RobotAgent_Demo.mp4) · [逐轮结果 · CSV](docs/Day31C_30.csv) · [三角定位源码](engine/13_auto_localization.py) · [离线核验源码](robotagent/replay.py)

| 实验 | 结果 | 测量范围 |
|---|---:|---|
| 新布局首轮评测 | **24 / 30（80%）** | 固定十步计划，同一任务和摆放范围 |
| 历史预设布局回归 | 44 / 50（88%） | 开发阶段历史记录，单独统计 |
| 离线定位复现 | 30 / 30 一致 | 包含 3 组正确复现的定位中止 |
| 实时规划演示 | 459 步成功 | Qwen3.8-Flash，Seed 1，单轮关键帧视频 |

## 离线运行

推荐 Linux、Python 3.11。在仓库根目录执行以下命令。无需模型密钥、GPU 或仿真环境。

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python . check
```

预期末尾出现 `离线双视角定位复现 30/30` 和 `CHECK PASS`。此命令重新推理图像并比对历史记录，不会重新抓取。需要单独核验存档或运行测试时使用下面的命令。

```bash
python . audit
python -m unittest discover -s tests -v
```

## 系统设计

![双视角感知与双罐操作流程](docs/Architecture.png)

1. **计划校验**　固定目标和十步顺序，按白名单将结构化动作绑定到本地技能。实时规划演示属于独立实验。当前入口读取冻结计划，不发送模型请求。
2. **双视角感知**　根据颜色、连通域与罐盖形状筛选候选。用两条世界射线最近点的中点估计位置，检查射线夹角与重投影误差。
3. **控制与反馈**　扫描篮口，对两只罐头依次抓取、提升复核和投放。最终成功以 SDK 判定为准。

## 失败分析

- 31010、31013、31019 无法唯一确认汤罐，未启动抓取。三次均计入分母。
- 31003、31025、31027 通过提升复核，释放后未通过终评。现有证据无法确定具体落点或失败原因。
- 24 次成功回合的平均步数为 456.8，预算 520 步。未验证未见类别、真实机械臂或实时规划的总体成功率。

## 仿真演示（可选）

完整仿真另需项目原有的 uni_robot_agent、RoboUse、LIBERO、GPU 及含 verifier 的冻结任务副本。它们未随仓库分发。在有原始环境的服务器上运行，替换示例路径为包含 day31b_48feu6q9 目录的项目根目录。

```bash
python . demo --layout 1 --simulate --project /path/to/original-project
```

布局 1 对应 Seed 31001，原工程入口复测为 464 步成功。复测结果独立保存，不加入 30 组统计。

## 目录与数据来源

- [入口](__main__.py) 和 [robotagent](robotagent) 负责参数、运行时、离线核验和单轮部署。
- [engine](engine) 保留实验脚本的原始文件名和动态依赖。仅使用根目录入口，单个历史脚本可能引用旧路径、网络服务或缺失的实验文件。部分模块依赖 Linux。
- [assets](assets) 保留本项目的固定计划、60 张仿真初始图、相机参数和核验字段。原始 SDK 日志已裁剪，记录目录已改名。新 lock.json 对应当前分发文件。不要手动格式化冻结引擎脚本。
- [docs](docs) 包含视频、架构图和评测数据。视频为无声仿真关键帧。
- [tests](tests) 提供离线回归测试。历史预设与实时规划的完整实验存档未包含在仓库中。

本项目使用 [LIBERO](https://github.com/Lifelong-Robot-Learning/LIBERO) 仿真任务。使用或再分发第三方组件、仿真素材前请核对相应条款。
