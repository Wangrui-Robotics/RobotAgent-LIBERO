# RobotAgent · 双视角机械臂抓取与入篮

在自定义 LIBERO 仿真中，机械臂根据外部和腕部相机画面定位两个罐头，先后将番茄酱罐和字母汤罐放入篮子。固定十步计划在 **30 个新布局中首次运行成功 24 次（80%）**。

**[观看 33 秒双视角连续录像](docs/RobotAgent_31001_Demo.mp4)** · [40 秒实时规划关键帧演示](docs/RobotAgent_Demo.mp4) · [逐轮评测数据](docs/Day31C_30.csv)

连续录像左侧为外部相机，右侧为腕部相机。前 31 秒为仿真画面，最后 2 秒为定格。该回合使用固定计划，Seed 31001，SDK 判定成功，用时 464 步。录像器的初始画面像素匹配未通过，视频仅用于展示。该布局已计入 30 组评测，复测不增加样本数。

![系统架构](docs/Architecture.png)

## 项目实现与上游分工

项目基于 [UniRobotAgent](https://github.com/Open-RUA/uni-robot-agent)、RoboUse 和 [LIBERO](https://github.com/Lifelong-Robot-Learning/LIBERO) 的接口、仿真环境与任务判定机制。以下代码展示本项目的集成与实验工作。

- **任务规划** · [计划检查](engine/50_plan_check.py)与[技能绑定](engine/53_skill_binding.py)将语言模型输出映射到可执行步骤。批量评测使用冻结计划，避免每轮规划变化干扰布局对比。
- **双视角定位** · [视觉定位](engine/13_auto_localization.py)与[汤罐复核](engine/57_soup_recheck.py)结合像素候选、相机标定、空间射线和重投影误差。候选不唯一时停止。
- **抓取与投放** · [夹爪检查](engine/59_gripper_check.py)和[投放对齐](engine/62_high_align.py)利用动作反馈检查抓取及投放过程。最终结果以 SDK 为准。
- **评测** · [离线回放](robotagent/replay.py)从双视角初始图重算定位，核对任务记录、步骤与历史结果。

## 如何读实验结果

| 实验 | 结果 | 范围 |
|---|---|---|
| 新布局首轮 | 24/30 成功 | 同任务、同摆放范围，固定计划 |
| 历史布局回归 | 44/50 成功 | 开发阶段记录，单独统计 |
| 离线定位复现 | 30/30 一致 | 其中 3 组重现定位中止 |
| 实时生成计划 | Seed 1，459 步成功 | Qwen3.8-Flash 单次演示 |

**6 个未通过案例** · 31010、31013、31019 在定位阶段无法唯一确认汤罐，均为零步。31003、31025、31027 通过两轮提升复核，但第二罐释放后 SDK 未判成功。需要额外的落点和稳定后位姿数据来判断原因。全部 6 组均计入分母。结果不代表新任务、实时规划批量运行或真机成功率。

## 离线复现

在仓库根目录使用 Linux 或 WSL，建议 Python 3.11 或 3.12。无需 GPU、模型密钥或仿真服务。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python . check
python . audit
python -m unittest discover -s tests
```

默认运行 check。它重算定位并核验记录，audit 仅核验记录。预期可见 24 PASS、3 FAIL、3 ERROR，核验通过显示 CHECK PASS。

## 可选的仿真回合

完整仿真需要原服务器上的 SDK、RoboUse、LIBERO、GPU 和带 verifier 的 day31b_48feu6q9 任务目录，均未随仓库提供。仅在已配置的原环境中执行，替换项目路径。

```bash
python . demo --layout 1 --simulate --project /path/to/original-project
```

## 目录和数据说明

- [robotagent](robotagent/) 提供运行入口所用的加载、核验与演示逻辑。
- [engine](engine/) 保留有动态依赖的历史脚本。请从根目录运行，部分历史脚本依赖旧路径或网络接口。
- [assets](assets/) 包含冻结计划、60 张初始图、标定参数和裁剪后的历史核验数据。仅保留末次动作摘要和必要的 SDK 字段。lock.json 对应本次分发文件，修改引擎文件会影响校验。
- [docs](docs/) 保存视频、架构图和评测 CSV。[tests](tests/) 提供离线回归测试。

历史回归和实时规划实验的完整存档未随仓库分发。使用第三方组件与仿真素材时请核对上游许可。
