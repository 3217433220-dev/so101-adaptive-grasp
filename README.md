# SO-101 远端抓放实验 · MuJoCo

**抓取点能到，为什么夹爪还没下降就失败了？** 在这个桌面场景里，机械臂要先到达物块正上方、距桌面 80 mm 的预抓取点。保持夹爪垂直时，远端的高位姿对关节活动范围要求更高。这个实验只在逆运动学求解失败时放宽部分路径点的俯仰角，检查能否完成整轮抓放。

![从预抓取到回位的 MuJoCo 回放](figures/edge.gif)

视频中的物块起点约为 (287.3, 6.2) mm。固定垂直策略在预抓取阶段终止。自适应策略在预抓取和抬升时使用 88°，下降抓取时仍为 90°，7.78 个仿真秒完成抓放和回位。

## 配对实验

每个位置分别用两个全新仿真状态运行一次，保持模型、质量、摩擦、控制周期、轨迹时长和验收条件一致。下表统计的是整轮成功次数。

| 工作区 | 固定 90° | 自适应俯仰 | 新增成功 |
| --- | ---: | ---: | ---: |
| 远端，x = 265–300 mm | 37/100 | **100/100** | 63 |
| 常规，x = 185–250 mm | 40/40 | **40/40** | 0 |

![同一批目标坐标，左侧固定垂直，右侧自适应](figures/edge.png)

蓝点表示无需改变俯仰角即可成功，橙叉表示失败，绿点表示调整后完成。固定策略的 63 次失败均发生在预抓取逆解阶段。自适应策略在这 63 个位置的预抓取阶段分别选用 88°（33 次）、86°（25 次）和 84°（5 次）。所有 280 轮中，接触监测和掉落检测均未报警。

[逐轮 CSV](results/paired/pairs.csv) · [俯仰角选择](adaptive/task.py) · [配对实验入口](adaptive/benchmark.py) · [判定条件](src/grasp_fsm.py)

## 如何复现

使用 Python 3.11，在仓库根目录执行以下命令。无窗口运行只需要已安装的依赖和仓库内的模型。

```bash
python -m pip install -r requirements.txt
python -m adaptive.demo --vertical
python -m adaptive.demo
python -m adaptive.demo --viewer
```

前两次运行使用同一位置（种子 410000）。第一条演示应输出 `pregrasp` 和 `ik_failed`，第二条应输出 成功记录（`'success': 1`）。交互窗口和 GIF 需要 OpenGL。用 `--seed 410001` 可换一个远端目标。

```bash
python -m unittest discover -s tests -v
python -m adaptive.benchmark results/recheck --workers 3
python -m adaptive.plot results/recheck/pairs.csv results/recheck/edge.png
python -m adaptive.demo --gif results/recheck/demo.gif
```

批处理要求使用新目录。原始双物体分类演示可用 `python -m scripts.demo sort --viewer` 查看。

## 控制方法与边界

1. 读取仿真物体位置，有限状态机依次执行预抓取、接近、下降、夹持、抬升、搬运、释放和回位。基线使用带关节限位的阻尼最小二乘逆解和五次多项式关节轨迹。
2. [自适应策略](adaptive/task.py)优先尝试 90°。仅当预抓取、接近或抬升的逆解失败时，从上一指令姿态依次尝试 88°、86°、84°、82°、80°，执行首个收敛解。每次最多迭代 80 步，放宽姿态会增加最坏情况下的求解开销。
3. 下降抓取和放置保持垂直。无解、超时、失去夹持均按原判据终止。成功要求双侧接触、抬升至少 35 mm、物体中心落入半径 35 mm 的目标区并保持稳定、机械臂回位。碰撞另行记录。
4. 两组 y 均在 −70 至 60 mm 间均匀采样。使用固定朝向的 32 × 32 × 40 mm 方块，质量 30 g，指面摩擦系数 1.0。数据仅反映这组仿真条件，物体位置来自仿真真值。视觉定位和实机表现尚未验证。

[历史基线](results/final/summary.csv)中远端工作区成功 10/24，据此提出本次实验。先用种子 3701–3724 做开发验证，再固定策略，用 410000–410099 和 420000–420039 做上表的配对测试。历史 360 轮与本次结果分开保存。

## 来源与贡献

- 机械臂的 MJCF 和网格来自 [MuJoCo Menagerie 的 The Robot Studio SO-101 模型](https://github.com/google-deepmind/mujoco_menagerie/tree/526cc497b73413ecd990200b926be9357c6e6b26/robotstudio_so101)，保留[上游说明](assets/robotstudio_so101/README.md)和 [Apache-2.0 许可](assets/robotstudio_so101/LICENSE)。
- 本项目在上述模型上增加桌面场景、抓放状态机、轨迹控制、远端姿态调整与配对评测。抓放流程参考 [Robotics Antigravity 的任务示例](https://github.com/google-deepmind/robotics-antigravity-plugin/tree/771c75e318656c770d4acfc0e4b92935d8bf4620/plugins/robotics/skills/pick-and-place)。代码实现、实验运行与整理使用了 OpenAI Codex 辅助。
