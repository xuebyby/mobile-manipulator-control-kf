# 移动机械臂规划、状态估计与反馈控制

《人工智能与自主机器人》Topic 2 课程项目。最终交付版说明更新于 **2026-11-29**。

机器人在已知静态地图中完成取货、绕障运输和放货。项目保留原始规划与理想回放，并增加随机测量噪声下的状态估计、运动控制及重复实验。这里的“最终版”指当前交付范围，不代表已完成硬件验证或所有鲁棒性验证。

## 直接查看结果

| 入口 | 内容 |
| --- | --- |
| [随机版动画](results_random/replay.html) | 左侧直接测量反馈，右侧 KF 估计后反馈；两组均使用 PI。可切换场景和停车/同步收展，拖动时间轴 |
| [随机实验报告](results_random/report.txt) | 实验条件、完成率、误差汇总和限制 |
| [360 次逐次统计](results_random/summary.json) | 报告与 PPT 指标的原始统计依据 |
| [原始理想回放](results/demo.html) | 无 Motion Control、无测量噪声的原始规划结果 |
| [原始规划指标](results/metrics.csv) | 四个场景、四种方法的原始规划指标 |

随机动画固定展示 **种子 0**，不是全部种子的平均结果，也不是“没有噪声”。报告统计种子 0～29。动画中的底盘、关节和抓放事件来自实际执行记录；释放后货物保留在实际释放位置。

图例：蓝色是参考路径/姿态，橙色是真实机器人，粉色小圆是底盘测量，绿色小圆是反馈位置（右侧为 KF 估计），绿色方块是货物。下方显示估计误差、真实跟踪误差、关节/末端误差、余隙、推进比例和抓放时刻。

**随机版目前没有独立的三张误差曲线页面。** 旧的固定偏差前馈/闭环对照及其曲线页面已经删除，不能作为随机版结果引用。

## 系统与算法

```text
任务与地图 → 停靠位选择/A*与逆运动学 → 参考轨迹与同步调度
                                          ↓
带噪声测量 → 直接反馈或 KF 状态估计 → 前馈 + PI → 执行器 → 实际运动
                                          ↓
                              安全检查、抓放门控、指标记录
```

### 规划与时序

- 在目标周围 0.80、1.00 m 半径上各采样 16 个方向，映射到 0.20 m 栅格并筛选停靠候选。
- 八邻域 A* 规划底盘路线，以圆盘扫掠检查路径段与捷径。
- 二维两关节解析逆运动学计算抓放姿态，尝试不同弯肘及关节收展路径。
- 比较最近停靠、逐段最短、协同规划。协同评分为 `J = L + 0.18 A + 0.20/(0.15+c)`，综合底盘路程、关节行程和余隙。
- **停车收展**：行驶和收展依次执行；**同步收展**：取货前展开、取货后回收、放货前展开可与部分行驶重叠。抓放仍须满足位置和速度门槛。
- 同步窗口从允许的最大重叠逐渐缩短，直到通过连续余隙保守认证；不可重叠时按顺序执行。

### 控制与估计

- 固定朝向全向底盘使用世界坐标 x/y 速度控制；底盘前馈 + PI：`Kp=1.5, Ki=0.1`。
- 两关节前馈 + PI：`Kp=3.0, Ki=0.15`；包含速度限幅和条件积分抗饱和。
- 一阶执行器时间常数：底盘 0.08 s、关节 0.06 s；周期 0.02 s（50 Hz）。
- 最终参考速度：底盘 0.72 m/s、关节 1.4 rad/s；控制上限仍为 0.85 m/s、1.65 rad/s。
- 接近抓放时，以 smoothstep 平滑降低参考推进比例；超差减速、统一参考时钟及抓放门控协调实际执行。
- 分阶段裕量按部件实现：底盘运输及同步进出站扫掠要求 >0.10 m，机械臂接近/收展要求 >0.07 m；执行门槛 >0.06 m。规划认证位移步长为 0.006 m。
- KF 对四个运动轴分别估计位置/角度与速度，使用与一阶执行器匹配的线性模型。`R` 为测量方差；`Q` 使用 0.02² 缩放的离散加速度噪声矩阵。参数是仿真假设，未经设备辨识或最优化。

## 随机实验设置

| 项目 | 当前设置 |
| --- | --- |
| 场景 | 开放工位、窄通道、抓取侧遮挡 |
| 时序 | 停车收展 coupled、同步收展 overlap |
| 重复 | 每个条件 30 个种子，两种反馈方式，共 360 次 |
| 测量噪声 | 每周期、每轴独立零均值高斯噪声；底盘标准差 5 mm，关节 0.2° |
| 初态与执行增益 | 初始真值等于参考，增益 1；不再施加旧版固定初始偏差和 0.9 增益 |
| raw 对照 | 带噪声位置直接反馈，速度由相邻位置差分得到 |
| kf 对照 | 使用 KF 估计的位置和速度反馈 |

两组均采用 PI、相同规划、执行器、平滑减速和门控规则；同种子同控制步的噪声一致。通路封闭在原始规划中报告不可行，不纳入这 360 次控制实验。没有加入随机外力或随机执行器过程扰动。

## 已保存的实验结果

来源：[report.txt](results_random/report.txt) 和 [summary.json](results_random/summary.json)。下表不是重新运行承诺值；计算耗时依机器而异。

| 指标 | 直接测量 raw | KF |
| --- | ---: | ---: |
| 完成任务 | 0/180 | 180/180 |
| 超时 | 120 | 0 |
| 估计状态安全停止 | 60 | 0 |
| 逐次底盘估计 RMSE 的平均值 | 7.070 mm | 0.635 mm |

KF 组 180 次完整任务：平均真实底盘跟踪 RMSE **1.31 cm**，平均末端跟踪 RMSE **1.50 cm**，平均两关节综合 RMSE **0.0158 rad**；最小执行认证余隙 **7.06 cm**，最大真实抓放误差 **1.28 cm**。全局最大两关节综合误差 **0.0772 rad**、最大末端跟踪误差 **6.08 cm**，不能宣称全部峰值指标达标。

| 场景 | KF 停车收展平均时间 | KF 同步收展平均时间 | 节省 |
| --- | ---: | ---: | ---: |
| 开放工位 | 22.76 s | 18.82 s | 17.3% |
| 窄通道 | 31.68 s | 27.74 s | 12.4% |
| 抓取侧遮挡 | 32.16 s | 26.64 s | 17.2% |

### 指标解释与评价范围

- **估计误差**是估计与真值之差；**跟踪误差**是真值与当前调度后的参考之差，二者不能混用。
- `base / joint / ee` 含 `rmse、mae、maximum、final`；`joint` 是两关节误差向量范数，不是单关节统计。
- `events.*.true_error_m` 是抓放瞬间真实误差；成功还要求事件完成且真实抓放误差 ≤0.03 m。
- `min_clearance_m` 是已接受轨迹的连续保守下界；动画当前几何余隙只对应瞬时姿态。安全停止表示拒绝预测步，不表示已经碰撞。
- `completion_s` 仅对成功任务有意义；失败前缀和超时等待不宜与完整任务直接计算误差改善百分比。
- `controller_mean_ms / controller_max_ms` 只覆盖 PI 计算，不含 KF 与完整安全检查；`wall_s` 是整次仿真计算时间，不能证明全周期实时性。
- raw 的差分速度放大噪声，会使停稳判定困难。因此结果说明当前直接测量方案存在问题，不能推广为“所有不用 KF 的方案都会失败”。尚未加入低通滤波对照。
- 在线有基于估计/观测的一步检查，但**真实状态的连续轨迹和停止认证仍作为仿真保护**。没有实现完整估计状态制动认证或概率安全保证。
- 仅测试一种噪声强度，KF 模型与执行器匹配；未验证模型失配、动态障碍、自碰撞、接触动力学和硬件。180/180 不代表任意条件下保证成功。

## 运行与复现

Python 3.10+；规划、KF、控制和 HTML 生成只用标准库。所有命令在本 README 所在目录执行。已有 HTML 可直接双击离线打开。

### 最终随机版

```powershell
python mobile_manipulator.py --base-speed 0.72 --joint-speed 1.4 --planning-clearance 0.07 --transport-clearance 0.10 --arm-check-step 0.006 --out results_phase_margin
python experiments/run_random_noise.py
```

第一条重写分阶段规划的 `experiment.json` 与 `metrics.csv`；已有 `certificates.json` 是历史独立认证产物，不由此命令更新。第二条运行 360 次实验，重写 `results_random/summary.json`、`report.txt` 和 `replay.html`。若只查看交付结果，不必重新运行。

`summary.json` 保存所有运行的统计，不包含所有种子的逐周期完整记录；种子 0 回放记录嵌入 HTML。相同种子用于复现噪声，运行耗时并非固定值。

### 测试

```powershell
python -m unittest discover -s tests -p "test_*.py"
node tests/test_random_replay.cjs
```

当前有 12 项 Python 测试。Node.js 用于动画脚本选择/中途/结束渲染检查，不是实际浏览器截图视觉检查。

### 原始理想回放

```powershell
python mobile_manipulator.py --out results_rerun
python viz/build_demo.py --input results_rerun/experiment.json --output results_rerun/demo.html
```

使用另存目录保留交付的原始 `results/`。默认规划参数与最终随机版不同，不能混用两套结果作性能对照。

## 文件目录

```text
mobile_manipulator.py          规划、几何、时序、认证与命令行入口
controllers/
  base_controller.py          全向底盘前馈 PI
  arm_controller.py           关节前馈 PI
  robot_plant.py              一阶执行器和实际状态更新
  estimation.py               随机传感器读数、位置/速度 KF
  braking.py                  平滑接近和停止过程认证
  control_manager.py          执行循环、事件、安全检查、记录
  metrics.py                 误差统计
  __init__.py                 Python 包声明
experiments/
  run_random_noise.py         随机批量实验及报告/动画生成
viz/
  demo_template.html          原始理想回放模板
  build_demo.py               原始回放生成
  random_replay_template.html 随机版基础模板，由实验脚本填充
  export_video.cjs            原始规划视频导出
tests/
  test_control.py             PI、限幅、抗饱和、初态检查
  test_braking.py             减速与停止认证检查
  test_phase_margin.py        分阶段裕量检查
  test_estimation.py          噪声复现与 KF 检查
  test_random_replay.cjs      随机动画脚本检查
results/                      原始理想规划、动画、轨迹图和视频
results_phase_margin/         随机版使用的规划数据及历史认证产物
results_random/               最终随机实验报告、统计、动画
assets/cover.png              原始封面插画
presentation/                 原始同步收展 PPT
RANDOM_NOISE.txt               随机版配置补充说明
.gitignore                    缓存与临时文件忽略规则
```

## 原始演示材料与可选视频导出

[原始 PPT](presentation/Topic2_移动机械臂取放规划_同步收展版.pptx)、[协同规划视频](results/simulation.mp4)、[同步收展视频](results/simulation_overlap.mp4)及 `results/trajectory*.png` 均为原始规划成果，**未更新为随机 KF 实验**。

视频重导出需 Node.js、Playwright 和支持 H.264 的 FFmpeg：

```powershell
npm install --no-save playwright
npx playwright install chromium
node viz/export_video.cjs occluded_dock coupled
node viz/export_video.cjs occluded_dock overlap
```

该脚本读取 `results/demo.html` 并导出原始规划视频，不用于随机版。可用 `TOPIC2_FFMPEG` 指定 FFmpeg，`TOPIC2_BROWSER_CHANNEL=msedge` 选择已安装的 Edge。
