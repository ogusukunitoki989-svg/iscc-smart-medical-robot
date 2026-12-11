# 部署、运维与导航调参实战指南

本文档汇总 2026 ISCC 智慧医运机器人对抗赛现场调试与比赛的实战环境自检、运维流程、ROS 诊断命令以及导航栈调参经验。

---

## 〇、发车前环境快速自检

首次部署或换机上车前，建议先跑一遍 30 秒环境自检，确认硬件设备与依赖全部就绪：

```bash
# 1. 检查 ROS 版本与工作空间环境
echo "ROS_DISTRO=$ROS_DISTRO"
rospack find turn_on_wheeltec_robot usb_cam teb_local_planner

# 2. 检查下位机串口与摄像头设备节点
ls -l /dev/wheeltec_controller /dev/video0
v4l2-ctl -d /dev/video0 --list-ctrls | grep -E "exposure|white_balance"

# 3. 检查 Python 视觉与 MD5 导出依赖
python -c "import cv2, numpy, pyzbar, openpyxl; print('Python deps OK')"

# 4. 检查离线语音播放通路
aplay -q ~/wheeltec_robot/src/turn_on_wheeltec_robot/audio/kongxian.wav
```

---

## 一、五终端标准运行流程

调试与正式比赛建议按严格顺序依次打开终端；**每次使用 `Ctrl+C` 终止节点后，下次启动前务必重新执行 `source devel/setup.bash`**，避免偶发性环境变量或节点异常。

### 终端 1：关闭桌面服务以释放算力（比赛推荐）

关闭 NoMachine 与 Xorg 桌面可显著降低工控机 CPU 占用（注意：执行后将断开 NoMachine 远程桌面连接，建议通过 SSH 操作）：

```bash
sudo /usr/NX/bin/nxserver --shutdown
sudo systemctl stop lightdm
```

如需在赛后恢复桌面环境：

```bash
sudo systemctl start lightdm
sudo /usr/NX/bin/nxserver --startup
```

### 终端 2：启动底盘、雷达与导航栈

```bash
cd ~/wheeltec_robot
source devel/setup.bash
roslaunch turn_on_wheeltec_robot navigation.launch
```

等待 `move_base` 与 `amcl` 完全启动且终端无报错后再开启下一个终端。

### 终端 3：启动摄像头与双板视觉识别

```bash
cd ~/wheeltec_robot
source devel/setup.bash
roslaunch usb_cam usb_cam-test.launch
```

> 注意：`usb_cam-test.launch` 已内部 `<include>` 了 `board2.launch`，请勿单独重复启动 `board2.launch`。

### 终端 4：启动任务主控脚本

确认终端 2 与终端 3 运行正常后再启动主控（部署新版本前记得赋权并清理旧 `.pyc`）：

```bash
chmod +x ~/wheeltec_robot/src/turn_on_wheeltec_robot/scripts/new_all_11.py
cd ~/wheeltec_robot
source devel/setup.bash
rosrun turn_on_wheeltec_robot new_all_11.py
```

### 终端 5：赛后解析任务 MD5 记录

比赛结束、在终端 4 按 `Ctrl+C` 停止主控（触发自动导出 `task_md5.xlsx`）后执行：

```bash
python ~/Desktop/crack_task_md5.py
```

### 常用板二手动触发调试命令

```bash
~/b2 idle
~/b2 10
```

---

## 二、ROS 节点图与 TF 树诊断

在启动全部必要节点后，可使用以下命令排查节点连通性与坐标系变换：

```bash
# 查看完整计算图（建议勾选 Nodes/Topics (all)）
rosrun rqt_graph rqt_graph

# 检查 /tf 与 /tf_static 话题
cd ~/wheeltec_robot
source devel/setup.bash
rostopic list | grep -E '^/tf$|^/tf_static$'
rostopic echo -n 1 /tf

# 导出 TF 树 PDF 拓扑图
rosrun tf view_frames
xdg-open frames.pdf
```

---

## 三、导航与 TEB 局部规划调参指南

所有导航配置文件均位于 `turn_on_wheeltec_robot/` 目录下，按作用层级分为三类：

### 1. 车型相关参数 (`params_costmap_car/param_mini_akm/`)

- `costmap_car_params.yaml`：调整膨胀层与代价值衰减，重点参数为 `cost_scaling_factor` 与 `inflation_radius`。
- `teb_local_planner_params.yaml`：调整阿克曼底盘的运动学约束，重点为最大线速度、角速度、线加速度与角加速度。

### 2. 通用代价地图参数 (`params_costmap_common/`)

除 `costmap_common_params_pure3d.yaml` 外，其余配置文件均在实际导航中生效：
- `costmap_common_params.yaml` / `global_costmap_params.yaml`：基础配置一般保持稳定，无需频繁改动。
- `local_costmap_params.yaml`：当工控机负载较高或出现 TF 轻微延迟时，可适当调整 `transform_tolerance`。

### 3. 核心导航栈参数 (`params_nav_common/`)

- `base_global_planner_param.yaml`：可按场地通路特征调整 `use_dijkstra` 等全局搜索策略。
- `move_base_params.yaml`：控制规划频率、恢复行为与超时策略。
- `teb_local_planner_params.yaml`：优化空间极大，**尤其是到点位置/航向容差（`xy_goal_tolerance`、`yaw_goal_tolerance`）必须与主控脚本（`new_all_11.py`）中的到点判断和停靠逻辑联合调试**，才能兼顾高速通行与扫码/取送停靠精度。

---

## 四、视觉节点现场微调要点

无需修改 Python 代码，直接调整 `usb_cam/launch/usb_cam-test.launch` 与 `board2.launch` 中的 ROS 参数即可适配现场光照：

- **板一 (`qr_scanner_car1`)**：
  - `exposure_governor` / `exposure_ladder` / `exposure_base`：控制 ROI 自动调光阶梯曝光范围。
  - `board_binary_threshold`：`0` 表示 Otsu 自动阈值；光线稳定但反光特殊时可改为正数固定阈值（如 `90`）。
  - `required_confirmations` / `scan_timeout`：控制多帧确认次数与单次扫描超时时间。
- **板二 (`board2_scanner_car1`)**：
  - `min_score`（默认 `0.55`）：数字模板余弦相似度阈值。
  - `vote_frames`（默认 `3`）：连续一致帧数防抖。
  - `decide_timeout`（默认 `7.0`）：单次判别超时时间（超时兜底放行，确保赛场不卡死）。

---

## 五、备赛方法论与六大实战避坑经验

### 实车迭代五步闭环

1. **建图换图**：严格核对栅格地图分辨率（resolution）与原点（origin）对齐。
2. **点位标定**：遥控小车精准停靠到位后再记录位姿坐标，绝不凭肉眼盲填。
3. **参数调优**：按 `TEB` → `costmap` → `AMCL` 顺序分层调参。
4. **日志排障**：先读运行日志算清每一段航路与停靠的“时间账”，再动手改代码。
5. **回归校验**：每次改动后跑完整回归与不变量检查。

> **四条调试铁律**：日志说话（先算时间账再动手）、一次一变量（每次只改一个旋钮跑对照）、先复现再修（能稳定复现再改动并回归）、版本对拍（上车前后核对 MD5，防止桌面旧副本覆盖车上实测点位）。

### 六个最容易踩的实战坑

| 坑位 | 常见现象与根因 | 解决策略 |
| :--- | :--- | :--- |
| **1. 容差层级倒挂** | 上层主控停框判定比 `move_base / TEB` 更严格，导致阿克曼小车在目标点附近反复微调死锁 | 上层到达容差务必比底层规划器**松一档**，并采用“位置 + 停稳/朝向”双重锁 |
| **2. 判据语义混淆** | 把“发点满 3 秒”误当成“停稳满 3 秒”，引发提前放行或莫名倒车 | 明确区分导航开始计时与真正停稳后的计时起点 |
| **3. 贴墙点位不可达** | 扫码点或取样点离障碍物余量仅 ~1 cm，TEB 局部代价地图判定该点不可达，导致开机直接卡死 | 标定所有停靠点时结合膨胀半径预留充足安全余量 |
| **4. 自发光屏曝光陷阱** | 识别板一是自发光显示器，按整帧画面亮度均值自动测光会导致屏幕局部严重过曝、二维码一片白 | 启用 ROI 局部测光阶梯调光，结合真实实拍帧分布确定曝光档位 |
| **5. 副本版本漂移** | 电脑桌面旧版坐标/脚本直接拷贝上车，悄悄覆盖了车上刚标定好的最新点位 | 部署前先用 MD5 校验车端与本地版本，并统一以车端验证过的版本为基线 |
| **6. 注释与数值脱节** | 代码注释写“等待 3 秒”，实际参数已改成 `2.0`，排查逻辑时被注释误导 | 调参和排障始终以代码真实数值和运行日志为准，改数值同步改注释 |
