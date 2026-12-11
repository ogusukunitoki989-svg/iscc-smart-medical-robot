<div align="center">

# 2026 ISCC 智慧医运机器人对抗赛系统

**自主医疗样本送检 ROS 机器人工程 · 智检协运**

[![Award](https://img.shields.io/badge/2026_ISCC-全国一等奖-D93025?style=for-the-badge)](https://github.com/ogusukunitoki989-svg/iscc-smart-medical-robot)
[![Hardware](https://img.shields.io/badge/Platform-自制小车（非套件）-1A73E8?style=for-the-badge)](#二硬件平台非套件自制小车-vs-标准套件车)
[![ROS](https://img.shields.io/badge/ROS-Melodic%20%2F%20Noetic-22314E?style=for-the-badge&logo=ros&logoColor=white)](#五环境配置与快速上手)
[![Lang](https://img.shields.io/badge/Code-Python%20%7C%20C%2B%2B-188038?style=for-the-badge)](#四目录结构与核心接口)

<p>
  <a href="#一比赛原理与制胜策略">比赛原理</a> •
  <a href="#二硬件平台非套件自制小车-vs-标准套件车">自制车 vs 套件车</a> •
  <a href="#三五层系统架构与技术拆解">五层架构</a> •
  <a href="#四目录结构与核心接口">目录与接口</a> •
  <a href="#五环境配置与快速上手">环境与部署</a> •
  <a href="#六实战排障与踩坑精华">踩坑精华</a>
</p>

</div>

---

本仓库为 **2026 年 ISCC 智能安全赛——智慧医运机器人对抗赛**（同源场景涵盖 CRAIC 智慧药房）的完整机器人端核心工程代码，最终**荣获 2026 年 ISCC 全国一等奖**。

整车采用团队**自主搭建的非套件自制阿克曼小车**，软件基于 ROS 导航栈与视觉框架深度二次开发，完整打通了**激光雷达定位导航、板一任务二维码识别与干扰样本甄别、板二忙闲状态解析、任务收益调度、裁判系统实时上报、离线语音播报及 MD5 完整性校验**全流程闭环。软件架构同时兼容标准阿克曼商业套件车与同构型自制底盘。

---

## 一、比赛原理与制胜策略

### 1. 赛项设定：模拟医院“体检 → 化验”全自主转运

比赛要求机器人在 **无任何人工干预** 的条件下，于封闭模拟医院场地内自主完成样本领单、取样、状态判别、动态避障送检及安全校验全链路任务。赛制采用 **小组赛 + 淘汰赛（1V1 分场跑、纯比分）**。

| 核心参数 | 赛场规格 | 核心能力考察 |
| :---: | :---: | :--- |
| **场地尺寸** | `4.5 m × 4.5 m` | 狭窄通道（`700~850 mm`）阿克曼高精度规划与停框 |
| **单场时限** | `180 s`（3 分钟） | 路径时间最优规划与每段航程秒级预算管理 |
| **配送总量** | `8` 个医疗样本 | 多样本批量组合调度与高效往返 |
| **满分标准** | `100` 分 | 导航 + 视觉识别 + 任务调度 + 语音交互 + **信息安全（MD5）** |

### 2. 场地结构与单趟五步任务链

<div align="center">
  <img src="docs/images/arena_map.png" alt="4.5m x 4.5m 智慧送检场地平面与尺寸图" width="680" />
  <br />
  <sub>4.5 m × 4.5 m 智慧送检区平面尺寸图（单位：mm）—— 包含起点、识别板一、体检区 A/B/C、识别板二与化验区 1~4 窗口</sub>
</div>

<br />

机器人每一趟完整任务遵循严格的 **5 步闭环**：

1. **识别板一（扫码领单与抗干扰）**：驶入扫码点读取四格二维码任务板，解析有效样本任务（窗口组合 + 目标化验号），同时甄别伪造、遮挡或非法载荷的**干扰样本**并语音播报剔除。
2. **体检区（A / B / C 窗口取样）**：依据任务清单依次停靠对应体检窗口，满足位姿与停稳判据后触发取样语音播报。
3. **识别板二（化验区状态判别）**：读取状态显示屏判断化验区当前为**空闲**或**忙碌（需等待 `n` 秒，`n = 5~10`）**，完成语音播报并按规执行快速通过或精准等待。
4. **化验区（1~4 窗口送检与避障）**：绕行场地内动态移动障碍物，停靠目标化验窗口完成送达播报，随后返回扫码点开启下一趟。
5. **裁判系统与安全校验**：全程通过局域网向裁判端实时上报位姿、速度、识别结果与当前任务；每次识别输出同步生成 **MD5 完整性记录**，赛后通过校验工具完成防篡改对账。

### 3. 评分结构与夺冠策略

> **核心策略：时间是唯一敌人，不犯规 > 抢分。**

<table>
  <tr>
    <th align="left">计分项</th>
    <th align="center">分值规则</th>
    <th align="left">夺冠执行策略</th>
  </tr>
  <tr>
    <td><b>样本配送（上限 48 分）</b></td>
    <td align="center">单 <code>+8</code> / 双 <code>+12</code> / 三 <code>+18</code></td>
    <td><b>3 趟送完 8 样本（3+3+2）</b>：队列按收益排序（<code>ABC &gt; BC &gt; AC = AB</code>），优先跑三样本吃满批量红利</td>
  </tr>
  <tr>
    <td><b>干扰样本甄别 + 播报</b></td>
    <td align="center"><code>+8</code></td>
    <td>严格白名单精确比对（仅放行 <code>A/B/C/AB/AC/BC/ABC</code>），拦住如 <code>ACD</code> 等肉眼难辨的伪造码</td>
  </tr>
  <tr>
    <td><b>避开移动障碍物</b></td>
    <td align="center"><code>+8</code></td>
    <td>激光雷达实时更新局部代价地图膨胀层，TEB 局部规划动态绕障</td>
  </tr>
  <tr>
    <td><b>取样 / 送达语音播报</b></td>
    <td align="center"><code>+2</code> / 次</td>
    <td>离线预合成 <code>.wav</code> + <code>aplay</code> 触发，严格匹配赛题句式与时机</td>
  </tr>
  <tr>
    <td><b>板二状态动作正确</b></td>
    <td align="center"><code>+4</code> / 次</td>
    <td>空闲 3 秒内通过、忙碌精准等待 <code>n</code> 秒；极端读不出时超时兜底放行，绝不卡死</td>
  </tr>
  <tr>
    <td><b>MD5 完整性校验</b></td>
    <td align="center"><code>+4</code> / 次</td>
    <td>记录每趟识别 MD5 链并在结束时自动落盘，赛后一键脚本还原核验</td>
  </tr>
  <tr>
    <td><b>犯规扣分红线</b></td>
    <td align="center">碰撞 <code>-2</code> / 出框 <code>-1~-3</code></td>
    <td>停框启用<b>位置 + 停稳/朝向双重锁</b>，宁稳勿撞，把 180 s 预算拆解到每腿每秒</td>
  </tr>
</table>

---

## 二、硬件平台：非套件自制小车 vs 标准套件车

竞赛常见方案多采用现成商业阿克曼小车套件（如 Wheeltec Mini AKM 系列）；本项目则采用团队**自主搭建的非套件自制小车**征战 2026 ISCC 全国总决赛并斩获国一，同时在软件层保持对阿克曼标准套件车接口的完整兼容。

<table>
  <tr>
    <td width="50%" align="center" valign="top">
      <img src="docs/images/custom_robot_car.jpg" alt="2026 ISCC 国一非套件自制小车实拍" height="260" />
      <br />
      <b>我们的参赛平台：自制阿克曼小车（非套件）</b>
      <br />
      <sub>ISCC 2026 全国总决赛实拍 · 硬件选型与制作教程后续补充</sub>
    </td>
    <td width="50%" align="center" valign="top">
      <img src="docs/images/kit_robot_car.png" alt="标准阿克曼商业套件车示意图" height="260" />
      <br />
      <b>常见参照平台：标准阿克曼商业套件车</b>
      <br />
      <sub>典型 Wheeltec Mini AKM 构型 · 本仓库导航与视觉代码同样兼容</sub>
    </td>
  </tr>
</table>

### 阿克曼底盘通用规格与下位机闭环原理

无论是标准套件车还是我们的非套件自制车，核心控制架构均遵循统一的 **上下位机分层闭环**：

- **计算与系统**：4 核 1.5 GHz / 4 GB 级嵌入式上位机，运行 `Ubuntu 18.04 + ROS`（兼容 Melodic / Noetic）。
- **底盘与传感**：阿克曼构型（前轮舵机转向 + 后轮电机驱动），集成 2D 激光雷达、USB 单目摄像头、板载 IMU 与 GMR 编码器。
- **控制闭环**：`cmd_vel`（上位机） → 串口下发 → 下位机阿克曼转角/曲率解算 → 舵机 PWM 转向 & 电机驱动 → GMR 编码器速度反馈闭环修正误差。**上位机只负责“走多快、转多少”，下位机保证“真的走到”。**

### 非套件自制车 vs 标准套件车对比

| 对比维度 | 我们的非套件自制小车 | 标准商业套件车（如 Mini AKM） |
| :--- | :--- | :--- |
| **整车形态与结构** | 自主选型与机械装配（自制底板、激光雷达支架、前视相机与无线模块按赛场视野定制排布） | 厂商一体化成型机箱，传感器安装位固定 |
| **硬件成本与迭代** | 元器件按需采购，整机成本更可控，损坏可快速单片替换 | 整套采购成本较高，结构改造受限于原厂外壳 |
| **传感器视野适配** | 可按 4.5 m 赛场识别板高度与距离灵活调整相机倾角、焦距与雷达遮挡避让 | 依赖原厂固定支架，针对双板同时清晰成像往往需额外改装 |
| **软件与协议兼容** | 复用标准 ROS 串口协议与 `turn_on_wheeltec_robot` / `move_base` 导航接口 | 开箱即用原厂 ROS 软件包，本仓库参数与视觉脚本可直接迁移复用 |
| **搭建文档** | 硬件 BOM 与详细制作过程后续补充 | 可直接参考原厂装机文档 |

---

## 三、五层系统架构与技术拆解

系统遵循严格的分层解耦思想——**上层只下达“去哪 / 做什么”，下层负责“怎么走到”**：

```mermaid
flowchart TB
    L5["交互层 | 离线中文 TTS 播报 (aplay) · 裁判系统局域网实时上报 · MD5 完整性校验链"]
    L4["调度层 | 任务队列收益排序 (ABC>BC>AC=AB) · 逐点状态机 (new_all_11.py) · 停框双重锁 · 空等自愈"]
    L3["感知层 | 板一 QR 解码与干扰拦截 (qr_scanner.py) · 板二状态模板匹配 (board2_scanner.py) · 激光雷达 / 里程计"]
    L2["导航层 | map_server (iscc.yaml) · AMCL + EKF 位姿融合 · Dijkstra/A* 全局规划 · TEB 阿克曼局部轨迹 · 代价地图避障"]
    L1["控制层 | 阿克曼运动学解算 · GMR 编码器速度闭环 · 舵机 PWM 转向 · 上下位机串口通信"]

    L5 <--> L4
    L4 <--> L3
    L4 --> L2
    L3 --> L2
    L2 -->|"cmd_vel"| L1
```

### 1. 自主导航：从栅格地图到阿克曼轨迹 (`turn_on_wheeltec_robot`)

- **定位融合**：基于赛场实测地图 `map/iscc.yaml`（`map_server`），结合 `AMCL` 激光扫描匹配与 `robot_pose_ekf` 融合里程计/IMU，实时修正全局位姿。
- **规划与避障**：`move_base` 统一调度全局路径规划（`Dijkstra / A*`）与 `TEB` 时间最优局部规划器，严格满足阿克曼最小转弯半径约束；通过精调 `params_costmap_car/param_mini_akm` 与 `params_nav_common` 中的膨胀半径与速度约束，实现狭窄通道顺畅通行与动态避障。

### 2. 视觉识别：两块识别板，两套工程打法 (`usb_cam`, `ns="car1"`)

<table>
  <tr>
    <td width="50%" align="center" valign="top">
      <img src="docs/images/board1_sample.jpg" alt="识别板一四格任务二维码样例" height="220" />
      <br />
      <b>识别板一：四格任务二维码样例</b>
      <br />
      <sub>左起依次示例 AB / ABC / C / 空框，需精准识别并拦住干扰码</sub>
    </td>
    <td width="50%" align="center" valign="top">
      <img src="docs/images/vision_debug.png" alt="实车识别板一锚框定位与逐格投票调试画面" height="220" />
      <br />
      <b>实车视觉调试：锚框定位 + 逐格投票</b>
      <br />
      <sub>ROI 自动曝光控制 + 黑框锚点检测 + 四格网格拟合</sub>
    </td>
  </tr>
</table>

- **识别板一 (`usb_cam/scripts/qr_scanner.py`)**：
  - 针对**自发光显示屏易过曝**痛点，内置 ROI 测光与阶梯调光器（`exposure_governor`），正式投票阶段锁定曝光。
  - 通过黑框锚点 + 四格网格拟合裁切每格 ROI 放大解码（`pyzbar`）并多帧投票防抖。
  - 严格按规则白名单 `("A", "B", "C", "AB", "AC", "BC", "ABC")` 逐字精确比对，精准拦截如 `ACD` 等肉眼极难察觉的干扰样本并输出 `GANRAO<n>` 触发剔除播报。
- **识别板二 (`usb_cam/scripts/board2_scanner.py`)**：
  - 定位屏幕黑框并截取下半行提示区，经 Otsu 二值化 + 连通域宽高比筛除汉字块、提取数字字符。
  - 归一化后与本地模板库（`usb_cam/data/board2_templates/` 中的 `0, 1, 5~9`）做余弦相似度匹配，连续多帧一致后发布 `{"status": "idle"|"busy", "wait_seconds": n}`；若超时无法识别则自动兜底放行，杜绝赛场卡死。

### 3. 任务调度与信息安全闭环 (`new_all_11.py` & `referee_communicator.py`)

- **主控状态机 (`turn_on_wheeltec_robot/scripts/new_all_11.py`)**：执行 `扫码领任务 → 收益优先级排序 → 逐点导航 → 停框双重锁取/送与播报 → 回扫码点` 闭环；支持 `USE_QR_SCAN` 一键在真扫码与 `TEST_ROUNDS` 现场无屏调试模式间切换；内置空等重试与异常隔离机制。
- **裁判通信与 MD5 防篡改链**：`referee_communicator.py` 经局域网实时上报车体位置、速度、识别结果与当前执行任务；主控全程记录识别结果的 MD5 并在 `Ctrl+C` 退出时导出 `task_md5.xlsx`，配合根目录 [crack_task_md5.py](crack_task_md5.py) 赛后一键还原对账。

---

## 四、目录结构与核心接口

### 目录结构（精选可复现核心代码）

```text
.
├── turn_on_wheeltec_robot/     # 底盘通信、赛场地图、导航栈参数与核心任务主控包
│   ├── src/ & include/         # 串口通信与姿态解算 C++ 源码
│   ├── launch/                 # navigation.launch 等核心导航与硬件启动文件
│   ├── map/                    # 赛场栅格地图 (iscc.pgm / iscc.yaml / iscc_005.*)
│   ├── params_costmap_car/     # 当前阿克曼构型 (param_mini_akm) 代价地图与运动学参数
│   ├── params_costmap_common/  # 通用全局/局部代价地图参数
│   ├── params_nav_common/      # move_base、全局规划器与 TEB 局部规划器参数
│   ├── scripts/                # 正式赛最终主控 (new_all_11.py)、sumtwo_1b0.py 及标定/诊断工具
│   ├── audio/                  # 车端预合成中文播报音频片段 (.wav)
│   └── urdf/                   # 阿克曼机器人 URDF 模型 (mini_akm_robot.urdf)
├── usb_cam/                    # 视觉采集、双板识别与裁判通信 ROS 包（基于 bosch-ros-pkg/usb_cam）
│   ├── launch/                 # usb_cam-test.launch（主视觉入口）、board2.launch 等
│   ├── scripts/                # qr_scanner.py、board2_scanner.py、referee_communicator.py 等
│   ├── data/board2_templates/  # 板二数字识别模板 (0, 1, 5, 6, 7, 8, 9)
│   └── src/ & include/         # 上游 USB 摄像头驱动源码
├── tts_make/                   # 离线中文语音合成工具包（基于讯飞离线 SDK 接口）
│   ├── src/ & include/         # ROS TTS 合成节点源码
│   ├── config/                 # tts_params.yaml.example（已脱敏配置模板）
│   ├── launch/                 # 语音合成 launch 与单条补录脚本
│   └── audio/                  # 预生成中文业务提示音 (.wav)
├── docs/                       # 运维部署、调参避坑手册与配图
│   ├── DEPLOYMENT_AND_TUNING.md
│   └── images/
└── crack_task_md5.py           # 赛后 task_md5.xlsx 任务名 MD5 还原工具
```

### 核心 ROS 话题约定 (`ns="car1"`)

| 话题名称 | 发布者 -> 订阅者 | 消息内容与作用 |
| :--- | :--- | :--- |
| `/car1/camera/image_raw` | `usb_cam_car1` -> 视觉节点 | 640×480@15fps 原始图像流 |
| `/car1/scan_state` | `new_all_11.py` -> `qr_scanner_car1` | 到达板一扫码点后触发开窗扫描 |
| `/car1/erweima_shibie/result` | `qr_scanner_car1` -> `new_all_11.py` | 返回任务与干扰列表（如 `["ABC1", "C4", "GANRAO3"]`） |
| `/car1/board2_state` | `new_all_11.py` -> `board2_scanner_car1` | 到达板二时触发状态识别 |
| `/car1/board2/result` | `board2_scanner_car1` -> `new_all_11.py` | 返回 `{"status": "idle"|"busy", "wait_seconds": n}` |

---

## 五、环境配置与快速上手

### 1. 运行环境矩阵（实车验证基线）

| 类别 | 实车基线配置 | 说明与兼容性 |
| :--- | :--- | :--- |
| **操作系统** | `Ubuntu 18.04 LTS` | 实车验证基线；代码与脚本亦兼容 `Ubuntu 20.04` |
| **ROS 发行版** | `ROS Melodic` | 兼容 `ROS Noetic`（需按对应发行版安装依赖） |
| **算力平台** | 4 核 1.5 GHz / 4 GB 嵌入式 Linux 上位机 | 比赛建议关闭桌面服务（Xorg / NoMachine）释放 CPU |
| **Python 环境** | `Python 2.7`（Melodic）/ `Python 3`（Noetic） | 核心脚本均采用 Py2/Py3 兼容写法 |
| **下位机串口** | `/dev/wheeltec_controller`（`115200 bps`） | 需配置 udev 固定别名并将当前用户加入 `dialout` 组 |
| **激光雷达** | 镭神 `N10P`（`rplidar_mode:=ls_N10P`） | 依赖工作空间外置雷达驱动包 `lslidar_driver`（亦支持 LD14/LD19/RPLIDAR） |
| **USB 摄像头** | `/dev/video0`（`YUYV 640×480 @ 15fps`） | 需支持 UVC 手动曝光（`exposure_auto=1`）供板一调光器使用 |
| **音频与网络** | ALSA 声卡（`aplay`）+ 裁判局域网 | 裁判通信默认指向 `192.168.46.46:8888`（支持 ROS 参数覆盖） |

### 2. 系统依赖、ROS 功能包与 Python 依赖安装

```bash
# 1) 系统级工具与编解码库
#    v4l-utils : qr_scanner.py 调光器调用 v4l2-ctl 控制手动曝光
#    alsa-utils: sumtwo_1b0.py 调用 aplay 离线播放中文语音
#    libzbar0  : pyzbar 底层二维码解码动态库
sudo apt-get update
sudo apt-get install -y \
  v4l-utils alsa-utils libzbar0 ffmpeg \
  ros-$ROS_DISTRO-navigation \
  ros-$ROS_DISTRO-teb-local-planner \
  ros-$ROS_DISTRO-robot-pose-ekf \
  ros-$ROS_DISTRO-gmapping \
  ros-$ROS_DISTRO-serial \
  ros-$ROS_DISTRO-cv-bridge \
  ros-$ROS_DISTRO-image-transport \
  ros-$ROS_DISTRO-camera-info-manager

# 2) Python 依赖（按车端 ROS 对应 Python 版本执行 pip / pip3）
pip install --user pyzbar opencv-python numpy openpyxl
```

> **依赖边界说明**：
> - `openpyxl` 仅用于赛后导出与还原 `task_md5.xlsx`；主控采用延迟导入，未安装不会阻断导航启动。
> - 本仓库包含核心控制、导航配置、视觉与语音源码；激光雷达驱动（如镭神 `lslidar_driver`）需按实际雷达型号独立放入同一 `catkin_ws/src/` 一并编译。

### 3. 工作空间编译与脚本赋权

将本仓库的 `turn_on_wheeltec_robot`、`usb_cam`、`tts_make` 放入车端 catkin 工作空间的 `src/` 目录：

```bash
cd ~/wheeltec_robot
catkin_make
source devel/setup.bash

# 赋予主控与视觉节点可执行权限（并确保用户有串口/视频访问权限）
chmod +x src/turn_on_wheeltec_robot/scripts/new_all_11.py
chmod +x src/usb_cam/scripts/qr_scanner.py \
         src/usb_cam/scripts/board2_scanner.py \
         src/usb_cam/scripts/referee_communicator.py
sudo usermod -aG dialout,video,audio $USER
```

### 4. 比赛现场五终端标准启动顺序

> **严格按序启动**：顺序错误会导致“车一动不动但程序不报错”；每次 `Ctrl+C` 结束节点后，重跑前务必先 `source devel/setup.bash`。

```bash
# 终端 1（比赛推荐）：关闭 NoMachine 与 Xorg 桌面释放工控机算力
sudo /usr/NX/bin/nxserver --shutdown
sudo systemctl stop lightdm

# 终端 2：启动底盘、激光雷达、地图与导航栈（等待无报错后再继续）
cd ~/wheeltec_robot && source devel/setup.bash
roslaunch turn_on_wheeltec_robot navigation.launch

# 终端 3：启动摄像头与板一/板二视觉识别（已内置 include board2.launch，勿重复启动）
cd ~/wheeltec_robot && source devel/setup.bash
roslaunch usb_cam usb_cam-test.launch

# 终端 4：启动正式赛最终主逻辑
cd ~/wheeltec_robot && source devel/setup.bash
rosrun turn_on_wheeltec_robot new_all_11.py

# 终端 5（赛后 Ctrl+C 停止终端 4 导出表格后执行）：还原 MD5 任务记录
python crack_task_md5.py ~/Desktop/task_md5.xlsx
```

### 5. 离线语音合成说明 (`tts_make`)

仓库已内置完整中文 `.wav` 播报音频，直接部署即可运行。如需补录新语音：
1. 从科大讯飞开放平台自行申请并下载对应架构离线语音合成 SDK，将模型与库放入 `tts_make/config/bin/` 与 `tts_make/libs/`（闭源二进制未纳入本仓库）。
2. 复制 `tts_make/config/tts_params.yaml.example` 为 `tts_make/config/tts_params.yaml` 并填入自己的 `appid`。
3. 使用 `tts_make/launch/make_single_audio.sh` 生成对应 `.wav`。

---

## 六、实战排障与踩坑精华

我们在反复实车打磨中总结出 **“日志说话、一次一变量、先复现再改、版本认 MD5 对拍”** 的四步调试心法，并整理了 6 个最值钱的现场避坑点：

- **容差层级防死锁**：上层主控的停框到达判据绝不能严于 `move_base / TEB` 的目标容差，否则阿克曼底盘会陷入反复微调死锁，上层需比底层松一档。
- **分清判据计时起点**：“发点满 3 秒”不等于“停稳满 3 秒”，混淆计时起点会导致提前放行或假倒车。
- **严防贴墙不可达**：扫码点或窗口目标若离墙余量过小（如仅 1 cm），TEB 局部规划会因碰撞代价值判定不可达导致开机卡死，点位标定必须留足安全余量。
- **自发光屏曝光陷阱**：板一是高亮自发光屏幕，用整帧均值测光必然过曝失真，必须看真实 ROI 帧分布定曝光阶梯阈值。
- **防版本副本漂移**：上车部署前先比对脚本 MD5，防止本地桌面旧点位表覆盖车上已实测标定的航点。
- **以实测数值为准**：排查超时与等待行为时直接核对代码常量与日志时间戳，不盲信旧注释。

> 完整的五终端运维命令、TF 树检查、TEB/Costmap 参数调优指南与全部排障细节，详见 👉 **[部署、运维与导航调参实战指南](docs/DEPLOYMENT_AND_TUNING.md)**。

---

## 致谢与说明

- `usb_cam/` 基于开源项目 [bosch-ros-pkg/usb_cam](https://github.com/bosch-ros-pkg/usb_cam)（BSD License）扩展视觉识别与裁判通信节点。
- 导航栈软件包沿用 `turn_on_wheeltec_robot` ROS 包规范，场地地图、导航参数、双板视觉识别与核心任务调度均针对团队**自制小车（非套件）**与 2026 ISCC 赛题定制研发。
