# 2026 ISCC 智慧医运机器人对抗赛系统（智检协运）

![Award](https://img.shields.io/badge/2026_ISCC-全国一等奖-red?style=flat-square)
![Hardware](https://img.shields.io/badge/Hardware-自制小车（非套件）-blue?style=flat-square)
![Framework](https://img.shields.io/badge/ROS-Melodic%20%2F%20Noetic-22314E?style=flat-square&logo=ros)
![Language](https://img.shields.io/badge/Code-Python%20%7C%20C%2B%2B-green?style=flat-square)

面向 **2026 年 ISCC 智能安全赛——智慧医运机器人对抗赛** 研发的医疗样本自主送检机器人完整工程代码，最终**荣获 2026 年 ISCC 全国一等奖**。

整车硬件采用团队**自主设计与搭建的自制阿克曼构型移动机器人（非商业现成套件）**，软件端基于 ROS 导航框架深度二次开发，打通了**激光雷达定位与导航、板一任务二维码识别与干扰拦截、板二窗口状态视觉解析、裁判系统通信、任务优先级调度、离线语音播报及赛后 MD5 任务校验**全链路闭环。

## 实物展示

<p align="center">
  <img src="docs/images/custom_robot_car.jpg" alt="2026 ISCC 国一自制小车（非套件）" width="720" />
</p>

> 自制小车实拍（ISCC 2026 全国总决赛现场，硬件搭建与制作方案后续补充）。

---

## 核心亮点

- **🏆 竞赛成果**：**2026 年 ISCC 全国一等奖**。
- **🔧 自制小车平台（非套件）**：自主选型、组装与标定的阿克曼底盘硬件平台，结合自定义场地建图与针对性调优的 Costmap / TEB 局部规划参数，在狭窄通道内实现高精度、高效率往返停靠。
- **📷 板一二维码鲁棒识别与干扰样本拦截 (`usb_cam/scripts/qr_scanner.py`)**：
  - 黑框锚点检测 + 四格网格拟合定位 + 逐格 ROI 放大与多策略解码（`pyzbar`）。
  - 内置 ROI 自动调光阶梯曝光控制器（`exposure_governor`），兼顾现场复杂光照变化，正式投票阶段锁定曝光以提升帧稳定性。
  - 基于比赛规则严格白名单（`A / B / C / AB / AC / BC / ABC`）拦截 `ACD` 等高迷惑性干扰码。
- **🔢 板二化验区状态识别 (`usb_cam/scripts/board2_scanner.py`)**：
  - 屏幕黑框 ROI 裁剪 + 下半行文本 Otsu 二值化 + 连通域宽高比过滤汉字并提取数字。
  - 与本地数字模板库（`usb_cam/data/board2_templates/`）做余弦相似度匹配，配合多帧投票防抖，准确输出空闲 (`idle`) 或忙碌等待秒数 (`busy`, `5~10s`)。
- **🧠 任务优先级调度与状态机 (`turn_on_wheeltec_robot/scripts/new_all_11.py`)**：
  - 支持真实扫码与 `TEST_ROUNDS` 硬编码调试双模式无缝切换。
  - 按 `ABC > BC > AC = AB` 的高分策略进行任务优先级排序与逐点航点执行。
  - 到窗、取样、干扰剔除、忙闲等待与送达全流程触发离线语音播报，并在程序退出（`Ctrl+C`）时自动将执行记录以 MD5 形式导出为 Excel 供赛后核对。

---

## 系统架构

```mermaid
flowchart LR
    subgraph Hardware["自制小车硬件层（非套件）"]
        Lidar["激光雷达"]
        IMU["IMU / 里程计"]
        Cam["USB 摄像头"]
        Chassis["阿克曼底盘驱动"]
    end

    subgraph Nav["导航定位层 (turn_on_wheeltec_robot)"]
        Map["map_server (iscc.yaml)"]
        AMCL["AMCL 定位"]
        MoveBase["move_base + TEB 局部规划"]
    end

    subgraph Vision["视觉与通信层 (usb_cam, ns=car1)"]
        QR["qr_scanner.py\n板一任务码识别 & 干扰过滤"]
        B2["board2_scanner.py\n板二忙闲状态 & 数字模板匹配"]
        Ref["referee_communicator.py\n裁判系统状态回传"]
    end

    subgraph Logic["主控任务调度层"]
        Main["new_all_11.py\n任务状态机 & 优先级调度"]
        Audio["离线中文语音播报 (audio/*.wav)"]
        MD5["MD5 日志导出 -> crack_task_md5.py"]
    end

    Lidar --> AMCL
    IMU --> Chassis
    Chassis --> AMCL
    Map --> AMCL
    AMCL --> MoveBase
    MoveBase --> Chassis

    Cam --> QR
    Cam --> B2
    QR -->|"/car1/erweima_shibie/result"| Main
    B2 -->|"/car1/board2/result"| Main
    Main -->|"/car1/scan_state & /car1/board2_state"| Vision
    Main --> MoveBase
    Main --> Audio
    Main --> MD5
    AMCL --> Ref
    QR --> Ref
    B2 --> Ref
```

---

## 目录结构

```text
.
├── turn_on_wheeltec_robot/     # 底盘通信、SLAM 地图、导航栈配置与核心任务主控包
│   ├── src/ & include/         # 底盘串口通信与姿态解算 C++ 源码
│   ├── launch/                 # navigation.launch 等核心导航与硬件启动文件
│   ├── map/                    # 赛场栅格地图 (iscc.pgm / iscc.yaml / iscc_005.*)
│   ├── params_costmap_car/     # 当前阿克曼构型 (param_mini_akm) 代价地图与速度参数
│   ├── params_costmap_common/  # 通用全局/局部代价地图参数
│   ├── params_nav_common/      # move_base、全局规划器与 TEB 局部规划器参数
│   ├── scripts/                # 正式赛最终主控 (new_all_11.py)、sumtwo_1b0.py 及标定/诊断工具
│   ├── audio/                  # 车端预合成播报音频片段 (.wav)
│   └── urdf/                   # 机器人 URDF 模型 (mini_akm_robot.urdf)
├── usb_cam/                    # 视觉采集、双板识别与裁判通信 ROS 包（基于 bosch-ros-pkg/usb_cam 扩展）
│   ├── launch/                 # usb_cam-test.launch（主视觉启动）、board2.launch 等
│   ├── scripts/                # qr_scanner.py、board2_scanner.py、referee_communicator.py 等
│   ├── data/board2_templates/  # 板二数字识别模板 (0, 1, 5, 6, 7, 8, 9)
│   └── src/ & include/         # 上游 USB 摄像头驱动源码
├── tts_make/                   # 离线中文语音合成工具包（基于讯飞离线 SDK 接口）
│   ├── src/ & include/         # ROS TTS 合成节点源码
│   ├── config/                 # tts_params.yaml.example（已脱敏配置模板）
│   ├── launch/                 # 语音合成 launch 与单条补录脚本
│   └── audio/                  # 预生成中文业务提示音 (.wav)
├── docs/                       # 运维部署、导航调参实战文档与实物图片
│   ├── DEPLOYMENT_AND_TUNING.md
│   └── images/custom_robot_car.jpg
└── crack_task_md5.py           # 赛后 task_md5.xlsx 任务名 MD5 还原工具
```

---

## 核心 ROS 接口约定

主控与视觉识别节点统一部署在命名空间 `ns="car1"` 下：

| 话题名称 | 方向 | 说明 |
| :--- | :--- | :--- |
| `/car1/camera/image_raw` | `usb_cam_car1` -> 视觉节点 | 640×480@15fps 原始图像流 |
| `/car1/scan_state` | `new_all_11.py` -> `qr_scanner_car1` | 到达板一扫码点后触发开窗扫描 |
| `/car1/erweima_shibie/result` | `qr_scanner_car1` -> `new_all_11.py` | 返回任务与干扰列表（如 `["ABC1", "C4", "GANRAO3"]`） |
| `/car1/board2_state` | `new_all_11.py` -> `board2_scanner_car1` | 到达板二时触发状态识别 |
| `/car1/board2/result` | `board2_scanner_car1` -> `new_all_11.py` | 返回 `{"status": "idle"|"busy", "wait_seconds": n}` |

---

## 快速上手

### 1. 环境依赖与编译

将 `turn_on_wheeltec_robot`、`usb_cam`、`tts_make` 放入车端 catkin 工作空间的 `src/` 目录：

```bash
# 安装 Python 依赖（按车端 ROS 对应的 Python 版本安装）
pip install pyzbar opencv-python numpy openpyxl

# 编译工作空间
cd ~/wheeltec_robot
catkin_make
source devel/setup.bash

# 赋予主控与视觉脚本可执行权限
chmod +x src/turn_on_wheeltec_robot/scripts/new_all_11.py
chmod +x src/usb_cam/scripts/qr_scanner.py src/usb_cam/scripts/board2_scanner.py
```

### 2. 比赛现场标准启动顺序（严格按序）

> 启动顺序错误可能导致“车不动但程序不报错”，详见 [部署与调参实战指南](docs/DEPLOYMENT_AND_TUNING.md)。

```bash
# 终端 1（可选，比赛推荐）：关闭远程桌面与 Xorg 释放算力
sudo /usr/NX/bin/nxserver --shutdown
sudo systemctl stop lightdm

# 终端 2：启动底盘、激光雷达、地图与导航栈（等待无报错后继续）
cd ~/wheeltec_robot && source devel/setup.bash
roslaunch turn_on_wheeltec_robot navigation.launch

# 终端 3：启动摄像头与板一/板二视觉识别（自动包含 board2.launch，勿重复启动）
cd ~/wheeltec_robot && source devel/setup.bash
roslaunch usb_cam usb_cam-test.launch

# 终端 4：启动正式版单车主逻辑
cd ~/wheeltec_robot && source devel/setup.bash
rosrun turn_on_wheeltec_robot new_all_11.py

# 终端 5（赛后 Ctrl+C 结束终端 4 后执行）：还原 MD5 任务记录
python crack_task_md5.py ~/Desktop/task_md5.xlsx
```

---

## 离线语音合成说明 (`tts_make`)

仓库内已预置完整语音文件（`turn_on_wheeltec_robot/audio/` 与 `tts_make/audio/`），正常部署运行无需重新合成。若需自定义新语音，请：
1. 从科大讯飞开放平台自行下载对应架构的离线语音合成 SDK，将模型与动态库放入 `tts_make/config/bin/` 与 `tts_make/libs/`（闭源二进制资源未包含在本仓库中）。
2. 复制 `tts_make/config/tts_params.yaml.example` 为 `tts_make/config/tts_params.yaml`，填入自己的 `appid`。
3. 运行 `tts_make/launch/make_single_audio.sh` 生成音频。

---

## 调参文档与参考

- 完整的五终端操作流程、TF 树诊断命令、NoMachine 恢复指令，以及 Costmap / TEB 局部规划器调参经验，请查阅：[docs/DEPLOYMENT_AND_TUNING.md](docs/DEPLOYMENT_AND_TUNING.md)。

## 致谢与许可说明

- `usb_cam/` 基于开源项目 [bosch-ros-pkg/usb_cam](https://github.com/bosch-ros-pkg/usb_cam)（BSD License）进行视觉识别与裁判通信节点扩展。
- 导航栈软件包目录沿用 `turn_on_wheeltec_robot` ROS 包规范，底层驱动、导航参数、场地地图、任务状态机与双板识别逻辑均针对团队**自制小车**与 2026 ISCC 赛题进行定制与调优。
