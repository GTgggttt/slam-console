# 硬件配置与软件版本

记录截至 2026-12-11 的部署主机和工作区配置。主机与依赖版本来自现场主机的只读盘点，传感器型号来自场景配置与既有实机记录。

## 计算主机

| 部件 | 实机配置 |
| --- | --- |
| CPU | Intel Core i5-12400F，6 核 12 线程 |
| 内存 | 系统识别 15,795 MiB |
| GPU | NVIDIA GeForce RTX 4060，8,188 MiB 显存 |
| 有线网卡 | Realtek RTL8111/8168/8411 系列，千兆以太网 |

## 机器人与传感器

| 部件 | 型号与接入 | 相关场景 |
| --- | --- | --- |
| 移动底盘 | AgileX Scout Mini V2，CAN | S0 底盘点检、S1 底盘定位、S2 可选底盘、S4 导航联调 |
| CAN 适配器 | USB-CAN，Linux `gs_usb` / SocketCAN，项目配置 500 kbit/s | Scout Mini 底盘链路 |
| 3D 激光雷达 | RoboSense RS-Helios-16P，以太网点云 | S0、S2、S3、S4、S7 |
| 外置 IMU | HiPNUC HI12H3，串口，S0、S1、S3 默认 115,200 baud | S0、S1、S3、S7 |
| 双目相机与内置 IMU | Stereolabs ZED 2i，USB 3；S5 截图中的实机模式为 HD720（1280 × 720）@ 30 FPS | S5、S6 |

设备固件版本待逐台核实。

## 系统与构建环境

| 组件 | 本机版本 |
| --- | --- |
| 操作系统与内核 | Ubuntu 20.04.1 LTS（x86_64），Linux 5.15.0-139-generic |
| ROS 与工具 | ROS 1 Noetic，`ros_comm` 1.17.4，`catkin_tools` 0.9.4，RViz 1.14.26 |
| 定位与导航 | `robot_localization` 2.7.7，`move_base` 1.17.3 |
| Python 与 C++ 构建 | Python 3.8.10，GCC 9.4.0，CMake 3.29.0 |
| 前端构建 | Node.js 22.22.0，npm 11.14.1 |
| GPU 与相机工具 | NVIDIA 驱动 535.230.02，CUDA Toolkit 12.1（`nvcc` 12.1.66），ZED SDK 4.2.5 |
| 系统 C++ 开发包 | OpenCV 4.2.0，PCL 1.10.0，Ceres Solver 1.14.0 |

## 控制台依赖

| 层 | 版本 |
| --- | --- |
| Python 后端 | FastAPI 0.124.4、Uvicorn 0.33.0、Starlette 0.44.0、Pydantic 2.10.6、PyYAML 6.0.3、websockets 13.1 |
| Web 前端 | React / React DOM 18.3.1、Zustand 5.0.8、Vite 6.4.1、TypeScript 5.9.3、Tailwind CSS 3.4.17 |

后端依赖以 [requirements.txt](../backend/requirements.txt) 为准，前端构建以 [package-lock.json](../frontend/package-lock.json) 为准。

## ROS 工作区软件

下表记录工作区源码的 ROS 包 manifest 版本和 Git 基线。工作区各上游目录含本地集成改动，基线短哈希用于定位源码版本，运行二进制版本需在部署时单独核验。

| 项目或驱动 | ROS 包版本 | 本机源码 Git 基线 |
| --- | --- | --- |
| S2 Cartographer 2D | `cartographer` 2.0.0、`cartographer_ros` 1.0.0 | `877157a0d917`、`c138034db0c4` |
| S3 FAST-LIO2 | `fast_lio` 0.0.0 | `7cc4175de6f8` |
| S5 ORB-SLAM3 | `orb_slam3_ros` 0.0.1 | `e8c486727ba9` |
| S6 VINS-Fusion | `vins` 0.0.0 | `be55a937a574` |
| S7 FAST-LIVO2 纯 LIO | `fast_livo` 0.0.0 | `b145cbdd5816` |
| 激光雷达驱动 | `rslidar_sdk` 1.5.16 | `7c4ea25fada9` |
| 外置 IMU 驱动 | `hipnuc_imu` 2.0.0 | 本地源码 |
| 底盘驱动 | `scout_base` 0.3.3、`ugv_sdk` 0.1.6 | `01e07881cdc5`、`3f359791400f` |

独立控制台仓库提供 Web 编排和场景配置。实机运行需要在同一车端安装 ROS Noetic、构建相应 Catkin 工作区，并配置所用设备。场景入口和启动参数见 [README](../README.md)。
