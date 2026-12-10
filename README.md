# SLAM 真机控制台

工程根目录保持为 `/home/gt/catkin_ws/console`（底层包名、目录路径与既有 API/WS 路由契约保持兼容），全部可见产品名称、登录页、页头、浏览器标题与可安装 Web App 清单（`/manifest.webmanifest`）统一为 **「SLAM 真机控制台」**。

在不侵入 `src/`、`launch/` 与 `scripts/` 既有 ROS 包源码的前提下，控制台提供 **5 个已接通 SLAM 项目（S3 FAST-LIO2、S7 FAST-LIVO2 纯 LIO、S2 Cartographer 2D、S5 ORB-SLAM3、S6 VINS-Fusion）+ 3 个底盘定位/导航/点检模式（S4、S1、S0）+ 可扩展项目能力清单、跨场景通用 Rosbag 录制、外部 ROS 进程身份核验接管、底盘零速安全联锁，以及受信同局域网手机/平板 HTTPS 协同控制**。

[硬件配置与软件版本](docs/hardware-and-software.md)

## 实机运行截图

### S5 ORB-SLAM3 实时跟踪

![ORB-SLAM3 特征跟踪画面、X–Y 轨迹及相机位姿](docs/screenshots/s5-orbslam3-live.png)

### S5 Rosbag 实时录制

![Rosbag 录制中的 S5 话题组、录制时长和数据量](docs/screenshots/s5-rosbag-recording.png)

---

## 1. 启动方式（本机默认回环与手机局域网 HTTPS）

车端日常启动使用：

```bash
cd /home/gt/catkin_ws/console
bash start_robot.sh
```

该入口采用本车常用配置：管理 Wi-Fi `wlp4s0`、HTTPS 端口 `8443`、`data/certs/console-lan.crt/key`、本机 ROS Master 和 IP，以及 S0 `scout-mini-v2` 只收 profile。它自动清除继承的旧 ROS_HOSTNAME、监听地址和访问网段。证书仍需事先生成并由手机信任，控制台 PIN 在终端输入。需要覆盖某个参数时，直接追加，例如 `bash start_robot.sh --port 9443`。

启动网页前会检查 CAN。正常接口跳过初始化；can0 为 DOWN 时按需请求 sudo，只以管理员身份执行 CAN 初始化程序。未插入 CAN 适配器时跳过该步骤，仍可使用其他场景。接口已经启用但异常时返回诊断并停止本次启动。安装 1.5 节的自动服务后，开机和 USB 重连即可提前完成配置。

长命令原先把环境清理、ROS 地址、CAN 只收选项、Wi-Fi 和 TLS 参数都展开在终端中。`start_robot.sh` 将它们收为固定的车端配置，实际网页仍由下方的通用启动脚本启动。使用原长命令时，可给 `start_console.sh` 追加 `--init-can` 获得相同的 CAN 初始化步骤。

前端生产构建产物位于 `/home/gt/catkin_ws/console/frontend/dist/`，当前 JS/CSS 版本以其中 `index.html` 引用为准。

控制台启动器会导出 `DISABLE_ROS1_EOL_WARNINGS=1`，从网页启动的 RViz 自动继承，关闭重复的 ROS1 停止维护弹窗。此设置在下一次启动控制台后生效；仅刷新网页不能改变已运行后端的环境。独立终端直接运行 RViz 时，可先执行 `export DISABLE_ROS1_EOL_WARNINGS=1`。该变量只控制这项弹窗，不关闭其他 ROS 运行诊断。

### 1.1 默认本机回环模式（推荐日常本机使用）

默认仅绑定 `127.0.0.1:8088`，不向任何物理网卡暴露端口：

```bash
cd /home/gt/catkin_ws/console
bash start_console.sh
```

### 1.2 同局域网手机 / 平板 HTTPS 协同控制（显式绑定管理 Wi-Fi）

- **网络与实例约束**：
  - 严禁监听 `0.0.0.0` / `::`，严禁绑定激光雷达直连专网网口 `eno1`（`start_console.sh` 在参数与 IP 反查两层均强制拦截）。
  - 请仅绑定受控管理 Wi-Fi 接口（例如本机当前候选接口 `wlp4s0`，IP 如 `192.168.1.114`，主机名 `robot-123`）。
  - 认证令牌与会话状态驻留单进程内存，`start_console.sh` 强制单实例单 worker（`--workers 1`，若设置 `UVICORN_WORKERS!=1` 直接拒绝启动）。
  - 直接 TLS 模式默认启用 `--no-proxy-headers`，忽略任何伪造 `X-Forwarded-*` 头；仅在显式设置 `CONSOLE_TRUSTED_PROXIES=127.0.0.1`（前置可信本机反代）时才解析转发头。

1. **生成带管理网卡 IP 与主机名 SAN 的本地 CA 及服务端证书**（默认输出至 `../data/certs/`，不污染代码目录）：
   ```bash
   cd /home/gt/catkin_ws/console
   bash gen_lan_cert.sh wlp4s0
   ```
   将生成的根证书 `/home/gt/catkin_ws/data/certs/console-lan-ca.crt` 导入手机并开启信任（确保 HTTPS 与 `WSS /ws/v1/stream` 信任链完整）：
   - **iOS / iPadOS**：隔空投送或文件打开 `console-lan-ca.crt` →「设置 → 已下载描述文件」安装 →「设置 → 通用 → 关于本机 → 证书信任设置」开启该根证书完全信任。
   - **Android**：「设置 → 安全与隐私 → 更多安全设置 → 加密与凭据 → 安装证书 → CA 证书」选择 `console-lan-ca.crt`。

2. **以直接 TLS 启动局域网监听**（PIN 至少 6 位，不在交付配置中硬编码明文 PIN）：
   ```bash
   cd /home/gt/catkin_ws/console
   bash start_console.sh \
     --lan-interface wlp4s0 \
     --tls-cert ../data/certs/console-lan.crt \
     --tls-key  ../data/certs/console-lan.key
   ```
   随后在同一管理 Wi-Fi 下的手机浏览器访问 `https://<wlp4s0_IP>:8088`（例如 `https://192.168.1.114:8088`）。

### 1.3 手机 LAN 会话与车端本机权限分级（服务端强制）

| 操作类别 | 车端本机回环 (`127.0.0.1`) | 已登录同局域网手机 (`LAN HTTPS`) |
| --- | --- | --- |
| 查看项目能力清单、外设状态、实时指标、日志与归档路径 | 允许 | 允许 |
| 启停普通建图/视觉/纯传感器点检（`S3`、`S7`、`S2 无底盘`、`S5`、`S6`、`S0 非底盘`） | 允许 | 允许 |
| 启停通用 Rosbag 录制器（`S0–S7`） | 允许 | 允许 |
| 触发 **全局软件急停** / 场景软件急停 / 取消导航目标 | 允许 | **允许** |
| **外部 ROS 进程终止接管**（`POST /api/v1/conflicts/takeover`） | 允许（需勾选确认） | **服务端 403 拒绝**（仅只读查看） |
| **S0 Scout 静态启动** | 需 `CONSOLE_SCOUT_STATIC_WINDOW=1` + 勾选确认 | 默认拒绝；车端显式授权指定客户端后允许，禁止请求非零运动 |
| **S1 / S2 use_scout / S4 底盘启动** | 需 `CONSOLE_SCOUT_STATIC_WINDOW=1` + 勾选确认 | **服务端 403 拒绝** |
| **复位软件急停**（`action="reset"`） | 允许 | **服务端 403 拒绝** |

**指定上位机远程静态启动 S0 Scout**：在车端正常启动控制台时，保留原管理网卡、TLS、端口参数，增加 `--allow-remote-chassis --remote-chassis-client <上位机当前IP>`，并设置 `CONSOLE_SCOUT_STATIC_WINDOW=1`。例如沿用车端短入口：

```bash
CONSOLE_SCOUT_STATIC_WINDOW=1 bash start_robot.sh \
  --allow-remote-chassis --remote-chassis-client 192.168.1.175
```

示例 IP 是**访问网页的上位机**地址，使用前应按当前实际地址替换。也可设置 `CONSOLE_SCOUT_REMOTE_CONTROL=1 CONSOLE_SCOUT_REMOTE_CLIENTS=192.168.1.175`；多个客户端使用逗号分隔的明确 IP，或重复 `--remote-chassis-client`。不接受网段、主机名、通配地址或回环地址。该授权默认关闭，已认证、受信网段、HTTPS、Host/同源校验及客户端名单必须同时通过；共享 PIN、同网段或网页勾选不能单独取得权限。更换客户端 IP 后须在车端更新配置，于安排好的重启窗口加载。

授权仅增加 `remote_s0_start_allowed` 能力，不改变 `local_operator`，不打开通用 `drive_window` 或 `motion_window`。在 S0 选择 Scout 并确认后可静态启动，`enable_motion=true` 的 LAN 请求会被服务端拒绝；新会话的速度出口保持零，方向/速度操作不可用。S1/S2/S4、外部进程接管与急停复位仍限本机回环；现有停止、软件急停及车端原先已授权会话的行为保持。独立下游 ≤300 ms 物理刹停仍待现场验收，不能用此开关或主机软件看门狗替代。

源码及前端候选需要配套部署，并由正常重启和强制刷新加载。本次局部改动不自动重启现场后端或替换在线前端。

### 1.4 S0 Scout Mini V2 只收点检

默认 `auto` 对共享 CAN ID `0x211` 保持保守判据。现场确认使用 Scout Mini V2 手册所述的单底盘 CAN 线格式时，可在原启动命令前增加 `CONSOLE_CAN_INSPECTION_PROFILE=scout-mini-v2`，然后在 S0 **仅勾选「CAN 只收点检」**。例如本机调试：

```bash
CONSOLE_CAN_INSPECTION_PROFILE=scout-mini-v2 \
ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1 \
  bash start_console.sh
```

HTTPS 访问继续使用原来的 `--lan-interface`、证书、私钥和端口参数。此选项只报告**所选线格式及反馈新鲜度**，不验证报文发送者身份或通用硬件健康，不提供驱动或运动授权。须保持 `can0` 为 `UP / 500000 / ERROR-ACTIVE`，系统 `0x211`、运动 `0x221`、遥控反馈 `0x241` 各自都须在 250 ms 内收到；V1 合法应答、混合协议、错误/扩展/RTR/回显、格式不符或任一类过期均不通过。

该覆盖不用于 S0 Scout 驱动、组合点检、S1、S2/S4 或生产 `drive_worker`；这些路径继续使用严格 `auto`，最终速度保持零。配置作用域由服务端限制，网页请求不能打开它。恢复默认时移除该环境变量并重启控制台。

字段依据：仓库 `src/ugv_sdk/docs/protocol_v2/SCOUT MINI用户手册2.0协议.pdf` 表 3.1、3.3、3.15（系统电压为高字节在前），及 [厂商协议说明](https://agilexrobotics.gitbook.io/scout-mini/3.-getting-started)。该模式不修补或依赖旧 V1 SDK 的错误校验行为。

### 1.5 CAN 开机和 USB 重连自动初始化

在车端终端执行一次安装，按终端提示输入 sudo 密码：

```bash
sudo bash /home/gt/catkin_ws/console/scripts/install_can_autostart.sh
```

安装器将初始化程序复制到 `/usr/local/libexec/slam-console-can0`，将服务和设备规则分别安装到 `/etc/systemd/system/slam-console-can.service`、`/etc/udev/rules.d/80-slam-console-can.rules`。文件由 root 持有。以后开机枚举或重新插入 USB-CAN，系统自动将 `can0` 配置为 `500000 bit/s` 并启用。设备已插入时，安装器同时运行一次初始化。

程序先读取接口状态。已经 `UP / 500000 / ERROR-ACTIVE` 时跳过；DOWN 时按需设置波特率并启用，再检查状态。已启用但波特率不同、BUS-OFF 或 ERROR-PASSIVE 时会留下错误日志，需处理当前总线问题。设备拔出时服务随设备结束，重新插入时可再次触发。每次启动控制台使用 `bash start_robot.sh` 或原通用入口。

```bash
systemctl status slam-console-can.service --no-pager
journalctl -u slam-console-can.service -n 30 --no-pager
ip -details -statistics link show can0
```

本服务固定处理当前工程使用的 `can0`。它只配置网络接口，后续的协议、新鲜反馈和底盘操作仍需通过对应场景预检。用户主动将接口关闭后，可通过 `sudo systemctl restart slam-console-can.service` 重新检查并启用。

需要移除自动初始化时，在车端执行：

```bash
sudo rm /etc/udev/rules.d/80-slam-console-can.rules
sudo udevadm control --reload-rules
sudo systemctl stop slam-console-can.service
sudo rm /etc/systemd/system/slam-console-can.service /usr/local/libexec/slam-console-can0
sudo systemctl daemon-reload
```

---

## 2. 多 SLAM 项目与辅助场景清单

### 运行结束后选择保存结果

S2、S3、S5、S6、S7 点击「结束运行并选择保存」后，会先正常停止进程、生成并校验本轮产物，随后在页面上方显示「待保存结果」。S4 对应的是本轮导航清单，使用中的历史地图不属于待丢弃文件。

- **保存结果**：将本轮文件与运行清单发布到表单设置的正式归档目录，成功后进入最近归档。
- **丢弃本轮结果**：再次确认后清理本轮临时结果，保留运行诊断日志及既有历史地图、轨迹。
- **稍后处理**：收起面板。刷新页面或重启控制台后仍可处理，可以开始下一轮；暂存文件会占用磁盘空间。

面板列出实际文件及体积。生成内容由当前场景及其开关决定，例如 S2 的 `map.pbstream/map.yaml/map.pgm`、S3 的 `scans.pcd`、S5/S6 的轨迹和 S7 的点云/TUM 轨迹。关闭生成开关后不能在停止后补出对应文件；S3 位姿调试日志不等同于标准轨迹。没有有效视觉轨迹时明确显示只有诊断清单；启动失败、异常停机或产物校验失败仍保留诊断，不伪装成可用结果。

临时结果位于 `data/logs/console/<run_id>/pending-results/`，决策记录为同目录上级的 `result-decision.json`。保存重新核对内容摘要、目录白名单、挂载身份和空间，拒绝覆盖正式目录；失败保留临时结果供重试。两端操作同一份决策，先完成的一方生效。保存成功后不提供删除历史归档的入口。

S0/S1 仍为点检/定位入口，本轮没有新增轨迹记录器。S2 运行中「一键保存栅格地图」及用户主动开启的 Rosbag 录制继续立即保存。现有停止 API 无请求体时保持自动归档兼容；页面发送 `{"defer_save": true}`。新增已认证接口为 `GET /api/v1/results/pending`、`POST /api/v1/results/<run_id>/save` 和 `.../discard`，沿用已有同源与 LAN HTTPS 门禁。

本功能需要正常重启后端并强制刷新页面；仅刷新页面不能重载已经运行的 Python 服务。

### 场景入口

所有场景共享工作区文件锁 `data/logs/fastlio2/start.lock` 与后端全局会话锁，同一时刻最多运行一个主项目；另一端（如手机或桌面）打开时自动显示运行提醒横幅并支持一键切换到活跃项目。

| 编号 | 项目名称 | 核心能力、就绪门槛与产物契约 | 默认归档目录 |
| --- | --- | --- | --- |
| **S3** | **FAST-LIO2 三维建图** | 3 档预设、体素/抽稀/盲区/局部范围调参、`helios_to_fastlio.py` 点云转换、本机 RViz 热刷新；就绪校验 `/rslidar_points`、`/imu/data`、`/points_fastlio`、`/Odometry`、`/cloud_registered` 与 `camera_init → body`；停机校验二进制 `scans.pcd` 并防历史硬链接/副本回流 | `data/maps/fastlio/` |
| **S7** | **FAST-LIVO2 纯 LIO 建图** | 基于已编译 `fast_livo/fastlivo_mapping`（强制 `visual_enabled=false`、`img_en=0`，保留上游必需 `camera_zed2i_rectified.yaml` 加载），使用 `rslidar_helios16.yaml` 直读原生 `/rslidar_points`（无需适配器）；独立校验 `/fast_livo2/odometry`、`/fast_livo2/cloud_registered` 与 `camera_init → aft_mapped`；启动前隔离旧文件，停机防回流校验并归档 `all_raw_points.pcd`、可选 `lidar_poses.txt` 与 `<run_id>.txt` | `data/maps/fast_livo2/` |
| **S2** | **Cartographer 2D 建图** | 分辨率 `0.02/0.05/0.10 m` 与 `lidar_z` 调参；可选受控底盘（强制 `simulated_robot:=false`、`pub_tf:=false`）；支持运行中一键存图与停机存图（`.pbstream` + 纯相对路径 `map.yaml` + `map.pgm`） | `data/maps/cartographer/` |
| **S5** | **ORB-SLAM3 实时视觉** | `Stereo-Inertial` / `Stereo` 双模式、标定 YAML 白名单与相机打开日志 `SN` 交叉核对、源码目录残留轨迹事前隔离、停机归档 TUM 轨迹与里程计 CSV | `data/trajectories/orbslam3/` |
| **S6** | **VINS-Fusion 双目惯性** | 对接已验证 `Stereo-IMU` 实时入口 `run_live.py`（3 秒静止重力/视差自检、可选 `--loop` 回环融合），停机归档 `vio.csv` / `vio_loop.csv` 与自检摘要 | `data/trajectories/vins/` |
| **S4** | **Scout 自主导航（静态联调）** | 自动扫描 `data/maps/` 与 S2 归档地图；配置初始位姿、激光高度窗与 DWA 限速；支持目标点下发/取消与状态诊断；`move_base` 速度经 `drive_worker` 唯一出口仲裁（最终出口硬锁 `0 m/s`） | `data/logs/navigation/` |
| **S1** | **Scout + HI12H3 EKF** | 按安全出口 → Scout（`pub_tf:=false`）→ IMU → `robot_localization` EKF 顺序拉起，EKF 独占 `odom → base_link` | `data/logs/console/` |
| **S0** | **单模块/组合硬件点检** | 支持 `can`（被动只读双帧校验）、`imu`、`lidar`、`zed`（严格核验 `/usr/local/zed` + USB VID `2b03`，防误用普通/DJI UVC 摄像头）、`scout` 点检 | `data/logs/console/` |

### 扩展槽位与暂不直跑项目（`console/scenarios/extensions/*.yaml`）
- **`ext_fast_livo2_visual`（FAST-LIVO2 视觉融合 LIVO，`visual_enabled=true`）**：标记为「实验待标定」，后端 `POST /api/v1/extensions/ext_fast_livo2_visual/start` 返回 `409` 阻断，待完成相机-雷达刚性外参标定、时间同步实测及 ZED 退出 `std::system_error` 修复后再开放。
- **`ext_ros2_slam`（ROS 2 SLAM 项目接入槽位）**：当前主机为 Ubuntu 20.04 + ROS 1 Noetic，缺少 ROS 2 运行时与 `ros1_bridge`，明确标记为平台不支持。

---

## 3. 安全硬约束与已知限制

1. **底盘最终速度出口硬锁零速**：因缺少经现场验证的独立下游硬件/固件 `≤300 ms` 崩溃失联归零兜底，生产 `drive_worker` 中 `DriveSafety(motion_allowed=False, nav_allowed=False)` 硬编码锁定 `0 m/s`，环境变量或页面选项均不能单独解锁实车运动；网页软件急停绝不替代车体物理急停拍钮。
2. **S3 既有客户端契约兼容**：`/ws/v1/stream` 保持仅推送 `{"type": "session_state", "data": ...}` 帧并在登出时以 `1008` 策略码关闭；非 S3 页面与跨端活跃状态通过 `/api/v1/overview` 与各场景会话接口同步。
3. **主机时钟跟踪项（#4）**：历史空载预观察记录到主机 `CLOCK_REALTIME` 存在约 `+467.6 ms` 周期突跳，长时建图稳定性随 #4 跟踪治理。

---

## 4. 验证记录与待现场签收边界

- **已完成本机隔离验证（2026-12-02，全部绑定 `127.0.0.1` 临时端口与 `mktemp` 临时目录，未触碰 `:11311` 或真实硬件）**：
  - `unittest` 全量套件：`53/53` 通过（含 S3、S0/S1、`drive_worker`、LAN 安全策略、手机/本机权限门禁、5+3+2 项目注册表、S7 FAST-LIVO2 配置/生命周期/防回流归档、S2/S4/S5/S6、Rosbag 低空间自动封包、外部冲突 `UID+starttime` 接管及跨项目 `409` 互斥）。
  - 独立复验脚本：`qa_can_matrix.py`（`11/11` 通过，含 128 帧排空边界）、`qa_p0.py`（`3/3` 通过）、`QA-14 lan_smoke.py`（`HTTP` 与临时 CA `HTTPS` 双模式登录、Cookie 属性、跨源/异端口/降级协议 `403`、WS `session_state` 契约与登出 `1008` 断连全部 `PASS`）。
  - Playwright 真浏览器回归：`browser_smoke.py`、`browser_hardware.py`、`browser_lan_mobile.py` 全部通过（验证「SLAM 真机控制台」标题与 Manifest、`360×800` / `390×844` 窄屏与 `1280×900` 桌面全页面零横向溢出、折叠面板、S7 闭环及桌面+手机双端并发互斥/切换/停止/登出）。
  - ROS 静态配置解析：`roslaunch --dump-params` 对生成的 `s2_slam.launch`、`scout.launch`、`s4_navigation.launch`、`s5_orbslam3.launch`、`livo_lidar.launch`、`livo_mapping.launch`、`livo_rviz.launch` 共 7 份会话配置全部解析通过。
- **尚未执行（留待 #14 独立复验及现场连接实机/真手机签收）**：
  - 当前主机未接入在线激光雷达、IMU、`can0` 与 ZED 2i（USB `2b03`），未执行实机传感器建图运行；未在主机正式开启 `wlp4s0` 局域网生产监听，真手机 Wi-Fi 实机访问待管理员授权后按 1.2 节证书流程签收。
