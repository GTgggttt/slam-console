"""Multi-SLAM capability registry, live host readiness checks, and extension loader."""
import json
import os
import stat
import subprocess
from pathlib import Path
from typing import Callable, Dict, List, Literal, Optional

import yaml
from pydantic import BaseModel, ConfigDict, Field

from .lidar_network import check_lidar_route


class ExtensionManifest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    id: str = Field(pattern=r"^ext_[a-z0-9_]+$", max_length=48)
    project_code: str = Field(pattern=r"^[a-z0-9_]+$", max_length=48)
    name: str = Field(min_length=1, max_length=80)
    subtitle: str = Field(min_length=1, max_length=120)
    ros_distro: Literal["noetic", "ros2"]
    package_name: str = Field(min_length=1, max_length=64)
    launch_path: str = Field(min_length=1, max_length=200)
    config_paths: List[str] = Field(default_factory=list)
    binary_paths: List[str] = Field(default_factory=list)
    required_devices: List[str] = Field(default_factory=list)
    optional_devices: List[str] = Field(default_factory=list)
    readiness_topics: List[str] = Field(default_factory=list)
    tf_edge: str = Field(min_length=1, max_length=80)
    expected_artifacts: List[str] = Field(default_factory=list)
    evidence_closed: bool = False
    unsupported_reason: str = Field(min_length=1, max_length=300)
    blocking_gates: List[str] = Field(default_factory=list)


DEVICE_LABELS = {
    "lidar_eno1": "RS-Helios-16P 雷达网口 (自动识别 · 192.168.1.102 → .200)",
    "imu_serial": "HI12H3 IMU 串口 (/dev/ttyUSB0)",
    "zed_usb": "ZED 2i 双目相机 (USB 3.0 VID 2b03 + ZED SDK)",
    "scout_can0": "Scout Mini 底盘 CAN (can0 · 500 kbit/s ERROR-ACTIVE)",
    "display": "本机桌面显示会话 (DISPLAY)",
}


def default_probe_devices() -> Dict[str, dict]:
    results: Dict[str, dict] = {}

    try:
        detail = check_lidar_route()
        ok = True
    except Exception as error:
        ok, detail = False, str(error)
    results["lidar_eno1"] = {"id": "lidar_eno1", "label": DEVICE_LABELS["lidar_eno1"], "ok": ok, "detail": detail}

    # 2. IMU /dev/ttyUSB0 check (read-only)
    imu_path = "/dev/ttyUSB0"
    try:
        st = os.stat(imu_path)
        imu_ok = stat.S_ISCHR(st.st_mode) and os.access(imu_path, os.R_OK | os.W_OK)
        imu_detail = "/dev/ttyUSB0 可读写" if imu_ok else "/dev/ttyUSB0 权限不足或非字符设备"
    except OSError:
        imu_ok, imu_detail = False, "未检测到 /dev/ttyUSB0"
    results["imu_serial"] = {"id": "imu_serial", "label": DEVICE_LABELS["imu_serial"], "ok": imu_ok, "detail": imu_detail}

    # 3. ZED 2i SDK + USB VID 2b03 check (read-only)
    sdk_ok = Path("/usr/local/zed").is_dir()
    usb_root = Path("/sys/bus/usb/devices")
    vendors = [
        p.read_text(encoding="utf-8", errors="ignore").strip().lower()
        for p in usb_root.glob("*/idVendor") if p.is_file()
    ] if usb_root.is_dir() else []
    usb_ok = "2b03" in vendors
    zed_ok = sdk_ok and usb_ok
    zed_detail = ("ZED SDK 与 USB 2b03 已就绪" if zed_ok
                  else ("未安装 /usr/local/zed" if not sdk_ok else "ZED SDK 已装，未插入 USB 2b03 相机"))
    results["zed_usb"] = {"id": "zed_usb", "label": DEVICE_LABELS["zed_usb"], "ok": zed_ok, "detail": zed_detail}

    # 4. Scout SocketCAN can0 check (read-only)
    try:
        can_res = subprocess.run(
            ["ip", "-details", "-json", "link", "show", "dev", "can0"],
            capture_output=True, text=True, timeout=1.5,
        )
        if can_res.returncode == 0 and can_res.stdout.strip():
            link = json.loads(can_res.stdout)[0]
            info = link.get("linkinfo", {})
            can_data = info.get("info_data", {})
            can_ok = (
                info.get("info_kind") == "can"
                and "UP" in link.get("flags", [])
                and can_data.get("state") == "ERROR-ACTIVE"
                and can_data.get("bittiming", {}).get("bitrate") == 500000
            )
            can_detail = f"state={can_data.get('state')} bitrate={can_data.get('bittiming', {}).get('bitrate')}"
        else:
            can_ok, can_detail = False, "未检测到 can0 接口"
    except Exception as error:
        can_ok, can_detail = False, str(error)
    results["scout_can0"] = {"id": "scout_can0", "label": DEVICE_LABELS["scout_can0"], "ok": can_ok, "detail": can_detail}

    # 5. Desktop DISPLAY check
    disp = os.environ.get("DISPLAY", "").strip()
    results["display"] = {
        "id": "display",
        "label": DEVICE_LABELS["display"],
        "ok": bool(disp),
        "detail": f"DISPLAY={disp}" if disp else "未设置 DISPLAY（不影响网页无头运行）",
    }
    return results


CORE_PROJECTS = (
    {
        "id": "s3",
        "project_code": "fast_lio2",
        "category": "slam",
        "name": "FAST-LIO2 三维激光惯性建图",
        "short_label": "S3 三维建图",
        "subtitle": "RS-Helios-16P + HI12H3 紧耦合三维点云建图",
        "package_checks": [
            ("fast_lio launch", "src/FAST_LIO/launch/mapping_helios16.launch"),
            ("Helios 点云适配脚本", "scripts/helios_to_fastlio.py"),
            ("FAST-LIO2 参数模板", "src/FAST_LIO/config/helios16_hi12h3.yaml"),
        ],
        "required_devices": ["lidar_eno1", "imu_serial"],
        "optional_devices": ["display"],
        "tunable_params": [
            "建图预设（室内精细 / 均衡默认 / 户外大场景）",
            "地图体素 filter_size_map、平面体素 filter_size_surf、抽稀 point_filter_num",
            "盲区 blind、局部地图范围 det_range",
            "RViz 点大小 / 样式 / 残影热刷新、PCD 与调试日志保存开关",
        ],
        "readiness_checks": [
            "/rslidar_points (≥3 Hz)", "/imu/data (≥25 Hz)", "/points_fastlio (≥3 Hz)",
            "/Odometry (≥1 Hz)", "/cloud_registered (≥1 Hz)", "TF: camera_init → body",
        ],
        "artifacts": ["scans.pcd（二进制点数与防回流校验）", "run_manifest.json", "可选位姿调试日志"],
        "default_output_dir": "data/maps/fastlio",
        "api_entry": "/api/v1/session",
    },
    {
        "id": "s7",
        "project_code": "fast_livo2_lio",
        "category": "slam",
        "name": "FAST-LIVO2 纯 LIO 三维建图",
        "short_label": "S7 FAST-LIVO2",
        "subtitle": "RS-Helios-16P 原生 XYZIRT 点云 + HI12H3 紧耦合激光惯性建图（visual_enabled=false）",
        "package_checks": [
            ("FAST-LIVO2 mapping launch", "src/FAST-LIVO2/launch/mapping_helios16_hi12h3.launch"),
            ("FAST-LIVO2 LIO 配置", "src/FAST-LIVO2/config/helios16_hi12h3_lio.yaml"),
            ("相机初始化必需配置", "src/FAST-LIVO2/config/camera_zed2i_rectified.yaml"),
            ("Helios 专用配置", "src/FAST-LIVO2/config/rslidar_helios16.yaml"),
            ("fastlivo_mapping 可执行文件", "devel/lib/fast_livo/fastlivo_mapping"),
        ],
        "required_devices": ["lidar_eno1", "imu_serial"],
        "optional_devices": ["display"],
        "tunable_params": [
            "LIO 体素大小 voxel_size、平面滤波 filter_size_surf、抽稀步长 point_filter_num、盲区 blind",
            "PCD 保存滤波 filter_size_pcd、点云保存开关 save_pcd、evo 位姿轨迹导出开关 save_pose",
            "原生读取 /rslidar_points（无需 FAST-LIO2 点云转换适配器）",
        ],
        "readiness_checks": [
            "/rslidar_points (≥3 Hz)", "/imu/data (≥25 Hz)",
            "/fast_livo2/odometry (≥1 Hz)", "/fast_livo2/cloud_registered (≥1 Hz)",
            "TF: camera_init → aft_mapped",
        ],
        "artifacts": ["all_raw_points.pcd（二进制点数与防回流校验）", "可选 lidar_poses.txt", "可选 <run_id>.txt (evo 轨迹)", "run_manifest.json"],
        "default_output_dir": "data/maps/fast_livo2",
        "api_entry": "/api/v1/livo",
    },
    {
        "id": "s2",
        "project_code": "cartographer_2d",
        "category": "slam",
        "name": "Cartographer 二维栅格建图",
        "short_label": "S2 二维建图",
        "subtitle": "RS-Helios-16P 二维子图闭环与栅格地图导出（可直接供 S4 导航选图）",
        "package_checks": [
            ("Cartographer 2D Lua", "src/cartographer_ros/src/cartographer_ros/cartographer_ros/configuration_files/rs_helios_16p_2d.lua"),
            ("S2 基准 launch", "launch/scout_mini_rshelios_slam.launch"),
        ],
        "required_devices": ["lidar_eno1"],
        "optional_devices": ["scout_can0", "display"],
        "tunable_params": [
            "栅格地图分辨率 resolution（0.02 / 0.05 / 0.10 m）",
            "雷达安装高度 lidar_z（base_link → rslidar）",
            "可选同步拉起受控 Scout 底盘（强制 simulated_robot=false, pub_tf=false）",
            "运行中一键保存地图与停机自动存图开关",
        ],
        "readiness_checks": [
            "/rslidar_points (≥3 Hz)", "/map (周期栅格更新)", "TF: map → base_link",
            "启用底盘时附加：CAN 双帧反馈 + /odom (≥10 Hz)",
        ],
        "artifacts": ["map.pbstream", "map.pgm", "map.yaml（纯相对路径 image: map.pgm）", "run_manifest.json"],
        "default_output_dir": "data/maps/cartographer",
        "api_entry": "/api/v1/nav_slam/s2",
    },
    {
        "id": "s5",
        "project_code": "orb_slam3",
        "category": "slam",
        "name": "ORB-SLAM3 实时视觉/视觉惯性建图",
        "short_label": "S5 ORB-SLAM3",
        "subtitle": "ZED 2i SDK 直连双目 / 双目惯性特征法 SLAM",
        "package_checks": [
            ("ORB-SLAM3 双目 launch", "src/orb_slam3_ros/launch/zed2i_live_stereo.launch"),
            ("ORB-SLAM3 双目惯性 launch", "src/orb_slam3_ros/launch/zed2i_live_stereo_inertial.launch"),
            ("ORB 词袋字典", "src/orb_slam3_ros/orb_slam3/Vocabulary/ORBvoc.txt.bin"),
        ],
        "required_devices": ["zed_usb"],
        "optional_devices": ["display"],
        "tunable_params": [
            "模式切换（Stereo-Inertial 双目惯性 / Stereo 纯双目）",
            "相机标定 YAML 白名单选择与实机打开相机序列号 SN 交叉校对",
            "录包监控图像/IMU 话题发布开关、Pangolin 窗口开关",
        ],
        "readiness_checks": [
            "/zed2i_live_stereo*/slam_odometry (≥1 Hz)", "/zed2i_live_stereo*/camera_pose",
            "惯性录包话题开启时：/camera/left/image_rect (≥5 Hz), /camera/imu (≥25 Hz)",
            "TF: world → camera",
        ],
        "artifacts": ["CameraTrajectory.txt (TUM)", "KeyFrameTrajectory.txt (TUM)", "实时里程计 CSV", "run_manifest.json"],
        "default_output_dir": "data/trajectories/orbslam3",
        "api_entry": "/api/v1/vision/s5",
    },
    {
        "id": "s6",
        "project_code": "vins_fusion",
        "category": "slam",
        "name": "VINS-Fusion 实时双目惯性里程计",
        "short_label": "S6 VINS-Fusion",
        "subtitle": "ZED 2i 在线静止几何/重力自检与紧耦合双目 VIO + 可选回环",
        "package_checks": [
            ("VINS 实时运行器 run_live.py", "src/VINS-Fusion/config/zed2i_live/run_live.py"),
            ("VINS 模板配置", "src/VINS-Fusion/config/zed2i_live/zed2i_live_stereo_imu_config.yaml"),
        ],
        "required_devices": ["zed_usb"],
        "optional_devices": ["display"],
        "tunable_params": [
            "固定已验证模式 Stereo-IMU（纯双目无现成实机入口，不伪造开关）",
            "相机序列号 serial_number、命名空间 camera_name、静止自检超时 startup_timeout",
            "回环融合开关 loop_closure（loop_fusion_node）",
        ],
        "readiness_checks": [
            "启动前 3 秒静止 IMU 重力与双目光流正深度自检（startup_check.json）",
            "/<cam>/zed_node/left/image_rect_color (≥5 Hz)", "/<cam>/zed_node/imu/data (≥25 Hz)",
            "/vins_estimator/imu_propagate & /vins_estimator/odometry",
        ],
        "artifacts": ["vio.csv", "vio_loop.csv（开启回环时）", "calibration_check.json", "runtime_summary.json", "run_manifest.json"],
        "default_output_dir": "data/trajectories/vins",
        "api_entry": "/api/v1/vision/s6",
    },
    {
        "id": "s4",
        "project_code": "scout_navigation",
        "category": "aux",
        "name": "Scout ROS 原生自主导航（静态零速联调）",
        "short_label": "S4 自主导航",
        "subtitle": "加载 2D 栅格地图执行 AMCL 定位、激光高度窗转换与 move_base 路径规划",
        "package_checks": [
            ("Scout 导航 launch", "src/scout_ros/scout_navigation/launch/simple_navigation.launch"),
            ("DWA 参数模板", "src/scout_ros/scout_navigation/config/dwa_local_planner_params.yaml"),
        ],
        "required_devices": ["lidar_eno1", "scout_can0"],
        "optional_devices": ["display"],
        "tunable_params": [
            "2D 栅格地图自动扫描下拉选择（含 S2 新归档地图）",
            "初始位姿 initial_pose_x / y / a、雷达高度 lidar_z、点云转激光高度窗 min/max_height",
            "DWA 规划速度上限 max_vel_x / max_vel_theta、目标点下发与取消（最终底盘出口硬锁 0 m/s）",
        ],
        "readiness_checks": [
            "Scout CAN 新鲜系统+运动双帧", "/odom (≥10 Hz)", "/rslidar_points (≥3 Hz)",
            "/scan (≥3 Hz)", "/map (锁存栅格)", "TF: map → base_link",
        ],
        "artifacts": ["run_manifest.json（记录地图、位姿与限速快照）"],
        "default_output_dir": "data/logs/navigation",
        "api_entry": "/api/v1/nav_slam/s4",
    },
    {
        "id": "s1",
        "project_code": "scout_ekf",
        "category": "aux",
        "name": "Scout Mini + HI12H3 EKF 融合定位",
        "short_label": "S1 底盘定位",
        "subtitle": "轮速里程计与 IMU 扩展卡尔曼滤波融合（EKF 独占 odom → base_link）",
        "package_checks": [
            ("EKF 融合 launch", "launch/scout_mini_hi12h3_ekf.launch"),
        ],
        "required_devices": ["scout_can0", "imu_serial"],
        "optional_devices": ["display"],
        "tunable_params": ["IMU 串口与波特率、融合频率 frequency、6 自由度安装外参初值"],
        "readiness_checks": ["Scout CAN 新鲜双帧", "/odom (≥10 Hz)", "/imu/data (≥25 Hz)", "/odometry/filtered (≥5 Hz)", "唯一 TF: odom → base_link"],
        "artifacts": ["会话诊断日志"],
        "default_output_dir": "data/logs/console",
        "api_entry": "/api/v1/hardware",
    },
    {
        "id": "s0",
        "project_code": "hardware_check",
        "category": "aux",
        "name": "单模块与组合硬件点检",
        "short_label": "S0 硬件点检",
        "subtitle": "CAN 被动只读、HI12H3、Helios 雷达、ZED 2i 与受控 Scout 驱动独立/组合点检",
        "package_checks": [],
        "required_devices": [],
        "optional_devices": ["scout_can0", "imu_serial", "lidar_eno1", "zed_usb", "display"],
        "tunable_params": ["模块多选组合（can / imu / lidar / zed / scout）、IMU 串口与波特率"],
        "readiness_checks": ["按所选模块逐项校验 CAN 协议帧或对应传感器话题频率"],
        "artifacts": ["会话点检日志（可挂接通用 Rosbag 录制）"],
        "default_output_dir": "data/logs/console",
        "api_entry": "/api/v1/hardware",
    },
)


class ProjectRegistry:
    def __init__(self, workspace: Path, extensions_dir: Path,
                 device_prober: Callable[[], Dict[str, dict]] = default_probe_devices):
        self.workspace = workspace
        self.extensions_dir = extensions_dir
        self.device_prober = device_prober

    def load_extensions(self) -> List[ExtensionManifest]:
        if not self.extensions_dir.is_dir():
            return []
        manifests = []
        for path in sorted(self.extensions_dir.glob("*.yaml")):
            if path.is_symlink() or not path.is_file():
                continue
            data = yaml.safe_load(path.read_text(encoding="utf-8"))
            manifests.append(ExtensionManifest(**data))
        return manifests

    def inspect(self) -> dict:
        devices = self.device_prober()
        projects = []

        for spec in CORE_PROJECTS:
            pkg_items = []
            missing_pkgs = []
            for label, rel in spec["package_checks"]:
                exists = (self.workspace / rel).exists()
                pkg_items.append({"label": label, "path": rel, "ok": exists})
                if not exists:
                    missing_pkgs.append(f"{label} ({rel})")

            req_devs = [devices[d] for d in spec["required_devices"] if d in devices]
            opt_devs = [devices[d] for d in spec["optional_devices"] if d in devices]
            missing_devs = [d["label"] for d in req_devs if not d["ok"]]
            ready_now = not missing_pkgs and not missing_devs

            if missing_pkgs:
                summary = "缺少工作区包/配置：" + "、".join(missing_pkgs)
            elif missing_devs:
                summary = "包已就绪，待连接外设：" + "、".join(missing_devs)
            else:
                summary = "本机包与必需外设均就绪，可直接预检启动"

            projects.append({
                "id": spec["id"],
                "project_code": spec["project_code"],
                "category": spec["category"],
                "name": spec["name"],
                "short_label": spec["short_label"],
                "subtitle": spec["subtitle"],
                "supported": True,
                "ready_now": ready_now,
                "availability_summary": summary,
                "package_checks": pkg_items,
                "missing_packages": missing_pkgs,
                "required_devices": req_devs,
                "optional_devices": opt_devs,
                "missing_devices": missing_devs,
                "tunable_params": spec["tunable_params"],
                "readiness_checks": spec["readiness_checks"],
                "artifacts": spec["artifacts"],
                "default_output_dir": spec["default_output_dir"],
                "api_entry": spec["api_entry"],
                "unsupported_reason": None,
                "blocking_gates": [],
            })

        for ext in self.load_extensions():
            all_paths = [ext.launch_path, *ext.config_paths, *ext.binary_paths]
            pkg_items = [{"label": Path(p).name, "path": p, "ok": (self.workspace / p).exists()} for p in all_paths]
            missing_pkgs = [p for p in all_paths if not (self.workspace / p).exists()]
            req_devs = [devices[d] for d in ext.required_devices if d in devices]
            missing_devs = [d["label"] for d in req_devs if not d["ok"]]
            supported = bool(ext.evidence_closed and ext.ros_distro == "noetic" and not missing_pkgs)
            projects.append({
                "id": ext.id,
                "project_code": ext.project_code,
                "category": "extension",
                "name": ext.name,
                "short_label": ext.name,
                "subtitle": ext.subtitle,
                "supported": supported,
                "ready_now": False,
                "availability_summary": ext.unsupported_reason,
                "package_checks": pkg_items,
                "missing_packages": missing_pkgs,
                "required_devices": req_devs,
                "optional_devices": [devices[d] for d in ext.optional_devices if d in devices],
                "missing_devices": missing_devs,
                "tunable_params": [],
                "readiness_checks": [*ext.readiness_topics, f"TF: {ext.tf_edge}"],
                "artifacts": ext.expected_artifacts,
                "default_output_dir": f"data/maps/{ext.project_code}",
                "api_entry": f"/api/v1/extensions/{ext.id}/start",
                "unsupported_reason": ext.unsupported_reason,
                "blocking_gates": ext.blocking_gates,
            })

        return {"devices": devices, "projects": projects}

    def start_extension(self, ext_id: str):
        for ext in self.load_extensions():
            if ext.id == ext_id:
                if not ext.evidence_closed:
                    raise RuntimeError(ext.unsupported_reason)
                raise RuntimeError("该扩展项目尚未绑定执行器")
        raise KeyError(ext_id)
