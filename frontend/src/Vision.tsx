import { useEffect, useRef, useState } from "react";
import { ChassisControl, ChassisSafetyState } from "./ChassisControl";
import { ResizableSplit, RuntimeParamStrip } from "./ResizablePanels";
import { RecentArchives } from "./S3Options";
import { api, ApiError, ArchiveRecord, LogLine, RunPhase, SaveStatus, TopicState } from "./session";

type VisionScenario = "s5" | "s6";
type S5Mode = "stereo" | "stereo_inertial";
type S6Mode = "stereo_imu" | "stereo";
type S5Resolution = "VGA" | "HD720" | "HD1080" | "HD2K";
type S5Fps = 15 | 30 | 60 | 100;
type TrajPlane = "xy" | "xz";
const ORB_FEATURE_PRESETS = [1500, 2000, 2800, 3500, 5000] as const;

interface ResolutionPreset {
  label: string;
  width: number;
  height: number;
  fps_options: S5Fps[];
  default_fps: S5Fps;
  fx: number;
  fy: number;
  cx: number;
  cy: number;
  baseline_m: number;
  bf: number;
  conf_section: string;
}

interface VisionPose {
  x: number;
  y: number;
  z: number;
  roll_deg: number;
  pitch_deg: number;
  yaw_deg: number;
}

interface VisionTrajectory {
  points: [number, number, number][];
  distance_m: number;
  count: number;
}

interface VisionState {
  scenario: VisionScenario;
  phase: RunPhase;
  step: string | null;
  run_id: string | null;
  error: string | null;
  map_path: string | null;
  manifest_path: string | null;
  save_status: SaveStatus;
  topics: Record<string, TopicState>;
  tf: boolean;
  pose?: VisionPose | null;
  trajectory?: VisionTrajectory;
  preview_seq?: number;
  has_preview?: boolean;
  rviz: boolean;
  detected_serial_number: number | null;
  sn_warning: string | null;
  can_protocol?: string | null;
  safety?: ChassisSafetyState;
  drive_window?: boolean;
  motion_window?: boolean;
  motion_allowed?: boolean;
  use_scout?: boolean;
  settings?: Record<string, unknown>;
  logs: LogLine[];
  log_directory: string;
}

interface VisionOptions {
  orbslam3_configs: Record<S5Mode, string[]>;
  detected_serial_numbers?: number[];
  resolution_presets?: Record<S5Resolution, ResolutionPreset>;
  drive_window?: boolean;
  motion_window?: boolean;
  motion_window_armed?: boolean;
  local_operator?: boolean;
  remote_chassis_motion_allowed?: boolean;
}

const DEFAULT_RESOLUTION_PRESETS: Record<S5Resolution, ResolutionPreset> = {
  VGA: {
    label: "VGA (672×376)",
    width: 672,
    height: 376,
    fps_options: [15, 30, 60, 100],
    default_fps: 30,
    fx: 477.795,
    fy: 477.9375,
    cx: 334.0025,
    cy: 177.55775,
    baseline_m: 0.119809,
    bf: 57.2441,
    conf_section: "LEFT_CAM_VGA",
  },
  HD720: {
    label: "HD720 (1280×720)",
    width: 1280,
    height: 720,
    fps_options: [15, 30, 60],
    default_fps: 30,
    fx: 955.59,
    fy: 955.875,
    cx: 637.005,
    cy: 340.1155,
    baseline_m: 0.119809,
    bf: 114.4883,
    conf_section: "LEFT_CAM_HD",
  },
  HD1080: {
    label: "HD1080 (1920×1080)",
    width: 1920,
    height: 1080,
    fps_options: [15, 30],
    default_fps: 30,
    fx: 1911.18,
    fy: 1911.75,
    cx: 957.01,
    cy: 503.231,
    baseline_m: 0.119809,
    bf: 228.9766,
    conf_section: "LEFT_CAM_FHD",
  },
  HD2K: {
    label: "HD2K (2208×1242)",
    width: 2208,
    height: 1242,
    fps_options: [15],
    default_fps: 15,
    fx: 1911.18,
    fy: 1911.75,
    cx: 1101.01,
    cy: 584.231,
    baseline_m: 0.119809,
    bf: 228.9766,
    conf_section: "LEFT_CAM_2K",
  },
};

const RESOLUTION_ORDER: S5Resolution[] = ["VGA", "HD720", "HD1080", "HD2K"];

const phaseLabels: Record<RunPhase, string> = {
  IDLE: "待命", PREFLIGHT: "预检中", STARTING: "启动中",
  RUNNING: "运行中", STOPPING_SAVING: "正在结束运行", ERROR: "异常",
};

const stepLabels: Record<string, string> = {
  preflight: "ZED USB / SDK 与目录预检",
  master: "ROS Master",
  probe: "视觉状态与实时预览探针",
  safety: "车端速度安全出口与 CAN 反馈",
  scout: "Scout Mini 底盘驱动",
  orbslam3: "启动 ORB-SLAM3 节点",
  vins: "ZED 静止标定自检与 VINS-Fusion",
  stopping: "停止节点并写出轨迹",
};

function fmtCoord(value: number | undefined): string {
  if (typeof value !== "number" || !Number.isFinite(value)) return "—";
  const sign = value > 0.0005 ? "+" : "";
  return `${sign}${value.toFixed(3)} m`;
}

function fmtDeg(value: number | undefined): string {
  if (typeof value !== "number" || !Number.isFinite(value)) return "—";
  const sign = value > 0.05 ? "+" : "";
  return `${sign}${value.toFixed(1)}°`;
}

function niceGridStep(span: number): number {
  const raw = Math.max(span / 5, 0.2);
  const steps = [0.2, 0.5, 1, 2, 5, 10, 20, 50];
  return steps.find((step) => step >= raw) ?? 50;
}

function TrajectoryCanvas({
  points,
  pose,
  plane,
  ariaLabel,
  emptyHint,
}: {
  points: [number, number, number][];
  pose: VisionPose | null;
  plane: TrajPlane;
  ariaLabel: string;
  emptyHint: string;
}) {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext("2d");
    if (!ctx) return;

    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const width = Math.max(260, Math.round(canvas.clientWidth || 420));
    const height = Math.max(180, Math.round(canvas.clientHeight || 240));
    if (canvas.width !== Math.round(width * dpr) || canvas.height !== Math.round(height * dpr)) {
      canvas.width = Math.round(width * dpr);
      canvas.height = Math.round(height * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    // Background
    const bgGrad = ctx.createLinearGradient(0, 0, 0, height);
    bgGrad.addColorStop(0, "#0b1118");
    bgGrad.addColorStop(1, "#080c12");
    ctx.fillStyle = bgGrad;
    ctx.fillRect(0, 0, width, height);

    const project = (pt: [number, number, number]): [number, number] => (
      plane === "xy" ? [pt[0], pt[1]] : [pt[0], pt[2]]
    );

    const projected = points.map(project);
    if (pose) {
      projected.push(project([pose.x, pose.y, pose.z]));
    }

    const pad = 28;
    let minU = -1.0;
    let maxU = 1.0;
    let minV = -1.0;
    let maxV = 1.0;
    if (projected.length > 0) {
      minU = Math.min(0, ...projected.map((p) => p[0]));
      maxU = Math.max(0, ...projected.map((p) => p[0]));
      minV = Math.min(0, ...projected.map((p) => p[1]));
      maxV = Math.max(0, ...projected.map((p) => p[1]));
    }

    const spanU = Math.max(1.2, (maxU - minU) * 1.25);
    const spanV = Math.max(1.2, (maxV - minV) * 1.25);
    const centerU = (minU + maxU) * 0.5;
    const centerV = (minV + maxV) * 0.5;
    const scale = Math.min((width - pad * 2) / spanU, (height - pad * 2) / spanV);

    const toPx = (u: number, v: number): [number, number] => [
      width * 0.5 + (u - centerU) * scale,
      height * 0.5 - (v - centerV) * scale,
    ];

    // Metric grid
    const gridStep = niceGridStep(Math.max(spanU, spanV));
    const uStart = Math.floor((centerU - width / (2 * scale)) / gridStep) * gridStep;
    const uEnd = Math.ceil((centerU + width / (2 * scale)) / gridStep) * gridStep;
    const vStart = Math.floor((centerV - height / (2 * scale)) / gridStep) * gridStep;
    const vEnd = Math.ceil((centerV + height / (2 * scale)) / gridStep) * gridStep;

    ctx.lineWidth = 1;
    for (let u = uStart; u <= uEnd + 1e-6; u += gridStep) {
      const [x] = toPx(u, 0);
      ctx.strokeStyle = Math.abs(u) < 1e-4 ? "#2f4150" : "#1c252d";
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, height);
      ctx.stroke();
    }
    for (let v = vStart; v <= vEnd + 1e-6; v += gridStep) {
      const [, y] = toPx(0, v);
      ctx.strokeStyle = Math.abs(v) < 1e-4 ? "#2f4150" : "#1c252d";
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(width, y);
      ctx.stroke();
    }

    // Origin marker
    const [ox, oy] = toPx(0, 0);
    ctx.strokeStyle = "#4c6375";
    ctx.beginPath();
    ctx.moveTo(ox - 6, oy);
    ctx.lineTo(ox + 6, oy);
    ctx.moveTo(ox, oy - 6);
    ctx.lineTo(ox, oy + 6);
    ctx.stroke();

    // Trajectory polyline
    if (points.length >= 2) {
      ctx.save();
      ctx.strokeStyle = "#ccf279";
      ctx.shadowColor = "rgba(204, 242, 121, 0.35)";
      ctx.shadowBlur = 6;
      ctx.lineWidth = 2.2;
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      ctx.beginPath();
      points.forEach((pt, idx) => {
        const [u, v] = project(pt);
        const [px, py] = toPx(u, v);
        if (idx === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.stroke();
      ctx.restore();
    }

    // Start marker
    if (points.length > 0) {
      const [su, sv] = project(points[0]);
      const [sx, sy] = toPx(su, sv);
      ctx.fillStyle = "#38bdf8";
      ctx.beginPath();
      ctx.arc(sx, sy, 4, 0, Math.PI * 2);
      ctx.fill();
    }

    // Current pose + heading arrow
    if (pose) {
      const [cu, cv] = project([pose.x, pose.y, pose.z]);
      const [cx, cy] = toPx(cu, cv);
      const yawRad = (pose.yaw_deg * Math.PI) / 180;
      const dx = Math.cos(yawRad) * 15;
      const dy = -Math.sin(yawRad) * 15;
      ctx.save();
      ctx.shadowColor = "rgba(74, 222, 128, 0.5)";
      ctx.shadowBlur = 8;
      ctx.strokeStyle = "#4ade80";
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(cx + dx, cy + dy);
      ctx.stroke();

      ctx.fillStyle = "#4ade80";
      ctx.beginPath();
      ctx.arc(cx, cy, 4.8, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();
    }

    // Axis labels & scale legend
    ctx.fillStyle = "#9aabb5";
    ctx.font = '11px "IBM Plex Mono", monospace';
    ctx.fillText(plane === "xy" ? "平面: X-Y" : "平面: X-Z", 10, 18);

    const barPx = gridStep * scale;
    if (barPx >= 24 && barPx <= width * 0.45) {
      const bx = 10;
      const by = height - 12;
      ctx.strokeStyle = "#9aabb5";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(bx, by);
      ctx.lineTo(bx + barPx, by);
      ctx.stroke();
      ctx.fillText(`${gridStep} m`, bx + barPx + 6, by + 3);
    }

    if (points.length === 0 && !pose) {
      ctx.fillStyle = "#8a9ca8";
      ctx.font = '12px Inter, "Noto Sans SC", sans-serif';
      ctx.textAlign = "center";
      ctx.fillText(emptyHint, width * 0.5, height * 0.5 - 4);
      ctx.textAlign = "left";
    }
  }, [points, pose, plane, emptyHint]);

  return <canvas ref={canvasRef} className="vision-traj-canvas" aria-label={ariaLabel} />;
}

export function Vision({ scenario, expired, renderLogs }: {
  scenario: VisionScenario;
  expired: () => void;
  renderLogs: (lines: LogLine[]) => React.ReactNode;
}) {
  const [state, setState] = useState<VisionState | null>(null);
  const [configs, setConfigs] = useState<Record<S5Mode, string[]>>({ stereo: [], stereo_inertial: [] });
  const [resolutionPresets, setResolutionPresets] = useState<Record<S5Resolution, ResolutionPreset>>(DEFAULT_RESOLUTION_PRESETS);
  const [detectedSns, setDetectedSns] = useState<number[]>([]);
  const [archives, setArchives] = useState<ArchiveRecord[]>([]);
  const [driveWindow, setDriveWindow] = useState(false);
  const [motionWindow, setMotionWindow] = useState(false);
  const [motionWindowArmed, setMotionWindowArmed] = useState(false);
  const [localOperator, setLocalOperator] = useState(true);
  const [remoteMotionAllowed, setRemoteMotionAllowed] = useState(false);

  // S5 draft
  const [s5Mode, setS5Mode] = useState<S5Mode>("stereo_inertial");
  const [s5Yaml, setS5Yaml] = useState("zed2i_SN30889677_HD_inertial.yaml");
  const [cameraResolution, setCameraResolution] = useState<S5Resolution>("HD720");
  const [cameraFps, setCameraFps] = useState<S5Fps>(30);
  const [useOfficialCalib, setUseOfficialCalib] = useState(true);
  const [orbNFeatures, setOrbNFeatures] = useState(2800);
  const [s5ExpectedSn, setS5ExpectedSn] = useState("");
  const [enablePangolin, setEnablePangolin] = useState(false);
  const [enableRecordTopics, setEnableRecordTopics] = useState(true);
  const [showLiveImage, setShowLiveImage] = useState(true);
  const [showLiveTrajectory, setShowLiveTrajectory] = useState(true);
  const [useScout, setUseScout] = useState(false);
  const [confirmDrive, setConfirmDrive] = useState(false);
  const [enableMotion, setEnableMotion] = useState(false);
  const [maxLinear, setMaxLinear] = useState(0.35);
  const [maxAngular, setMaxAngular] = useState(0.8);
  const [trajPlane, setTrajPlane] = useState<TrajPlane>("xy");
  const [previewFailedSeq, setPreviewFailedSeq] = useState<number>(0);

  // S6 draft
  const [s6Mode, setS6Mode] = useState<S6Mode>("stereo_imu");
  const [cameraName, setCameraName] = useState("zed2i");
  const [serialNumber, setSerialNumber] = useState(0);
  const [loopClosure, setLoopClosure] = useState(false);
  const [startupTimeout, setStartupTimeout] = useState(45);

  // Shared output draft
  const [outputDir, setOutputDir] = useState("");
  const [expName, setExpName] = useState("");
  const [paramsCollapsed, setParamsCollapsed] = useState(false);
  const [statusCollapsed, setStatusCollapsed] = useState(false);
  const [pending, setPending] = useState("");
  const [notice, setNotice] = useState<{ ok: boolean; detail: string } | null>(null);

  async function refreshArchives() {
    try {
      const res = await api<{ archives: ArchiveRecord[] }>("vision/archives");
      setArchives(res.archives);
    } catch (err) {
      if (err instanceof ApiError && err.status === 401) expired();
    }
  }

  useEffect(() => {
    let live = true;
    let timer: number;
    async function poll() {
      try {
        const snap = await api<VisionState>("vision/session");
        if (live) setState(snap);
      } catch (err) {
        if (live && err instanceof ApiError && err.status === 401) expired();
      }
      if (live) timer = window.setTimeout(poll, 350);
    }
    void poll();
    void api<VisionOptions>("vision/scenarios").then((res) => {
      if (!live) return;
      setConfigs(res.orbslam3_configs);
      setDetectedSns(res.detected_serial_numbers ?? []);
      if (res.resolution_presets) setResolutionPresets(res.resolution_presets);
      setDriveWindow(Boolean(res.drive_window));
      setMotionWindow(Boolean(res.motion_window));
      setMotionWindowArmed(Boolean(res.motion_window_armed));
      setLocalOperator(res.local_operator !== false);
      setRemoteMotionAllowed(Boolean(res.remote_chassis_motion_allowed));
    }).catch((err: unknown) => {
      if (live && err instanceof ApiError && err.status === 401) expired();
    });
    void refreshArchives();
    return () => { live = false; window.clearTimeout(timer); };
  }, [expired, scenario]);

  useEffect(() => {
    if (state?.manifest_path) void refreshArchives();
  }, [state?.manifest_path]);

  function onModeChange(nextMode: S5Mode) {
    setS5Mode(nextMode);
    setTrajPlane(nextMode === "stereo" ? "xz" : "xy");
    const list = configs[nextMode];
    const preferred = list.find((item) => item.includes("zed2i_SN30889677")) ?? list[0] ?? "";
    if (preferred) {
      setS5Yaml(preferred);
    }
  }

  function onResolutionChange(nextRes: S5Resolution) {
    setCameraResolution(nextRes);
    const preset = resolutionPresets[nextRes];
    if (preset && !preset.fps_options.includes(cameraFps)) {
      setCameraFps(preset.default_fps);
    }
  }

  function onYamlChange(nextYaml: string) {
    setS5Yaml(nextYaml);
  }

  const active = Boolean(state && state.phase !== "IDLE" && state.phase !== "ERROR");
  const forPage = state?.scenario === scenario ? state : null;
  const editable = Boolean(state) && !active && !pending;
  const effectiveDriveWindow = (driveWindow && localOperator) || remoteMotionAllowed;
  const effectiveMotionWindow = (motionWindow && localOperator) || remoteMotionAllowed;
  const canStart = editable && (
    scenario !== "s5"
    || (Boolean(s5Yaml) && (!useScout || (effectiveDriveWindow && confirmDrive)))
  );

  function buildPayload() {
    const output = { output_dir: outputDir.trim() || null, map_name: expName.trim() || null };
    if (scenario === "s5") {
      const snTrim = s5ExpectedSn.trim();
      const clampedFeatures = Math.min(8000, Math.max(500, Math.round(orbNFeatures) || 2800));
      return {
        mode: s5Mode,
        settings_yaml: s5Yaml,
        camera_resolution: cameraResolution,
        camera_fps: cameraFps,
        use_official_calib: useOfficialCalib,
        orb_n_features: clampedFeatures,
        expected_serial_number: snTrim ? Number(snTrim) : null,
        enable_pangolin: enablePangolin,
        enable_record_topics: enableRecordTopics,
        enable_live_preview: showLiveImage,
        enable_live_trajectory: showLiveTrajectory,
        use_scout: useScout,
        confirm_drive: Boolean(useScout && confirmDrive),
        enable_motion: Boolean(useScout && confirmDrive && effectiveMotionWindow && enableMotion),
        max_linear: maxLinear,
        max_angular: maxAngular,
        output,
      };
    }
    return {
      mode: s6Mode,
      camera_name: cameraName.trim(),
      serial_number: serialNumber,
      loop_closure: loopClosure,
      startup_timeout: startupTimeout,
      enable_live_preview: showLiveImage,
      enable_live_trajectory: showLiveTrajectory,
      output,
    };
  }

  async function act(action: "preflight" | "start" | "stop" | "rviz" | "estop" | "reset") {
    if (pending) return;
    setPending(action);
    setNotice(null);
    try {
      if (action === "preflight") {
        setNotice(await api(`vision/${scenario}/preflight`, "POST", buildPayload()));
      } else if (action === "start") {
        setPreviewFailedSeq(0);
        setState(await api<VisionState>(`vision/${scenario}/start`, "POST", buildPayload()));
      } else if (action === "stop") {
        setState(await api<VisionState>("vision/stop", "POST", { defer_save: true }));
      } else if (action === "rviz") {
        setState(await api<VisionState>("vision/rviz/toggle", "POST"));
      } else {
        await api("vision/control", "POST", { action, run_id: state?.run_id });
        setNotice({ ok: true, detail: action === "estop" ? "已锁存 S5 底盘软件急停" : "已复位 S5 底盘软件急停" });
      }
    } catch (err) {
      if (err instanceof ApiError && err.status === 401) expired();
      else setNotice({ ok: false, detail: err instanceof Error ? err.message : "操作失败" });
    } finally {
      setPending("");
    }
  }

  const yamlOptions = configs[s5Mode];
  const activePreset = resolutionPresets[cameraResolution] ?? DEFAULT_RESOLUTION_PRESETS.HD720;
  const previewSeq = forPage?.preview_seq ?? 0;
  const backendPreviewEnabled = forPage?.settings?.enable_live_preview !== false;
  const backendTrajectoryEnabled = forPage?.settings?.enable_live_trajectory !== false;
  const showLiveBody = showLiveImage || showLiveTrajectory;
  const showPreviewImg = Boolean(
    showLiveImage
    && backendPreviewEnabled
    && forPage?.has_preview
    && previewSeq > 0
    && previewFailedSeq !== previewSeq
  );
  const previewSrc = showPreviewImg
    ? `/api/v1/vision/preview?run=${encodeURIComponent(forPage?.run_id ?? "")}&seq=${previewSeq}`
    : "";
  const trajPoints = forPage?.trajectory?.points ?? [];
  const trajDist = forPage?.trajectory?.distance_m ?? 0;
  const poseCount = forPage?.trajectory?.count ?? 0;
  const livePose = forPage?.pose ?? null;
  const runningRes = (forPage?.settings?.camera_resolution as string | undefined) ?? cameraResolution;
  const runningFps = (forPage?.settings?.camera_fps as number | undefined) ?? cameraFps;
  const runningOrbFeatures = (forPage?.settings?.orb_n_features as number | undefined) ?? orbNFeatures;
  const runningS6Mode = (forPage?.settings?.mode as S6Mode | undefined) ?? s6Mode;
  const s5ScoutActive = Boolean(forPage?.use_scout);
  const isS5 = scenario === "s5";
  const liveTitle = isS5 ? "ORB-SLAM3 实时运行效果" : "VINS-Fusion 实时运行效果";
  const previewAlt = isS5 ? "ORB-SLAM3 实时跟踪画面" : "VINS-Fusion 实时跟踪画面";
  const trajAriaLabel = isS5 ? "ORB-SLAM3 实时轨迹图" : "VINS-Fusion 实时轨迹图";
  const trajEmptyHint = isS5
    ? "启动 ORB-SLAM3 后将实时绘制 slam_odometry 轨迹"
    : "启动 VINS-Fusion 后将实时绘制 /vins_estimator/odometry 轨迹";

  return (
    <main className="container dashboard">
      <div className="headline">
        <div>
          <div className="eyebrow">
            <span>{scenario.toUpperCase()}</span>
            {scenario === "s5"
              ? "ZED 2i SDK 直连 / ORB-SLAM3"
              : (runningS6Mode === "stereo" ? "ZED 2i ROS / VINS-Fusion 纯双目 Stereo" : "ZED 2i ROS / VINS-Fusion Stereo-IMU")}
          </div>
          <h1>{scenario === "s5" ? "ZED 2i + ORB-SLAM3 实时视觉建图" : "ZED 2i + VINS-Fusion 实时视觉惯性里程计"}</h1>
        </div>
        <span role="status" className={"state state-" + (forPage?.phase ?? "IDLE")}>
          <i />{forPage ? phaseLabels[forPage.phase] : "待命"}
        </span>
      </div>

      {active && !forPage && (
        <p className="notice bad" role="alert">{state?.scenario.toUpperCase()} 会话正在运行，同一相机不可并发占用，请先停止当前会话。</p>
      )}

      <div className="actions">
        <button disabled={!editable} onClick={() => void act("preflight")}>
          {pending === "preflight" ? "检查中" : "运行预检"}
        </button>
        <button className="primary" disabled={!canStart} onClick={() => void act("start")}>
          {scenario === "s5" ? "启动 ORB-SLAM3" : "启动 VINS-Fusion"}
        </button>
        <button className="danger" disabled={!forPage || !active || forPage.phase === "STOPPING_SAVING" || Boolean(pending)}
          onClick={() => void act("stop")}>
          结束运行并选择保存
        </button>
        <button disabled={forPage?.phase !== "RUNNING" || Boolean(pending)} onClick={() => void act("rviz")}>
          {forPage?.rviz ? "关闭本机 RViz" : "打开本机 RViz"}
        </button>
        <span className="step">{forPage?.step ? stepLabels[forPage.step] ?? forPage.step : ""}</span>
      </div>

      {notice && <pre className={"notice " + (notice.ok ? "good" : "bad")} role="status">{notice.detail}</pre>}
      {forPage?.error && <p className="notice bad" role="alert">{forPage.error}</p>}
      {forPage?.sn_warning && <p className="notice bad" role="alert">{forPage.sn_warning}</p>}
      {forPage?.manifest_path && (forPage.save_status === "saved" || forPage.save_status === "diagnostics_only") && (
        <div className={"notice " + (forPage.save_status === "saved" ? "good" : "bad")} role="status">
          <strong>
            {forPage.save_status === "saved"
              ? "视觉轨迹与运行清单已归档"
              : "节点退出未产出非空位姿轨迹，仅归档运行诊断清单（请检查纹理/初始化过程）"}
          </strong>
          {forPage.map_path && <code>{forPage.map_path}</code>}
          <code>{forPage.manifest_path}</code>
        </div>
      )}

      <section className="panel vision-live-panel" aria-label={liveTitle}>
        <div className="section-heading">
          <div className="inline-tools">
            <h2>{liveTitle}</h2>
            {isS5 ? (
              <>
                <span className={"status-badge " + (forPage?.phase === "RUNNING" ? "badge-ready" : "badge-warn")}>
                  {runningRes} · {runningFps} FPS · ORB {runningOrbFeatures}
                </span>
                {forPage?.tf && <span className="status-badge badge-ready">TF world→camera 已连通</span>}
              </>
            ) : (
              <span className={"status-badge " + (forPage?.phase === "RUNNING" ? "badge-ready" : "badge-warn")}>
                {runningS6Mode === "stereo" ? "Stereo 纯双目" : "Stereo-IMU"}
              </span>
            )}
            {!showLiveBody && <span className="status-badge badge-warn">网页实时显示已关闭</span>}
          </div>
          <div className="inline-tools">
            <button type="button" className={"compact-btn " + (showLiveImage ? "toggle-on" : "")}
              aria-pressed={showLiveImage} onClick={() => setShowLiveImage((v) => !v)}>
              {showLiveImage ? "跟踪画面：开" : "跟踪画面：关"}
            </button>
            <button type="button" className={"compact-btn " + (showLiveTrajectory ? "toggle-on" : "")}
              aria-pressed={showLiveTrajectory} onClick={() => setShowLiveTrajectory((v) => !v)}>
              {showLiveTrajectory ? "实时轨迹：开" : "实时轨迹：关"}
            </button>
            {showLiveTrajectory && (
              <>
                <button type="button" className={"compact-btn " + (trajPlane === "xy" ? "toggle-on" : "")}
                  onClick={() => setTrajPlane("xy")}>
                  轨迹 X-Y
                </button>
                <button type="button" className={"compact-btn " + (trajPlane === "xz" ? "toggle-on" : "")}
                  onClick={() => setTrajPlane("xz")}>
                  轨迹 X-Z
                </button>
              </>
            )}
          </div>
        </div>
        {showLiveBody && (
          <div className="option-body">
            <div className={"vision-live-grid " + (showLiveImage !== showLiveTrajectory ? "single-col" : "")}>
              {showLiveImage && (
                <div className="vision-live-card">
                  <div className="vision-live-head">
                    <h3>{isS5 ? "实时特征跟踪画面（tracking_image）" : "实时特征跟踪画面（image_track / 左目）"}</h3>
                    <span className="form-hint">
                      {showPreviewImg
                        ? `预览帧 #${previewSeq}`
                        : forPage?.phase === "RUNNING" || forPage?.phase === "STARTING"
                          ? (backendPreviewEnabled ? "等待实时画面..." : "本轮已关闭车端画面采集")
                          : "待启动"}
                    </span>
                  </div>
                  <div className="vision-preview-box">
                    {showPreviewImg ? (
                      <img
                        src={previewSrc}
                        alt={previewAlt}
                        onError={() => setPreviewFailedSeq(previewSeq)}
                      />
                    ) : (
                      <div className="vision-preview-empty">
                        {forPage?.phase === "RUNNING" && !backendPreviewEnabled
                          ? `本轮启动时已关闭车端跟踪画面预览（节省算力与带宽）；停止后重新勾选「实时显示 ${isS5 ? "ORB-SLAM3" : "VINS-Fusion"} 跟踪画面」并启动即可恢复。`
                          : isS5
                            ? <>启动 ORB-SLAM3 后，此处实时显示节点发布的 <code>tracking_image</code> 特征点跟踪画面（约 5 Hz 网页预览，不依赖本机显示器）。</>
                            : <>启动 VINS-Fusion 后，此处优先显示 <code>/vins_estimator/image_track</code> 特征点光流跟踪画面（启动自检期间自动回退 ZED 左目实时画面，不依赖本机显示器）。</>}
                      </div>
                    )}
                  </div>
                </div>
              )}

              {showLiveTrajectory && (
                <div className="vision-live-card">
                  <div className="vision-live-head">
                    <h3>{isS5 ? "实时轨迹与相机位姿（slam_odometry）" : "实时轨迹与相机位姿（/vins_estimator/odometry）"}</h3>
                    <span className="form-hint">
                      {forPage?.phase === "RUNNING" && !backendTrajectoryEnabled
                        ? "本轮已关闭车端轨迹采集"
                        : `位姿 ${poseCount} 帧 · 轨迹 ${trajPoints.length} 点`}
                    </span>
                  </div>
                  {forPage?.phase === "RUNNING" && !backendTrajectoryEnabled ? (
                    <div className="vision-preview-box">
                      <div className="vision-preview-empty">
                        本轮启动时已关闭车端实时轨迹采样；停止后重新勾选「实时显示 {isS5 ? "ORB-SLAM3" : "VINS-Fusion"} 轨迹与位姿」并启动即可恢复实时轨迹绘制。
                      </div>
                    </div>
                  ) : (
                    <>
                      <TrajectoryCanvas
                        points={trajPoints}
                        pose={livePose}
                        plane={trajPlane}
                        ariaLabel={trajAriaLabel}
                        emptyHint={trajEmptyHint}
                      />
                      <div className="vision-pose-hud">
                        <div className="vision-pose-cell"><span>X</span><strong>{fmtCoord(livePose?.x)}</strong></div>
                        <div className="vision-pose-cell"><span>Y</span><strong>{fmtCoord(livePose?.y)}</strong></div>
                        <div className="vision-pose-cell"><span>Z</span><strong>{fmtCoord(livePose?.z)}</strong></div>
                        <div className="vision-pose-cell"><span>航向 Yaw</span><strong>{fmtDeg(livePose?.yaw_deg)}</strong></div>
                        <div className="vision-pose-cell"><span>累计路程</span><strong>{trajDist.toFixed(2)} m</strong></div>
                        <div className="vision-pose-cell">
                          <span>实机 SN</span>
                          <strong>{forPage?.detected_serial_number ?? (detectedSns[0] ? `${detectedSns[0]}` : "—")}</strong>
                        </div>
                      </div>
                    </>
                  )}
                </div>
              )}
            </div>
          </div>
        )}
      </section>

      <ResizableSplit
        id={`vision-${scenario}`}
        leftCollapsed={paramsCollapsed}
        rightCollapsed={statusCollapsed}
        left={
          <section className="panel hardware">
            <div className="section-heading">
              <h2>{scenario === "s5" ? "S5 模式、相机标定与轨迹保存" : "S6 双目 / 双目惯性模式、自检与回环"}</h2>
              <button type="button" className="compact-btn" onClick={() => setParamsCollapsed((v) => !v)}>
                {paramsCollapsed ? "展开参数" : "折叠参数"}
              </button>
            </div>
            <RuntimeParamStrip
              running={Boolean(forPage && active)}
              items={(() => {
                const rs = Boolean(forPage && active) ? forPage?.settings : undefined;
                if (scenario === "s5") {
                  const mVal = typeof rs?.mode === "string" ? rs.mode : s5Mode;
                  const yVal = typeof rs?.settings_yaml === "string" ? rs.settings_yaml : s5Yaml;
                  const ocVal = typeof rs?.use_official_calib === "boolean" ? rs.use_official_calib : useOfficialCalib;
                  const scVal = typeof rs?.use_scout === "boolean" ? rs.use_scout : (useScout || s5ScoutActive);
                  const mlVal = typeof rs?.max_linear === "number" ? rs.max_linear : maxLinear;
                  const maVal = typeof rs?.max_angular === "number" ? rs.max_angular : maxAngular;
                  const nfVal = typeof rs?.orb_n_features === "number" ? rs.orb_n_features : orbNFeatures;
                  return [
                    ["模式", mVal],
                    ["相机", `${runningRes} @ ${runningFps}fps`],
                    ["ORB 特征点", String(nfVal)],
                    ["标定", ocVal ? "SN30889677 官方" : yVal],
                    ["底盘", scVal ? `Scout (${mlVal}/${maVal})` : "关闭"],
                  ];
                }
                const smVal = typeof rs?.mode === "string" ? rs.mode : s6Mode;
                const cnVal = typeof rs?.camera_name === "string" ? rs.camera_name : cameraName;
                const snVal = typeof rs?.serial_number === "number" ? rs.serial_number : serialNumber;
                const lcVal = typeof rs?.loop_closure === "boolean" ? rs.loop_closure : loopClosure;
                const toVal = typeof rs?.startup_timeout === "number" ? rs.startup_timeout : startupTimeout;
                return [
                  ["模式", smVal === "stereo" ? "Stereo（纯双目）" : "Stereo-IMU"],
                  ["相机", cnVal],
                  ["SN", snVal === 0 ? "自动" : String(snVal)],
                  ["回环", lcVal ? "开启" : "关闭"],
                  ["自检超时", `${toVal}s`],
                ];
              })()}
            />
            {!paramsCollapsed && (
              <div className="option-body">
            {scenario === "s5" ? (
              <div className="settings">
                <label className="field">运行模式
                  <select value={s5Mode} disabled={!editable} onChange={(e) => onModeChange(e.target.value as S5Mode)}>
                    <option value="stereo_inertial">Stereo-Inertial（双目 + IMU）</option>
                    <option value="stereo">Stereo（纯双目）</option>
                  </select>
                </label>
                <label className="field">相机分辨率（ZED 2i）
                  <select value={cameraResolution} disabled={!editable}
                    onChange={(e) => onResolutionChange(e.target.value as S5Resolution)}>
                    {RESOLUTION_ORDER.map((resKey) => {
                      const preset = resolutionPresets[resKey] ?? DEFAULT_RESOLUTION_PRESETS[resKey];
                      return <option key={resKey} value={resKey}>{preset.label}</option>;
                    })}
                  </select>
                </label>
                <label className="field">采集帧率 FPS
                  <select value={cameraFps} disabled={!editable}
                    onChange={(e) => setCameraFps(Number(e.target.value) as S5Fps)}>
                    {activePreset.fps_options.map((fps) => (
                      <option key={fps} value={fps}>{fps} FPS</option>
                    ))}
                  </select>
                </label>
                <label className="field">ORB 特征点数量 (nFeatures)
                  <input
                    type="number"
                    min={500}
                    max={8000}
                    step={100}
                    value={orbNFeatures}
                    disabled={!editable}
                    onChange={(e) => setOrbNFeatures(Number(e.target.value))}
                  />
                  <div className="preset-row" style={{ marginTop: 4 }}>
                    {ORB_FEATURE_PRESETS.map((count) => (
                      <button
                        key={count}
                        type="button"
                        disabled={!editable}
                        className={"compact-btn " + (orbNFeatures === count ? "toggle-on" : "")}
                        onClick={() => setOrbNFeatures(count)}
                      >
                        {count}
                      </button>
                    ))}
                  </div>
                  <span className="form-hint">
                    范围 500–8000；弱纹理可调至 3500–5000，低负载可调至 1500–2000（写入本轮 ORBextractor.nFeatures）
                  </span>
                </label>
                <label className="field">期望相机序列号 SN（可选）
                  <input type="number" min={0} placeholder="留空 = 自动检测（共用标定）" value={s5ExpectedSn}
                    disabled={!editable} onChange={(e) => setS5ExpectedSn(e.target.value)} />
                  <span className="form-hint">
                    {detectedSns.length > 0
                      ? `自动检测到 ZED 2i：SN ${detectedSns.join(" / ")}（留空不限序列号，共用标定文件）`
                      : "留空即自动打开已连接的 ZED 2i，仅需严格校对特定相机时再填写"}
                  </span>
                </label>
                <label className="field wide">标定模板 YAML（orb_slam3_ros/config 白名单）
                  <select value={s5Yaml} disabled={!editable} onChange={(e) => onYamlChange(e.target.value)}>
                    {yamlOptions.length === 0 && <option value={s5Yaml}>{s5Yaml}</option>}
                    {yamlOptions.map((item) => (
                      <option key={item} value={item}>{item}</option>
                    ))}
                  </select>
                </label>
                <label className="check-field wide">
                  <input type="checkbox" checked={useOfficialCalib} disabled={!editable}
                    onChange={(e) => setUseOfficialCalib(e.target.checked)} />
                  按 SN30889677.conf 官方标定自动匹配所选分辨率内参（每次运行生成独立配置，不修改源码 YAML）
                </label>
                <div className="calib-preview wide">
                  {useOfficialCalib
                    ? `SN30889677.conf [${activePreset.conf_section}] · ${activePreset.width}×${activePreset.height} @ ${cameraFps}fps · fx=${activePreset.fx}, fy=${activePreset.fy}, cx=${activePreset.cx}, cy=${activePreset.cy}, bf=${activePreset.bf} (baseline=${(activePreset.baseline_m * 1000).toFixed(3)}mm)`
                    : `使用模板原内参（仅同步分辨率 ${activePreset.width}×${activePreset.height} 与 ${cameraFps}fps）`}
                </div>
                <label className="field">轨迹归档目录（默认 data/trajectories/orbslam3）
                  <input placeholder="data/trajectories/orbslam3" value={outputDir}
                    disabled={!editable} onChange={(e) => setOutputDir(e.target.value)} />
                </label>
                <label className="field">实验名
                  <input placeholder="可选，自动附加运行编号" maxLength={48} value={expName}
                    disabled={!editable} onChange={(e) => setExpName(e.target.value)} />
                </label>
                <label className="check-field wide">
                  <input type="checkbox" checked={enableRecordTopics} disabled={!editable || s5Mode !== "stereo_inertial"}
                    onChange={(e) => setEnableRecordTopics(e.target.checked)} />
                  发布 /camera/left/image_rect、/camera/right/image_rect 与 /camera/imu 供监控与 Rosbag 录制
                </label>
                <label className="check-field wide">
                  <input type="checkbox"
                    checked={active && Boolean(forPage) ? backendPreviewEnabled : showLiveImage}
                    disabled={!editable}
                    onChange={(e) => setShowLiveImage(e.target.checked)} />
                  实时显示 ORB-SLAM3 跟踪画面（开启车端 tracking_image 网页预览；关闭可节省算力与带宽）
                </label>
                <label className="check-field wide">
                  <input type="checkbox"
                    checked={active && Boolean(forPage) ? backendTrajectoryEnabled : showLiveTrajectory}
                    disabled={!editable}
                    onChange={(e) => setShowLiveTrajectory(e.target.checked)} />
                  实时显示 ORB-SLAM3 轨迹与位姿（开启车端 slam_odometry 实时轨迹绘制）
                </label>
                <label className="check-field wide">
                  <input type="checkbox" checked={enablePangolin} disabled={!editable}
                    onChange={(e) => setEnablePangolin(e.target.checked)} />
                  启用 ORB-SLAM3 内置 Pangolin 窗口（需车端桌面 DISPLAY）
                </label>
                <label className="check-field wide">
                  <input type="checkbox" checked={useScout} disabled={!editable}
                    onChange={(e) => {
                      setUseScout(e.target.checked);
                      if (!e.target.checked) {
                        setConfirmDrive(false);
                        setEnableMotion(false);
                      }
                    }} />
                  同步启用 Scout Mini 底盘控制（can0，经车端 250 ms 看门狗零速保护出口）
                </label>
                {useScout && (
                  <>
                    <p className="muted wide">
                      {!localOperator
                        ? (remoteMotionAllowed
                          ? "车端已开启远程底盘全流程控制（--allow-remote-chassis-motion），可在 S5 直接远程启动并遥控底盘（急停复位仍限车端本机）。"
                          : "当前为局域网远程连接：需车端 https://127.0.0.1:8443 本机启动，或车端加 --allow-remote-chassis-motion 开启远程底盘控制。")
                        : effectiveDriveWindow
                          ? "车端已开启底盘静态窗口授权。"
                          : "未开启 CONSOLE_SCOUT_STATIC_WINDOW=1，无法启动真实 Scout 底盘（可取消勾选仅跑视觉 SLAM）。"}
                    </p>
                    <label className="check-field wide">
                      <input type="checkbox" checked={confirmDrive} disabled={!editable || !effectiveDriveWindow}
                        onChange={(e) => {
                          setConfirmDrive(e.target.checked);
                          if (!e.target.checked) setEnableMotion(false);
                        }} />
                      确认启动真实 Scout 驱动（can0）
                    </label>
                    <label className="check-field wide">
                      <input type="checkbox" checked={enableMotion}
                        disabled={!editable || !confirmDrive || !effectiveMotionWindow}
                        onChange={(e) => setEnableMotion(e.target.checked)} />
                      解锁底盘人工移动（运行 ORB-SLAM3 时可在下方底盘面板或受信手机遥控底盘）
                    </label>
                    <label className="field">最大线速度上限 (m/s)
                      <input type="number" step={0.05} min={0.05} max={0.5} value={maxLinear}
                        disabled={!editable} onChange={(e) => setMaxLinear(Math.min(0.5, Math.max(0.05, Number(e.target.value) || 0.35)))} />
                    </label>
                    <label className="field">最大角速度上限 (rad/s)
                      <input type="number" step={0.05} min={0.1} max={1.0} value={maxAngular}
                        disabled={!editable} onChange={(e) => setMaxAngular(Math.min(1.0, Math.max(0.1, Number(e.target.value) || 0.8)))} />
                    </label>
                  </>
                )}
                <p className="muted wide">
                  注：ORB-SLAM3 节点通过 ZED SDK 直接打开当前连接的相机，启动前自动隔离源码目录残留轨迹并将输出重定向至会话目录。
                </p>
              </div>
            ) : (
              <div className="settings">
                <label className="field">运行模式
                  <select value={s6Mode} disabled={!editable} onChange={(e) => setS6Mode(e.target.value as S6Mode)}>
                    <option value="stereo_imu">Stereo-IMU（双目 + IMU 融合）</option>
                    <option value="stereo">Stereo（纯双目视觉里程计）</option>
                  </select>
                </label>
                <label className="field">相机序列号 serial_number（0 = 自动检测）
                  <input type="number" min={0} value={serialNumber}
                    disabled={!editable} onChange={(e) => setSerialNumber(Math.max(0, Number(e.target.value) || 0))} />
                  <span className="form-hint">
                    {serialNumber === 0
                      ? (detectedSns.length > 0
                        ? `自动检测：当前连接 SN ${detectedSns.join(" / ")}（更换 ZED 2i 无需修改）`
                        : "0 = 自动打开当前连接的 ZED 2i，多相机时再填具体序列号")
                      : `已手动指定 SN ${serialNumber}；填 0 可恢复自动检测`}
                  </span>
                </label>
                <label className="field">相机命名空间 camera_name
                  <input value={cameraName} disabled={!editable} onChange={(e) => setCameraName(e.target.value)} />
                </label>
                <label className="field">{s6Mode === "stereo" ? "双目流自检超时 (s)" : "传感器静止自检超时 (s)"}
                  <input type="number" min={10} max={120} value={startupTimeout}
                    disabled={!editable} onChange={(e) => setStartupTimeout(Number(e.target.value))} />
                </label>
                <label className="field">轨迹归档目录（默认 data/trajectories/vins）
                  <input placeholder="data/trajectories/vins" value={outputDir}
                    disabled={!editable} onChange={(e) => setOutputDir(e.target.value)} />
                </label>
                <label className="field">实验名
                  <input placeholder="可选，自动附加运行编号" maxLength={48} value={expName}
                    disabled={!editable} onChange={(e) => setExpName(e.target.value)} />
                </label>
                <label className="check-field wide">
                  <input type="checkbox" checked={loopClosure} disabled={!editable}
                    onChange={(e) => setLoopClosure(e.target.checked)} />
                  开启回环检测（loop_fusion_node，同步产出 vio_loop.csv）
                </label>
                <label className="check-field wide">
                  <input type="checkbox"
                    checked={active && Boolean(forPage) ? backendPreviewEnabled : showLiveImage}
                    disabled={!editable}
                    onChange={(e) => setShowLiveImage(e.target.checked)} />
                  实时显示 VINS-Fusion 跟踪画面（优先 /vins_estimator/image_track，启动期回退左目实时画面）
                </label>
                <label className="check-field wide">
                  <input type="checkbox"
                    checked={active && Boolean(forPage) ? backendTrajectoryEnabled : showLiveTrajectory}
                    disabled={!editable}
                    onChange={(e) => setShowLiveTrajectory(e.target.checked)} />
                  实时显示 VINS-Fusion 轨迹与位姿（开启 /vins_estimator/odometry 实时轨迹绘制）
                </label>
                <p className="muted wide">
                  {s6Mode === "stereo"
                    ? "启动要求：Stereo 纯双目模式不使用 IMU（imu=0），跳过静止重力等待，对准 1–5m 有纹理场景完成同步双目与正深度视差校验后即启动 VINS-Fusion。"
                    : "启动要求：Stereo-IMU 模式下启动后请保持 ZED 2i 静止 ≥ 3 秒并对准 1–5m 有纹理场景，待双目光流与 IMU 重力自检通过后再平缓移动。"}
                </p>
              </div>
            )}
              </div>
            )}
          </section>
        }
        right={
          <section className="panel stream">
            <div className="section-heading">
              <h2>视觉 / IMU 话题与坐标系状态</h2>
              <button type="button" className="compact-btn" onClick={() => setStatusCollapsed((v) => !v)}>
                {statusCollapsed ? "展开状态" : "折叠状态"}
              </button>
            </div>
            {!statusCollapsed && (
              <>
                <table>
            <thead><tr><th>话题 / 检查项</th><th>频率 / 详情</th><th>状态</th></tr></thead>
            <tbody>
              {Object.entries(forPage?.topics ?? {}).map(([topic, metric]) => (
                <tr key={topic}>
                  <th scope="row"><code>{topic}</code></th>
                  <td>{metric.hz == null ? "—" : `${metric.hz.toFixed(1)} Hz`}</td>
                  <td>
                    <span className="health">
                      <i className={metric.ready ? "green" : ""} />{metric.ready ? "就绪" : "待就绪"}
                    </span>
                  </td>
                </tr>
              ))}
              {scenario === "s5" && (
                <tr>
                  <th scope="row">TF <code>world → camera</code></th>
                  <td>视觉位姿变换</td>
                  <td><span className="health"><i className={forPage?.tf ? "green" : ""} />{forPage?.tf ? "连通" : "待初始化"}</span></td>
                </tr>
              )}
              {scenario === "s5" && (useScout || s5ScoutActive) && (
                <tr>
                  <th scope="row">Scout CAN 反馈</th>
                  <td>{forPage?.can_protocol?.toUpperCase() ?? "—"}</td>
                  <td>
                    {forPage?.safety?.estopped
                      ? "急停锁存"
                      : forPage?.safety?.ready
                        ? (forPage.safety.motion_allowed ? "人工遥控已解锁（250 ms 看门狗）" : "零速出口就绪")
                        : "待启动"}
                  </td>
                </tr>
              )}
              <tr>
                <th scope="row">实机识别相机 SN</th>
                <td colSpan={2}>
                  {forPage?.detected_serial_number ?? (detectedSns.length > 0 ? `${detectedSns.join(" / ")}（USB 已检测）` : "待打开相机")}
                </td>
              </tr>
            </tbody>
          </table>
          {scenario === "s5" && (useScout || s5ScoutActive) && (
            <div className="option-body" style={{ borderTop: "1px solid var(--border)" }}>
              <div className="actions" style={{ marginBottom: 0 }}>
                <button type="button" className="danger"
                  disabled={!forPage?.safety?.ready || Boolean(pending)}
                  onClick={() => void act("estop")}>
                  软件急停
                </button>
                <button type="button"
                  disabled={!forPage?.safety?.estopped || forPage?.phase !== "RUNNING" || Boolean(pending)}
                  onClick={() => void act("reset")}>
                  复位急停
                </button>
              </div>
            </div>
          )}
              </>
            )}
          </section>
        }
      />

      {scenario === "s5" && (
        <ChassisControl
          endpoint="vision/teleop"
          runId={forPage?.run_id ?? null}
          phase={forPage?.phase ?? null}
          scenarioLabel="S5 · ORB-SLAM3 + Scout 底盘"
          safety={forPage?.safety ?? null}
          hasChassis={Boolean(forPage && s5ScoutActive)}
          driveWindow={effectiveDriveWindow}
          motionWindow={effectiveMotionWindow}
          motionWindowArmed={motionWindowArmed}
          localOperator={localOperator}
          remoteMotionAllowed={remoteMotionAllowed}
          expired={expired}
          onEstop={() => void act("estop")}
        />
      )}

      <RecentArchives records={archives} />
      {renderLogs(forPage?.logs ?? [])}
      {forPage?.run_id && <p className="run-id">运行编号 <code>{forPage.run_id}</code> · 日志目录 <code>{forPage.log_directory}</code></p>}
    </main>
  );
}
