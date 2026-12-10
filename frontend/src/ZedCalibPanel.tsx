import { useEffect, useState } from "react";
import { RuntimeParamStrip } from "./ResizablePanels";
import { api, ApiError, LogLine } from "./session";

type CalibPhase = "IDLE" | "CAPTURING" | "CALIBRATING" | "DONE" | "ERROR";
type CalibResolution = "VGA" | "HD720" | "HD1080" | "HD2K";
type CalibFps = 15 | 30 | 60 | 100;

interface BoardPreset {
  id: string;
  label: string;
  board_cols: number;
  board_rows: number;
  square_mm: number;
}

interface ResolutionPreset {
  label: string;
  width: number;
  height: number;
  fps_options: CalibFps[];
  default_fps: CalibFps;
}

interface CameraMatrix {
  fx: number;
  fy: number;
  cx: number;
  cy: number;
  dist: number[];
}

interface CalibResult {
  run_id?: string;
  name?: string;
  calib_name?: string | null;
  created_at?: string;
  serial_number?: number | null;
  camera_resolution?: string;
  camera_fps?: number;
  image_width: number;
  image_height: number;
  board_cols: number;
  board_rows: number;
  square_mm: number;
  num_images: number;
  rms_left: number;
  rms_right: number;
  rms_stereo: number;
  quality: "good" | "warn" | "bad";
  baseline_mm: number;
  left: CameraMatrix;
  right: CameraMatrix;
  rectified: {
    fx: number;
    fy: number;
    cx: number;
    cy: number;
    bf: number;
  };
  calib_yaml_path: string;
  slam_yaml_path: string;
}

interface CalibInfo {
  detected_serial_numbers: number[];
  zed_sdk_ready: boolean;
  capture_ready: boolean;
  calibrate_ready: boolean;
  resolution_presets?: Record<CalibResolution, ResolutionPreset>;
  board_presets?: BoardPreset[];
  recent?: CalibResult[];
}

interface CalibSessionState {
  scenario: "calib";
  phase: CalibPhase;
  run_id: string | null;
  run_dir: string;
  settings: {
    board_cols: number;
    board_rows: number;
    square_mm: number;
    camera_resolution: CalibResolution;
    camera_fps: CalibFps;
    serial_number: number;
    auto_interval: number;
    calib_name: string | null;
  };
  detected_serial_number: number | null;
  width: number | null;
  height: number | null;
  fps: number | null;
  found_left: boolean;
  found_right: boolean;
  saved_pairs: number;
  preview_seq: number;
  has_preview: boolean;
  auto_interval: number;
  last_event: { event?: string; saved?: number; message?: string } | null;
  result: CalibResult | null;
  error: string | null;
  logs: LogLine[];
}

const DEFAULT_BOARD_PRESETS: BoardPreset[] = [
  { id: "11x8_15", label: "11×8 · 15mm（默认）", board_cols: 11, board_rows: 8, square_mm: 15 },
  { id: "9x6_25", label: "9×6 · 25mm", board_cols: 9, board_rows: 6, square_mm: 25 },
  { id: "8x6_20", label: "8×6 · 20mm", board_cols: 8, board_rows: 6, square_mm: 20 },
  { id: "7x5_30", label: "7×5 · 30mm", board_cols: 7, board_rows: 5, square_mm: 30 },
];

const DEFAULT_RESOLUTIONS: Record<CalibResolution, ResolutionPreset> = {
  VGA: { label: "VGA (672×376)", width: 672, height: 376, fps_options: [15, 30, 60, 100], default_fps: 30 },
  HD720: { label: "HD720 (1280×720)", width: 1280, height: 720, fps_options: [15, 30, 60], default_fps: 30 },
  HD1080: { label: "HD1080 (1920×1080)", width: 1920, height: 1080, fps_options: [15, 30], default_fps: 30 },
  HD2K: { label: "HD2K (2208×1242)", width: 2208, height: 1242, fps_options: [15], default_fps: 15 },
};

const RESOLUTION_KEYS: CalibResolution[] = ["VGA", "HD720", "HD1080", "HD2K"];

const PHASE_TEXT: Record<CalibPhase, string> = {
  IDLE: "待命",
  CAPTURING: "采集中",
  CALIBRATING: "标定计算中",
  DONE: "标定完成",
  ERROR: "异常",
};

function qualityMeta(q: CalibResult["quality"]) {
  if (q === "good") return { cls: "badge-ready", text: "RMS < 0.5 px · 标定精度优秀" };
  if (q === "warn") return { cls: "badge-warn", text: "0.5–1.0 px · 标定可用（可补采提升）" };
  return { cls: "badge-unsupported", text: "> 1.0 px · 误差偏大，建议重新采集" };
}

function fmtDist(dist: number[]): string {
  return dist.slice(0, 5).map((v) => v.toFixed(5)).join(", ");
}

export function ZedCalibPanel({ expired }: { expired: () => void }) {
  const [info, setInfo] = useState<CalibInfo | null>(null);
  const [session, setSession] = useState<CalibSessionState | null>(null);
  const [collapsed, setCollapsed] = useState(false);

  // Editable chessboard & camera parameters
  const [boardCols, setBoardCols] = useState(11);
  const [boardRows, setBoardRows] = useState(8);
  const [squareMm, setSquareMm] = useState(15);
  const [resolution, setResolution] = useState<CalibResolution>("HD720");
  const [fps, setFps] = useState<CalibFps>(30);
  const [serialNumber, setSerialNumber] = useState(0);
  const [autoInterval, setAutoInterval] = useState(0);
  const [calibName, setCalibName] = useState("");

  const [pending, setPending] = useState("");
  const [notice, setNotice] = useState<{ ok: boolean; detail: string } | null>(null);
  const [previewFailedSeq, setPreviewFailedSeq] = useState(0);
  const [selectedArchive, setSelectedArchive] = useState<CalibResult | null>(null);

  async function refreshInfo() {
    try {
      const res = await api<CalibInfo>("calibration/info");
      setInfo(res);
    } catch (err) {
      if (err instanceof ApiError && err.status === 401) expired();
    }
  }

  useEffect(() => {
    let live = true;
    let timer: number;
    void refreshInfo();
    async function poll() {
      let delay = 1600;
      try {
        const snap = await api<CalibSessionState>("calibration/session");
        if (live) {
          setSession(snap);
          if (snap.phase === "CAPTURING" || snap.phase === "CALIBRATING") {
            delay = 380;
          }
        }
      } catch (err) {
        if (live && err instanceof ApiError && err.status === 401) expired();
      }
      if (live) timer = window.setTimeout(poll, delay);
    }
    void poll();
    return () => {
      live = false;
      window.clearTimeout(timer);
    };
  }, [expired]);

  useEffect(() => {
    if (session?.phase === "DONE") {
      void refreshInfo();
      if (session.result) setSelectedArchive(null);
    }
  }, [session?.phase, session?.result?.calib_yaml_path]);

  const detectedSns = info?.detected_serial_numbers ?? [];
  const boardPresets = info?.board_presets ?? DEFAULT_BOARD_PRESETS;
  const resPresets = info?.resolution_presets ?? DEFAULT_RESOLUTIONS;
  const activeResPreset = resPresets[resolution] ?? DEFAULT_RESOLUTIONS.HD720;

  const isRunning = session?.phase === "CAPTURING" || session?.phase === "CALIBRATING";
  const isCapturing = session?.phase === "CAPTURING";
  const isCalibrating = session?.phase === "CALIBRATING";
  const editable = !isRunning && !pending;
  const toolsReady = Boolean(info?.capture_ready && info?.calibrate_ready && info?.zed_sdk_ready);
  const canStart = editable && toolsReady && detectedSns.length > 0;

  const previewSeq = session?.preview_seq ?? 0;
  const showPreview = Boolean(
    isCapturing && session?.has_preview && previewSeq > 0 && previewFailedSeq !== previewSeq,
  );
  const previewSrc = showPreview
    ? `/api/v1/calibration/preview?run=${encodeURIComponent(session?.run_id ?? "")}&seq=${previewSeq}`
    : "";

  const displayResult = selectedArchive ?? session?.result ?? null;

  function applyBoardPreset(preset: BoardPreset) {
    setBoardCols(preset.board_cols);
    setBoardRows(preset.board_rows);
    setSquareMm(preset.square_mm);
  }

  function onResolutionChange(nextRes: CalibResolution) {
    setResolution(nextRes);
    const preset = resPresets[nextRes];
    if (preset && !preset.fps_options.includes(fps)) {
      setFps(preset.default_fps);
    }
  }

  async function runAction(kind: "start" | "capture" | "delete_last" | "toggle_auto" | "compute" | "stop") {
    if (pending) return;
    setPending(kind);
    setNotice(null);
    try {
      if (kind === "start") {
        setPreviewFailedSeq(0);
        setSelectedArchive(null);
        const snap = await api<CalibSessionState>("calibration/start", "POST", {
          board_cols: Math.min(30, Math.max(4, Math.round(boardCols) || 11)),
          board_rows: Math.min(25, Math.max(3, Math.round(boardRows) || 8)),
          square_mm: Math.min(200, Math.max(3, Number(squareMm) || 15)),
          camera_resolution: resolution,
          camera_fps: fps,
          serial_number: serialNumber,
          auto_interval: autoInterval === 0 ? 0 : Math.min(15, Math.max(0.5, Number(autoInterval) || 2.0)),
          calib_name: calibName.trim() || null,
        });
        setSession(snap);
      } else if (kind === "capture" || kind === "delete_last") {
        const snap = await api<CalibSessionState>("calibration/action", "POST", { action: kind });
        setSession(snap);
      } else if (kind === "toggle_auto") {
        const nextAuto = (session?.auto_interval ?? 0) > 0 ? 0 : (autoInterval >= 0.5 ? autoInterval : 2.0);
        const snap = await api<CalibSessionState>("calibration/action", "POST", {
          action: "set_auto",
          auto_interval: nextAuto,
        });
        setSession(snap);
      } else if (kind === "compute") {
        const snap = await api<CalibSessionState>("calibration/compute", "POST");
        setSession(snap);
        setNotice({ ok: true, detail: "已停止采集，正在执行双目内参与外参标定计算..." });
      } else if (kind === "stop") {
        const snap = await api<CalibSessionState>("calibration/stop", "POST");
        setSession(snap);
        setNotice({ ok: true, detail: "已停止 ZED 2i 标定会话" });
      }
    } catch (err) {
      if (err instanceof ApiError && err.status === 401) expired();
      else setNotice({ ok: false, detail: err instanceof Error ? err.message : "标定操作失败" });
    } finally {
      setPending("");
    }
  }

  const liveCols = isRunning ? (session?.settings.board_cols ?? boardCols) : boardCols;
  const liveRows = isRunning ? (session?.settings.board_rows ?? boardRows) : boardRows;
  const liveSquare = isRunning ? (session?.settings.square_mm ?? squareMm) : squareMm;
  const liveRes = isRunning ? (session?.settings.camera_resolution ?? resolution) : resolution;
  const liveFps = isRunning ? (session?.settings.camera_fps ?? fps) : fps;

  return (
    <section className="panel calib-panel" aria-label="ZED 2i 相机内参标定">
      <div className="section-heading">
        <div className="inline-tools">
          <h2>ZED 2i 相机内参标定（双目棋盘格）</h2>
          <span className={"status-badge " + (detectedSns.length > 0 ? "badge-ready" : "badge-warn")}>
            {detectedSns.length > 0
              ? `已识别 ZED 2i: SN ${detectedSns.join(" / ")}`
              : "未检测到 ZED 2i（USB VID 2b03）"}
          </span>
          <span className={"status-badge " + (
            session?.phase === "CAPTURING" || session?.phase === "DONE"
              ? "badge-ready"
              : session?.phase === "ERROR"
                ? "badge-unsupported"
                : "badge-warn"
          )}>
            {session ? PHASE_TEXT[session.phase] : "待命"}
            {isCapturing ? ` · ${session.saved_pairs} 对` : ""}
          </span>
        </div>
        <div className="inline-tools">
          <button type="button" className="compact-btn" disabled={isRunning} onClick={() => void refreshInfo()}>
            刷新设备
          </button>
          <button type="button" className="compact-btn" onClick={() => setCollapsed((v) => !v)}>
            {collapsed ? "展开标定" : "折叠标定"}
          </button>
        </div>
      </div>

      <RuntimeParamStrip
        running={isRunning}
        items={[
          ["识别相机", detectedSns.length > 0 ? `ZED 2i (SN ${detectedSns.join("/")})` : "未连接"],
          ["棋盘格内角点", `${liveCols} × ${liveRows}`],
          ["单格边长", `${liveSquare} mm`],
          ["分辨率", `${liveRes} @ ${liveFps}fps`],
          ["工具链", "orb_slam3_ros/calibrate"],
        ]}
      />

      {!collapsed && (
        <div className="option-body">
          {notice && <p role="status" className={"notice " + (notice.ok ? "good" : "bad")}>{notice.detail}</p>}
          {session?.error && <p role="alert" className="notice bad">{session.error}</p>}
          {info && (!info.capture_ready || !info.calibrate_ready) && (
            <p role="alert" className="notice bad">
              标定工具未就绪（capture={String(info.capture_ready)}, calibrate={String(info.calibrate_ready)}），请在 src/orb_slam3_ros/calibrate/build 编译。
            </p>
          )}

          <div className="calib-grid">
            <div className="calib-config-box">
              <div className="preset-bar">
                <span className="form-hint">常用标定板快速预设：</span>
                <div className="preset-row">
                  {boardPresets.map((preset) => {
                    const activePreset =
                      boardCols === preset.board_cols
                      && boardRows === preset.board_rows
                      && Math.abs(squareMm - preset.square_mm) < 0.01;
                    return (
                      <button
                        key={preset.id}
                        type="button"
                        disabled={!editable}
                        className={"compact-btn " + (activePreset ? "toggle-on" : "")}
                        onClick={() => applyBoardPreset(preset)}
                      >
                        {preset.label}
                      </button>
                    );
                  })}
                </div>
              </div>

              <div className="settings">
                <label className="field">内角点列数 (cols)
                  <input
                    type="number"
                    min={4}
                    max={30}
                    step={1}
                    value={boardCols}
                    disabled={!editable}
                    onChange={(e) => setBoardCols(Number(e.target.value))}
                  />
                  <span className="form-hint">横向内角点数（非方格数，如 12×9 格填 11）</span>
                </label>
                <label className="field">内角点行数 (rows)
                  <input
                    type="number"
                    min={3}
                    max={25}
                    step={1}
                    value={boardRows}
                    disabled={!editable}
                    onChange={(e) => setBoardRows(Number(e.target.value))}
                  />
                  <span className="form-hint">纵向内角点数（如 12×9 格填 8）</span>
                </label>
                <label className="field">单格边长 (mm)
                  <input
                    type="number"
                    min={3}
                    max={200}
                    step={0.5}
                    value={squareMm}
                    disabled={!editable}
                    onChange={(e) => setSquareMm(Number(e.target.value))}
                  />
                  <span className="form-hint">请用游标卡尺或直尺核实打印实际方格尺寸</span>
                </label>
                <label className="field">标定分辨率（ZED 2i）
                  <select
                    value={resolution}
                    disabled={!editable}
                    onChange={(e) => onResolutionChange(e.target.value as CalibResolution)}
                  >
                    {RESOLUTION_KEYS.map((key) => (
                      <option key={key} value={key}>{(resPresets[key] ?? DEFAULT_RESOLUTIONS[key]).label}</option>
                    ))}
                  </select>
                </label>
                <label className="field">采集帧率 FPS
                  <select
                    value={fps}
                    disabled={!editable}
                    onChange={(e) => setFps(Number(e.target.value) as CalibFps)}
                  >
                    {activeResPreset.fps_options.map((item) => (
                      <option key={item} value={item}>{item} FPS</option>
                    ))}
                  </select>
                </label>
                <label className="field">自动采集间隔 (s)
                  <input
                    type="number"
                    min={0}
                    max={15}
                    step={0.5}
                    value={autoInterval}
                    disabled={!editable}
                    onChange={(e) => setAutoInterval(Math.max(0, Number(e.target.value) || 0))}
                  />
                  <span className="form-hint">0 = 手动点拍摄；建议 1.5–2.5s 自动连拍</span>
                </label>
                <label className="field">目标 ZED 2i 序列号
                  <select
                    value={serialNumber}
                    disabled={!editable}
                    onChange={(e) => setSerialNumber(Number(e.target.value))}
                  >
                    <option value={0}>
                      自动打开已识别 ZED 2i{detectedSns.length > 0 ? `（SN ${detectedSns[0]}）` : ""}
                    </option>
                    {detectedSns.map((sn) => (
                      <option key={sn} value={sn}>SN {sn}</option>
                    ))}
                  </select>
                </label>
                <label className="field">标定名称（可选）
                  <input
                    type="text"
                    maxLength={48}
                    placeholder="如 zed2i_lab_hd720"
                    value={calibName}
                    disabled={!editable}
                    onChange={(e) => setCalibName(e.target.value)}
                  />
                </label>
              </div>

              <div className="actions" style={{ marginTop: 12, marginBottom: 8 }}>
                <button
                  type="button"
                  className="primary"
                  disabled={!canStart}
                  onClick={() => void runAction("start")}
                >
                  {pending === "start" ? "正在打开 ZED 2i..." : "启动 ZED 2i 标定采集"}
                </button>
                <button
                  type="button"
                  className={isCapturing ? "primary" : ""}
                  disabled={!isCapturing || Boolean(pending)}
                  onClick={() => void runAction("capture")}
                >
                  拍摄当前帧
                </button>
                <button
                  type="button"
                  disabled={!isCapturing || (session?.saved_pairs ?? 0) < 1 || Boolean(pending)}
                  onClick={() => void runAction("delete_last")}
                >
                  撤销上一帧
                </button>
                <button
                  type="button"
                  className={(session?.auto_interval ?? 0) > 0 && isCapturing ? "toggle-on" : ""}
                  disabled={!isCapturing || Boolean(pending)}
                  onClick={() => void runAction("toggle_auto")}
                >
                  {(session?.auto_interval ?? 0) > 0 ? `自动采集：开 (${session?.auto_interval}s)` : "自动采集：关"}
                </button>
                <button
                  type="button"
                  className="primary"
                  disabled={!isCapturing || (session?.saved_pairs ?? 0) < 6 || Boolean(pending)}
                  onClick={() => void runAction("compute")}
                >
                  {isCalibrating ? "正在标定计算..." : `开始计算内参 (${session?.saved_pairs ?? 0}/6+)`}
                </button>
                <button
                  type="button"
                  className="danger"
                  disabled={!isRunning || Boolean(pending)}
                  onClick={() => void runAction("stop")}
                >
                  停止标定
                </button>
              </div>

              <p className="muted" style={{ margin: 0 }}>
                基于 <code>src/orb_slam3_ros/calibrate</code> 采集 ZED 2i RAW 未畸变校正双目图像（左/右同时检测到全部内角点才可保存）。建议覆盖近/中/远距离及画面四角与倾斜姿态共 15–30 对图像，标定完成后自动保存 <code>stereo_calib.yaml</code> 与 <code>orb_slam3_ready.yaml</code> 到 <code>data/calibration/zed2i/</code>。
              </p>
            </div>

            <div className="vision-live-card">
              <div className="vision-live-head">
                <h3>实时双目 RAW 画面与角点检测</h3>
                <div className="inline-tools">
                  <span className={"status-badge " + (session?.found_left ? "badge-ready" : "badge-warn")}>
                    左目角点 {session?.found_left ? "已检测" : "未检测"}
                  </span>
                  <span className={"status-badge " + (session?.found_right ? "badge-ready" : "badge-warn")}>
                    右目角点 {session?.found_right ? "已检测" : "未检测"}
                  </span>
                  <span className="form-hint">
                    已采集 {session?.saved_pairs ?? 0} 对（至少 6 对，推荐 15–30 对）
                  </span>
                </div>
              </div>

              <div className="vision-preview-box">
                {showPreview ? (
                  <img
                    src={previewSrc}
                    alt="ZED 2i 标定实时双目画面"
                    onError={() => setPreviewFailedSeq(previewSeq)}
                  />
                ) : (
                  <div className="vision-preview-empty">
                    {isCalibrating
                      ? "正在执行 OpenCV 单目标定与双目立体标定（stereoCalibrate + stereoRectify），请稍候..."
                      : isCapturing
                        ? "正在初始化 ZED 2i RAW 双目图像流..."
                        : detectedSns.length > 0
                          ? `已识别 ZED 2i（SN ${detectedSns.join(" / ")}）。确认棋盘格内角点（当前 ${boardCols}×${boardRows}，单格 ${squareMm} mm）后点击「启动 ZED 2i 标定采集」。`
                          : "当前未检测到 ZED 2i（USB VID 2b03），请接入相机后点击右上角「刷新设备」。"}
                  </div>
                )}
              </div>

              {session?.last_event?.message && (
                <div className="calib-preview">
                  最近采集反馈：{session.last_event.message}
                  {typeof session.last_event.saved === "number" ? `（当前已保存 ${session.last_event.saved} 对）` : ""}
                </div>
              )}

              {displayResult && (
                <div className="calib-result-card">
                  <div className="vision-live-head" style={{ marginBottom: 8 }}>
                    <h3>
                      标定结果汇总
                      {selectedArchive ? `（历史归档 ${selectedArchive.run_id ?? ""}）` : "（本轮最新）"}
                    </h3>
                    <span className={"status-badge " + qualityMeta(displayResult.quality).cls}>
                      {qualityMeta(displayResult.quality).text}
                    </span>
                  </div>
                  <div className="calib-metrics-grid">
                    <div className="vision-pose-cell">
                      <span>重投影误差 RMS（左 / 右 / 双目）</span>
                      <strong>
                        {displayResult.rms_left.toFixed(4)} / {displayResult.rms_right.toFixed(4)} / {displayResult.rms_stereo.toFixed(4)} px
                      </strong>
                    </div>
                    <div className="vision-pose-cell">
                      <span>双目基线 Baseline / 有效对数</span>
                      <strong>
                        {displayResult.baseline_mm.toFixed(3)} mm · {displayResult.num_images} 对
                      </strong>
                    </div>
                    <div className="vision-pose-cell">
                      <span>标定分辨率与棋盘格</span>
                      <strong>
                        {displayResult.image_width}×{displayResult.image_height} · {displayResult.board_cols}×{displayResult.board_rows} ({displayResult.square_mm}mm)
                      </strong>
                    </div>
                    <div className="vision-pose-cell">
                      <span>左目内参 fx / fy / cx / cy</span>
                      <strong>
                        {displayResult.left.fx} / {displayResult.left.fy} / {displayResult.left.cx} / {displayResult.left.cy}
                      </strong>
                    </div>
                    <div className="vision-pose-cell">
                      <span>右目内参 fx / fy / cx / cy</span>
                      <strong>
                        {displayResult.right.fx} / {displayResult.right.fy} / {displayResult.right.cx} / {displayResult.right.cy}
                      </strong>
                    </div>
                    <div className="vision-pose-cell">
                      <span>极线校正 Rectified fx / fy / bf</span>
                      <strong>
                        {displayResult.rectified.fx} / {displayResult.rectified.fy} / bf={displayResult.rectified.bf}
                      </strong>
                    </div>
                  </div>
                  <div className="calib-preview" style={{ marginTop: 8 }}>
                    左目畸变 D_left: [{fmtDist(displayResult.left.dist)}]
                    <br />
                    右目畸变 D_right: [{fmtDist(displayResult.right.dist)}]
                  </div>
                  <div className="calib-paths">
                    <div><span className="form-hint">OpenCV 标定 YAML：</span><code>{displayResult.calib_yaml_path}</code></div>
                    <div><span className="form-hint">ORB-SLAM3 配置 YAML：</span><code>{displayResult.slam_yaml_path}</code></div>
                  </div>
                </div>
              )}
            </div>
          </div>

          {(info?.recent?.length ?? 0) > 0 && (
            <details className="calib-details">
              <summary>历史 ZED 2i 标定归档（{info?.recent?.length ?? 0} 条，点击查看内参）</summary>
              <ul className="calib-archive-list">
                {info?.recent?.map((item) => (
                  <li key={item.calib_yaml_path}>
                    <div>
                      <strong>{item.name || item.calib_name || item.run_id || "ZED 2i 标定"}</strong>
                      <span className="form-hint">
                        {item.board_cols}×{item.board_rows} ({item.square_mm}mm) · {item.image_width}×{item.image_height} · RMS={item.rms_stereo.toFixed(4)}px · 基线 {item.baseline_mm.toFixed(2)}mm
                      </span>
                      <code>{item.calib_yaml_path}</code>
                    </div>
                    <button
                      type="button"
                      className={"compact-btn " + (selectedArchive?.calib_yaml_path === item.calib_yaml_path ? "toggle-on" : "")}
                      onClick={() => setSelectedArchive(item)}
                    >
                      查看内参
                    </button>
                  </li>
                ))}
              </ul>
            </details>
          )}

          {(session?.logs?.length ?? 0) > 0 && (
            <details className="calib-details" open={isRunning || session?.phase === "ERROR"}>
              <summary>标定进程输出日志（{session?.logs.length ?? 0} 行）</summary>
              <div className="calib-log-box">
                {session?.logs.slice(-40).map((entry) => (
                  <div key={entry.seq} className="log-line">
                    <span className="seq">{entry.seq}</span>
                    <span className="proc">{entry.process}</span>
                    <span>{entry.line}</span>
                  </div>
                ))}
              </div>
            </details>
          )}
        </div>
      )}
    </section>
  );
}
