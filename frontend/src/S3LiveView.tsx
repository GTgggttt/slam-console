import { PointerEvent as ReactPointerEvent, WheelEvent as ReactWheelEvent, useEffect, useRef, useState } from "react";
import { api, ApiError, S3CloudPreview, S3Odometry, SessionState } from "./session";

type S3ViewMode = "xy" | "xz" | "3d";

function fmtNum(value: number | undefined, unit: string, digits = 3, signed = true): string {
  if (typeof value !== "number" || !Number.isFinite(value)) return "—";
  const sign = signed && value > 0.0005 ? "+" : "";
  return `${sign}${value.toFixed(digits)} ${unit}`;
}

function niceGridStep(span: number): number {
  const raw = Math.max(span / 5, 0.5);
  const steps = [0.5, 1, 2, 5, 10, 20, 50, 100];
  return steps.find((step) => step >= raw) ?? 100;
}

function heightColor(z: number, zMin: number, zMax: number): string {
  const t = zMax > zMin + 0.05 ? Math.max(0, Math.min(1, (z - zMin) / (zMax - zMin))) : 0.5;
  // Cool sky-cyan (low) -> emerald -> chartreuse -> warm gold (high)
  const r = Math.round(t < 0.5 ? 20 + t * 140 : 90 + (t - 0.5) * 320);
  const g = Math.round(t < 0.5 ? 175 + t * 110 : 230 - (t - 0.5) * 50);
  const b = Math.round(t < 0.5 ? 235 - t * 210 : 130 - (t - 0.5) * 190);
  return `rgb(${Math.min(255, r)}, ${Math.min(255, g)}, ${Math.min(255, b)})`;
}

function S3Canvas({
  mapPoints,
  scanPoints,
  trajPoints,
  odom,
  mode,
  yawOrbit,
  pitchOrbit,
  zoom3d,
  onOrbitChange,
}: {
  mapPoints: [number, number, number][];
  scanPoints: [number, number, number][];
  trajPoints: [number, number, number][];
  odom: S3Odometry | null;
  mode: S3ViewMode;
  yawOrbit: number;
  pitchOrbit: number;
  zoom3d: number;
  onOrbitChange: (nextYaw: number, nextPitch: number, nextZoom: number) => void;
}) {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const dragRef = useRef<{ x: number; y: number; yaw: number; pitch: number } | null>(null);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext("2d");
    if (!ctx) return;

    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const width = Math.max(280, Math.round(canvas.clientWidth || 560));
    const height = Math.max(220, Math.round(canvas.clientHeight || 300));
    if (canvas.width !== Math.round(width * dpr) || canvas.height !== Math.round(height * dpr)) {
      canvas.width = Math.round(width * dpr);
      canvas.height = Math.round(height * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    const bgGrad = ctx.createLinearGradient(0, 0, 0, height);
    bgGrad.addColorStop(0, "#0b1118");
    bgGrad.addColorStop(1, "#070b11");
    ctx.fillStyle = bgGrad;
    ctx.fillRect(0, 0, width, height);

    const all3d: [number, number, number][] = [];
    for (const pt of mapPoints) all3d.push(pt);
    for (const pt of scanPoints) all3d.push(pt);
    for (const pt of trajPoints) all3d.push(pt);
    if (odom) all3d.push([odom.x, odom.y, odom.z]);

    let zMin = -1.0;
    let zMax = 3.0;
    if (all3d.length > 0) {
      let lo = Infinity;
      let hi = -Infinity;
      for (const pt of all3d) {
        if (pt[2] < lo) lo = pt[2];
        if (pt[2] > hi) hi = pt[2];
      }
      zMin = lo;
      zMax = Math.max(hi, lo + 0.5);
    }

    if (mode === "3d") {
      // Center camera on latest odometry (or point cloud centroid)
      const cx = odom ? odom.x : all3d.length ? all3d.reduce((s, p) => s + p[0], 0) / all3d.length : 0;
      const cy = odom ? odom.y : all3d.length ? all3d.reduce((s, p) => s + p[1], 0) / all3d.length : 0;
      const cz = odom ? odom.z : 0;

      let maxR = 4.0;
      for (const pt of all3d) {
        const d = Math.hypot(pt[0] - cx, pt[1] - cy, pt[2] - cz);
        if (d > maxR) maxR = d;
      }
      const baseScale = (Math.min(width, height) * 0.42) / Math.max(2.5, maxR * 0.82);
      const scale = baseScale * zoom3d;
      const cosY = Math.cos(yawOrbit);
      const sinY = Math.sin(yawOrbit);
      const cosP = Math.cos(pitchOrbit);
      const sinP = Math.sin(pitchOrbit);

      const proj3d = (x: number, y: number, z: number): [number, number, number] => {
        const rx = x - cx;
        const ry = y - cy;
        const rz = z - cz;
        const x1 = rx * cosY - ry * sinY;
        const y1 = rx * sinY + ry * cosY;
        const y2 = y1 * cosP - rz * sinP;
        const z2 = y1 * sinP + rz * cosP;
        const persp = 1 / (1 + Math.max(-0.65, -y2 / Math.max(12, maxR * 3.2)));
        return [
          width * 0.5 + x1 * scale * persp,
          height * 0.55 - z2 * scale * persp,
          y2,
        ];
      };

      // Ground grid on z = cz
      const gridStep = niceGridStep(maxR * 1.4);
      const gridHalf = gridStep * 4;
      ctx.lineWidth = 1;
      for (let g = -gridHalf; g <= gridHalf + 1e-4; g += gridStep) {
        const [xA, yA] = proj3d(cx + g, cy - gridHalf, cz);
        const [xB, yB] = proj3d(cx + g, cy + gridHalf, cz);
        ctx.strokeStyle = Math.abs(g) < 1e-4 ? "rgba(76, 99, 117, 0.5)" : "rgba(28, 37, 45, 0.7)";
        ctx.beginPath();
        ctx.moveTo(xA, yA);
        ctx.lineTo(xB, yB);
        ctx.stroke();

        const [xC, yC] = proj3d(cx - gridHalf, cy + g, cz);
        const [xD, yD] = proj3d(cx + gridHalf, cy + g, cz);
        ctx.beginPath();
        ctx.moveTo(xC, yC);
        ctx.lineTo(xD, yD);
        ctx.stroke();
      }

      // Origin XYZ triad
      const axisLen = Math.max(0.8, gridStep * 0.7);
      const [ox, oy] = proj3d(0, 0, 0);
      for (const [vec, color] of [
        [[axisLen, 0, 0], "#f87171"],
        [[0, axisLen, 0], "#4ade80"],
        [[0, 0, axisLen], "#38bdf8"],
      ] as const) {
        const [ax, ay] = proj3d(vec[0], vec[1], vec[2]);
        ctx.strokeStyle = color;
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.moveTo(ox, oy);
        ctx.lineTo(ax, ay);
        ctx.stroke();
      }

      // Map point cloud
      for (const pt of mapPoints) {
        const [px, py] = proj3d(pt[0], pt[1], pt[2]);
        if (px < -4 || px > width + 4 || py < -4 || py > height + 4) continue;
        ctx.fillStyle = heightColor(pt[2], zMin, zMax);
        ctx.fillRect(px - 1, py - 1, 2.2, 2.2);
      }

      // Latest scan points
      ctx.fillStyle = "rgba(255, 251, 235, 0.9)";
      for (const pt of scanPoints) {
        const [px, py] = proj3d(pt[0], pt[1], pt[2]);
        if (px < -4 || px > width + 4 || py < -4 || py > height + 4) continue;
        ctx.fillRect(px - 1.3, py - 1.3, 2.7, 2.7);
      }

      // Trajectory polyline
      if (trajPoints.length >= 2) {
        ctx.save();
        ctx.strokeStyle = "#ccf279";
        ctx.shadowColor = "rgba(204, 242, 121, 0.4)";
        ctx.shadowBlur = 6;
        ctx.lineWidth = 2.2;
        ctx.beginPath();
        trajPoints.forEach((pt, idx) => {
          const [px, py] = proj3d(pt[0], pt[1], pt[2]);
          if (idx === 0) ctx.moveTo(px, py);
          else ctx.lineTo(px, py);
        });
        ctx.stroke();
        ctx.restore();
      }

      if (odom) {
        const [px, py] = proj3d(odom.x, odom.y, odom.z);
        const yawRad = (odom.yaw_deg * Math.PI) / 180;
        const [hx, hy] = proj3d(odom.x + Math.cos(yawRad) * axisLen, odom.y + Math.sin(yawRad) * axisLen, odom.z);
        ctx.save();
        ctx.shadowColor = "rgba(74, 222, 128, 0.65)";
        ctx.shadowBlur = 8;
        ctx.strokeStyle = "#4ade80";
        ctx.lineWidth = 2.4;
        ctx.beginPath();
        ctx.moveTo(px, py);
        ctx.lineTo(hx, hy);
        ctx.stroke();
        ctx.fillStyle = "#4ade80";
        ctx.beginPath();
        ctx.arc(px, py, 4.8, 0, Math.PI * 2);
        ctx.fill();
        ctx.restore();
      }

      ctx.fillStyle = "#94a3b8";
      ctx.font = '11px "IBM Plex Mono", monospace';
      ctx.fillText("3D 透视（拖动旋转 · 滚轮缩放）", 10, 18);
    } else {
      // 2D orthographic X-Y or X-Z view
      const project2d = (pt: [number, number, number]): [number, number] =>
        mode === "xy" ? [pt[0], pt[1]] : [pt[0], pt[2]];

      let minU = -2.0;
      let maxU = 2.0;
      let minV = -2.0;
      let maxV = 2.0;
      if (all3d.length > 0) {
        minU = 0;
        maxU = 0;
        minV = 0;
        maxV = 0;
        for (const pt of all3d) {
          const [u, v] = project2d(pt);
          if (u < minU) minU = u;
          if (u > maxU) maxU = u;
          if (v < minV) minV = v;
          if (v > maxV) maxV = v;
        }
      }

      const pad = 28;
      const spanU = Math.max(2.0, (maxU - minU) * 1.2);
      const spanV = Math.max(2.0, (maxV - minV) * 1.2);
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
        ctx.strokeStyle = Math.abs(u) < 1e-4 ? "#2f4150" : "#18222b";
        ctx.beginPath();
        ctx.moveTo(x, 0);
        ctx.lineTo(x, height);
        ctx.stroke();
      }
      for (let v = vStart; v <= vEnd + 1e-6; v += gridStep) {
        const [, y] = toPx(0, v);
        ctx.strokeStyle = Math.abs(v) < 1e-4 ? "#2f4150" : "#18222b";
        ctx.beginPath();
        ctx.moveTo(0, y);
        ctx.lineTo(width, y);
        ctx.stroke();
      }

      // Origin crosshair
      const [ox, oy] = toPx(0, 0);
      ctx.strokeStyle = "#4c6375";
      ctx.beginPath();
      ctx.moveTo(ox - 6, oy);
      ctx.lineTo(ox + 6, oy);
      ctx.moveTo(ox, oy - 6);
      ctx.lineTo(ox, oy + 6);
      ctx.stroke();

      // Registered map points
      for (const pt of mapPoints) {
        const [u, v] = project2d(pt);
        const [px, py] = toPx(u, v);
        ctx.fillStyle = heightColor(pt[2], zMin, zMax);
        ctx.fillRect(px - 1, py - 1, 2.2, 2.2);
      }

      // Latest LiDAR scan
      ctx.fillStyle = "rgba(255, 251, 235, 0.9)";
      for (const pt of scanPoints) {
        const [u, v] = project2d(pt);
        const [px, py] = toPx(u, v);
        ctx.fillRect(px - 1.3, py - 1.3, 2.6, 2.6);
      }

      // Trajectory polyline
      if (trajPoints.length >= 2) {
        ctx.save();
        ctx.strokeStyle = "#ccf279";
        ctx.shadowColor = "rgba(204, 242, 121, 0.38)";
        ctx.shadowBlur = 6;
        ctx.lineWidth = 2.2;
        ctx.lineJoin = "round";
        ctx.lineCap = "round";
        ctx.beginPath();
        trajPoints.forEach((pt, idx) => {
          const [u, v] = project2d(pt);
          const [px, py] = toPx(u, v);
          if (idx === 0) ctx.moveTo(px, py);
          else ctx.lineTo(px, py);
        });
        ctx.stroke();
        ctx.restore();
      }

      // Start marker
      if (trajPoints.length > 0) {
        const [su, sv] = project2d(trajPoints[0]);
        const [sx, sy] = toPx(su, sv);
        ctx.fillStyle = "#38bdf8";
        ctx.beginPath();
        ctx.arc(sx, sy, 4, 0, Math.PI * 2);
        ctx.fill();
      }

      // Current body pose + yaw arrow
      if (odom) {
        const [cu, cv] = project2d([odom.x, odom.y, odom.z]);
        const [cx, cy] = toPx(cu, cv);
        const headingRad = mode === "xy" ? (odom.yaw_deg * Math.PI) / 180 : (-odom.pitch_deg * Math.PI) / 180;
        const dx = Math.cos(headingRad) * 16;
        const dy = -Math.sin(headingRad) * 16;
        ctx.save();
        ctx.shadowColor = "rgba(74, 222, 128, 0.55)";
        ctx.shadowBlur = 8;
        ctx.strokeStyle = "#4ade80";
        ctx.lineWidth = 2.3;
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

      ctx.fillStyle = "#94a3b8";
      ctx.font = '11px "IBM Plex Mono", monospace';
      ctx.fillText(mode === "xy" ? "俯视平面: X-Y (camera_init)" : "侧视剖面: X-Z (高度剖面)", 10, 18);

      const barPx = gridStep * scale;
      if (barPx >= 24 && barPx <= width * 0.45) {
        const bx = 10;
        const by = height - 12;
        ctx.strokeStyle = "#94a3b8";
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(bx, by);
        ctx.lineTo(bx + barPx, by);
        ctx.stroke();
        ctx.fillText(`${gridStep} m`, bx + barPx + 6, by + 3);
      }
    }

    if (all3d.length === 0) {
      ctx.fillStyle = "#8da0b4";
      ctx.font = '12.5px Inter, "Noto Sans SC", sans-serif';
      ctx.textAlign = "center";
      ctx.fillText("启动 FAST-LIO2 后将实时渲染 /cloud_registered 点云与 /Odometry 轨迹", width * 0.5, height * 0.5);
      ctx.textAlign = "left";
    }
  }, [mapPoints, scanPoints, trajPoints, odom, mode, yawOrbit, pitchOrbit, zoom3d]);

  function onPointerDown(event: ReactPointerEvent<HTMLCanvasElement>) {
    if (mode !== "3d") return;
    event.currentTarget.setPointerCapture(event.pointerId);
    dragRef.current = { x: event.clientX, y: event.clientY, yaw: yawOrbit, pitch: pitchOrbit };
  }

  function onPointerMove(event: ReactPointerEvent<HTMLCanvasElement>) {
    if (mode !== "3d" || !dragRef.current) return;
    const dx = event.clientX - dragRef.current.x;
    const dy = event.clientY - dragRef.current.y;
    const nextYaw = dragRef.current.yaw + dx * 0.009;
    const nextPitch = Math.max(-1.45, Math.min(1.45, dragRef.current.pitch + dy * 0.009));
    onOrbitChange(nextYaw, nextPitch, zoom3d);
  }

  function onPointerUp(event: ReactPointerEvent<HTMLCanvasElement>) {
    if (dragRef.current && event.currentTarget.hasPointerCapture(event.pointerId)) {
      event.currentTarget.releasePointerCapture(event.pointerId);
    }
    dragRef.current = null;
  }

  function onWheel(event: ReactWheelEvent<HTMLCanvasElement>) {
    if (mode !== "3d") return;
    event.preventDefault();
    const factor = event.deltaY > 0 ? 0.9 : 1.11;
    const nextZoom = Math.max(0.35, Math.min(4.0, zoom3d * factor));
    onOrbitChange(yawOrbit, pitchOrbit, nextZoom);
  }

  return (
    <canvas
      ref={canvasRef}
      className={"s3-vis-canvas" + (mode === "3d" ? " s3-vis-3d" : "")}
      aria-label="S3 FAST-LIO2 实时点云与轨迹画布"
      onPointerDown={onPointerDown}
      onPointerMove={onPointerMove}
      onPointerUp={onPointerUp}
      onPointerCancel={onPointerUp}
      onWheel={onWheel}
    />
  );
}

export function S3LiveView({
  state,
  expired,
}: {
  state: SessionState | null;
  expired: () => void;
}) {
  const [showCanvas, setShowCanvas] = useState(true);
  const [showOdom, setShowOdom] = useState(true);
  const [viewMode, setViewMode] = useState<S3ViewMode>("xy");
  const [orbit, setOrbit] = useState({ yaw: -0.65, pitch: 0.58, zoom: 1.0 });
  const [cloud, setCloud] = useState<S3CloudPreview | null>(null);
  const lastFetchedKeyRef = useRef("");

  const cloudSeq = state?.cloud_seq ?? 0;
  const runId = state?.run_id ?? "";
  const hasVis = Boolean(state?.has_visualization);

  useEffect(() => {
    if (!runId) {
      setCloud(null);
      lastFetchedKeyRef.current = "";
    }
  }, [runId]);

  useEffect(() => {
    if (!showCanvas || !hasVis || cloudSeq <= 0) return;
    const key = `${runId}:${cloudSeq}`;
    if (key === lastFetchedKeyRef.current) return;
    lastFetchedKeyRef.current = key;
    let active = true;
    void api<S3CloudPreview>(`session/visualization?run=${encodeURIComponent(runId)}&seq=${cloudSeq}`)
      .then((res) => {
        if (active && res && Array.isArray(res.map_points)) {
          setCloud(res);
        }
      })
      .catch((err: unknown) => {
        if (active && err instanceof ApiError && err.status === 401) expired();
      });
    return () => { active = false; };
  }, [showCanvas, hasVis, cloudSeq, runId, expired]);

  const odom = state?.odometry ?? null;
  const trajPoints = state?.trajectory?.points ?? [];
  const odomHz = state?.topics?.["/Odometry"]?.hz;
  const mapCount = cloud?.map_count ?? state?.cloud_points ?? 0;
  const scanCount = cloud?.scan_points.length ?? 0;
  const showBody = showCanvas || showOdom;

  return (
    <section className="panel s3-live-panel" aria-label="FAST-LIO2 实时运行可视化与里程计">
      <div className="section-heading">
        <div className="inline-tools">
          <h2>FAST-LIO2 实时运行可视化与里程计</h2>
          <span className={"status-badge " + (state?.phase === "RUNNING" ? "badge-ready" : "badge-warn")}>
            {state?.phase === "RUNNING" ? "实时建图流" : "待启动"}
          </span>
          {state?.tf && <span className="status-badge badge-ready">TF camera_init→body 已连通</span>}
          {mapCount > 0 && <span className="status-badge badge-ready">点云 {mapCount} 点</span>}
          {!showBody && <span className="status-badge badge-warn">网页可视化已折叠</span>}
        </div>
        <div className="inline-tools">
          <button type="button" className={"compact-btn " + (showCanvas ? "toggle-on" : "")}
            aria-pressed={showCanvas} onClick={() => setShowCanvas((v) => !v)}>
            {showCanvas ? "点云/轨迹：开" : "点云/轨迹：关"}
          </button>
          <button type="button" className={"compact-btn " + (showOdom ? "toggle-on" : "")}
            aria-pressed={showOdom} onClick={() => setShowOdom((v) => !v)}>
            {showOdom ? "里程计：开" : "里程计：关"}
          </button>
          {showCanvas && (
            <>
              <button type="button" className={"compact-btn " + (viewMode === "xy" ? "toggle-on" : "")}
                onClick={() => setViewMode("xy")}>
                俯视 X-Y
              </button>
              <button type="button" className={"compact-btn " + (viewMode === "xz" ? "toggle-on" : "")}
                onClick={() => setViewMode("xz")}>
                侧视 X-Z
              </button>
              <button type="button" className={"compact-btn " + (viewMode === "3d" ? "toggle-on" : "")}
                onClick={() => setViewMode("3d")}>
                3D 透视
              </button>
              {viewMode === "3d" && (
                <button type="button" className="compact-btn"
                  onClick={() => setOrbit({ yaw: -0.65, pitch: 0.58, zoom: 1.0 })}>
                  重置视角
                </button>
              )}
            </>
          )}
        </div>
      </div>

      {showBody && (
        <div className="option-body">
          <div className={"s3-live-grid " + (showCanvas !== showOdom ? "single-col" : "")}>
            {showCanvas && (
              <div className="vision-live-card">
                <div className="vision-live-head">
                  <h3>实时配准点云与轨迹（/cloud_registered + /Odometry）</h3>
                  <span className="form-hint">
                    地图 {mapCount} 点 · 当前帧 {scanCount} 点 · 轨迹 {trajPoints.length} 点
                  </span>
                </div>
                <S3Canvas
                  mapPoints={cloud?.map_points ?? []}
                  scanPoints={cloud?.scan_points ?? []}
                  trajPoints={trajPoints}
                  odom={odom}
                  mode={viewMode}
                  yawOrbit={orbit.yaw}
                  pitchOrbit={orbit.pitch}
                  zoom3d={orbit.zoom}
                  onOrbitChange={(yaw, pitch, zoom) => setOrbit({ yaw, pitch, zoom })}
                />
              </div>
            )}

            {showOdom && (
              <div className="vision-live-card">
                <div className="vision-live-head">
                  <h3>实时里程计信息（/Odometry）</h3>
                  <span className="form-hint">
                    {odomHz != null ? `${odomHz.toFixed(1)} Hz` : "待就绪"} · {odom?.count ?? 0} 帧
                  </span>
                </div>
                <div className="s3-odom-grid">
                  <div className="vision-pose-cell"><span>位置 X</span><strong>{fmtNum(odom?.x, "m")}</strong></div>
                  <div className="vision-pose-cell"><span>位置 Y</span><strong>{fmtNum(odom?.y, "m")}</strong></div>
                  <div className="vision-pose-cell"><span>高度 Z</span><strong>{fmtNum(odom?.z, "m")}</strong></div>
                  <div className="vision-pose-cell"><span>横滚 Roll</span><strong>{fmtNum(odom?.roll_deg, "°", 1)}</strong></div>
                  <div className="vision-pose-cell"><span>俯仰 Pitch</span><strong>{fmtNum(odom?.pitch_deg, "°", 1)}</strong></div>
                  <div className="vision-pose-cell"><span>航向 Yaw</span><strong>{fmtNum(odom?.yaw_deg, "°", 1)}</strong></div>
                  <div className="vision-pose-cell"><span>实时速度</span><strong>{fmtNum(odom?.speed, "m/s", 2, false)}</strong></div>
                  <div className="vision-pose-cell"><span>累计路程</span><strong>{fmtNum(odom?.distance_m, "m", 2, false)}</strong></div>
                  <div className="vision-pose-cell">
                    <span>里程计频率</span>
                    <strong>{odomHz != null ? `${odomHz.toFixed(1)} Hz` : "—"}</strong>
                  </div>
                </div>
                <p className="muted" style={{ margin: "4px 0 0", fontSize: 12 }}>
                  坐标系：<code>camera_init → body</code>（网页端预览为体素抽稀点云，最终保存的 PCD 仍为 FAST-LIO2 全分辨率落盘地图）。
                </p>
              </div>
            )}
          </div>
        </div>
      )}
    </section>
  );
}
