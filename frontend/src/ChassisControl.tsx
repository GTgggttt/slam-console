import { useCallback, useEffect, useRef, useState } from "react";
import { api, ApiError, RunPhase, ScenarioId } from "./session";

export interface ChassisSafetyState {
  ready?: boolean;
  estopped?: boolean;
  motion_allowed?: boolean;
  lease_active?: boolean;
  linear_cmd?: number;
  angular_cmd?: number;
  max_linear?: number;
  max_angular?: number;
  driver_connected?: boolean;
}

type DirectionId =
  | "forward_left" | "forward" | "forward_right"
  | "turn_left" | "stop" | "turn_right"
  | "backward_left" | "backward" | "backward_right"
  | "custom";

interface DriveVector {
  id: DirectionId;
  label: string;
  linear: number;
  angular: number;
}

interface TeleopReply {
  ok: boolean;
  lease?: string;
  challenge?: string;
  safety?: ChassisSafetyState;
}

const PAD_BUTTONS: { id: DirectionId; glyph: string; label: string; linSign: number; angSign: number }[] = [
  { id: "forward_left", glyph: "↖", label: "左前", linSign: 1, angSign: 1 },
  { id: "forward", glyph: "↑", label: "前进", linSign: 1, angSign: 0 },
  { id: "forward_right", glyph: "↗", label: "右前", linSign: 1, angSign: -1 },
  { id: "turn_left", glyph: "↺", label: "左转", linSign: 0, angSign: 1 },
  { id: "stop", glyph: "■", label: "立即停车", linSign: 0, angSign: 0 },
  { id: "turn_right", glyph: "↻", label: "右转", linSign: 0, angSign: -1 },
  { id: "backward_left", glyph: "↙", label: "左后", linSign: -1, angSign: -1 },
  { id: "backward", glyph: "↓", label: "后退", linSign: -1, angSign: 0 },
  { id: "backward_right", glyph: "↘", label: "右后", linSign: -1, angSign: 1 },
];

const KEY_TO_DIR: Record<string, DirectionId> = {
  KeyW: "forward",
  ArrowUp: "forward",
  KeyS: "backward",
  ArrowDown: "backward",
  KeyA: "turn_left",
  ArrowLeft: "turn_left",
  KeyD: "turn_right",
  ArrowRight: "turn_right",
  KeyQ: "forward_left",
  KeyE: "forward_right",
};

function clamp(value: number, lo: number, hi: number): number {
  if (!Number.isFinite(value)) return lo;
  return Math.max(lo, Math.min(hi, value));
}

function fmtSigned(value: number | undefined, unit: string): string {
  const num = typeof value === "number" && Number.isFinite(value) ? value : 0;
  const sign = num > 0.0005 ? "+" : "";
  return `${sign}${num.toFixed(2)} ${unit}`;
}

export function ChassisControl({
  endpoint,
  runId,
  phase,
  scenarioLabel,
  safety,
  hasChassis,
  driveWindow = false,
  motionWindow = false,
  motionWindowArmed = false,
  localOperator = true,
  remoteS0StartAllowed = false,
  remoteMotionAllowed = false,
  expired,
  onEstop,
  onJumpScenario,
  onQuickStart,
  onClose,
}: {
  endpoint: "hardware/teleop" | "nav_slam/teleop" | "vision/teleop" | "chassis/teleop";
  runId: string | null;
  phase: RunPhase | null;
  scenarioLabel: string;
  safety: ChassisSafetyState | null;
  hasChassis: boolean;
  driveWindow?: boolean;
  motionWindow?: boolean;
  motionWindowArmed?: boolean;
  localOperator?: boolean;
  remoteS0StartAllowed?: boolean;
  remoteMotionAllowed?: boolean;
  expired: () => void;
  onEstop?: () => void;
  onJumpScenario?: (id: ScenarioId) => void;
  onQuickStart?: (enableMotion: boolean, maxLinear: number, maxAngular: number) => Promise<void>;
  onClose?: () => void;
}) {
  const maxLinear = clamp(safety?.max_linear ?? 0.35, 0.05, 0.5);
  const maxAngular = clamp(safety?.max_angular ?? 0.8, 0.1, 1.0);

  const [linearSpeed, setLinearSpeed] = useState(0.15);
  const [angularSpeed, setAngularSpeed] = useState(0.35);
  const [mode, setMode] = useState<"hold" | "timed">("hold");
  const [keyboardEnabled, setKeyboardEnabled] = useState(false);

  // Timed / preset vector mode
  const [timedDir, setTimedDir] = useState<DirectionId>("forward");
  const [customLinear, setCustomLinear] = useState(0.15);
  const [customAngular, setCustomAngular] = useState(0.0);
  const [durationSec, setDurationSec] = useState(1.5);
  const [remainingSec, setRemainingSec] = useState<number | null>(null);

  // Quick-start checkboxes (for topbar drawer when idle)
  const [quickConfirmDrive, setQuickConfirmDrive] = useState(false);
  const [quickEnableMotion, setQuickEnableMotion] = useState(false);
  const [quickStarting, setQuickStarting] = useState(false);

  const [activeDir, setActiveDir] = useState<DirectionId | null>(null);
  const [activeLabel, setActiveLabel] = useState("静止");
  const [liveSafety, setLiveSafety] = useState<ChassisSafetyState | null>(null);
  const [error, setError] = useState<string | null>(null);

  const runningRef = useRef(false);
  const genRef = useRef(0);
  const wakeRef = useRef<(() => void) | null>(null);
  const loopPromiseRef = useRef<Promise<void> | null>(null);
  const desiredRef = useRef<DriveVector | null>(null);
  const timedEndRef = useRef<number | null>(null);
  const leaseRef = useRef<string | null>(null);
  const challengeRef = useRef<string | null>(null);
  const estoppedRef = useRef(false);

  const effectiveSafety = liveSafety ?? safety;
  const estopped = Boolean(effectiveSafety?.estopped);
  const safetyReady = Boolean(effectiveSafety?.ready);
  const motionAllowed = Boolean(effectiveSafety?.motion_allowed);
  const canHoldSession = Boolean(hasChassis && runId && phase === "RUNNING" && motionAllowed && !estopped);
  const canDrive = Boolean(canHoldSession && safetyReady);
  estoppedRef.current = estopped;

  useEffect(() => {
    setLinearSpeed((prev) => clamp(prev, 0.05, maxLinear));
    setAngularSpeed((prev) => clamp(prev, 0.1, maxAngular));
    setCustomLinear((prev) => clamp(prev, -maxLinear, maxLinear));
    setCustomAngular((prev) => clamp(prev, -maxAngular, maxAngular));
  }, [maxLinear, maxAngular]);

  useEffect(() => {
    setLiveSafety(safety);
  }, [safety]);

  const computeVector = useCallback((dir: DirectionId): DriveVector => {
    if (dir === "custom") {
      return {
        id: "custom",
        label: "自定义速度矢量",
        linear: clamp(customLinear, -maxLinear, maxLinear),
        angular: clamp(customAngular, -maxAngular, maxAngular),
      };
    }
    const spec = PAD_BUTTONS.find((item) => item.id === dir);
    if (!spec || spec.id === "stop") {
      return { id: "stop", label: "静止", linear: 0, angular: 0 };
    }
    return {
      id: spec.id,
      label: spec.label,
      linear: Number((spec.linSign * clamp(linearSpeed, 0.05, maxLinear)).toFixed(3)),
      angular: Number((spec.angSign * clamp(angularSpeed, 0.1, maxAngular)).toFixed(3)),
    };
  }, [angularSpeed, customAngular, customLinear, linearSpeed, maxAngular, maxLinear]);

  const stopDriving = useCallback(() => {
    genRef.current += 1;
    runningRef.current = false;
    desiredRef.current = null;
    timedEndRef.current = null;
    if (wakeRef.current) {
      const wake = wakeRef.current;
      wakeRef.current = null;
      wake();
    }
    setActiveDir(null);
    setActiveLabel("静止");
    setRemainingSec(null);
  }, []);

  const ensureDriveLoop = useCallback((initial: DriveVector, timedEndMs: number | null) => {
    if (!canHoldSession || !runId) return;
    setError(null);
    desiredRef.current = initial;
    timedEndRef.current = timedEndMs;
    setActiveDir(initial.id);
    setActiveLabel(initial.label);

    const prevLoop = loopPromiseRef.current;
    if (runningRef.current && prevLoop) {
      return;
    }

    const myGen = ++genRef.current;
    runningRef.current = true;
    const currentRunId = runId;

    const sleepStep = (ms: number) => new Promise<void>((resolve) => {
      const timer = window.setTimeout(() => {
        if (wakeRef.current === done) wakeRef.current = null;
        resolve();
      }, ms);
      const done = () => {
        window.clearTimeout(timer);
        resolve();
      };
      wakeRef.current = done;
    });

    const runLoop = async () => {
      if (prevLoop) {
        try {
          await prevLoop;
        } catch {
          // Ignore previous loop cleanup failure before acquiring a fresh lease.
        }
      }
      if (!runningRef.current || genRef.current !== myGen || !desiredRef.current) {
        return;
      }
      let retrySince: number | null = null;
      const MAX_TRANSIENT_RETRY_MS = 1600;
      try {
        while (runningRef.current && genRef.current === myGen && desiredRef.current) {
          if (timedEndRef.current !== null) {
            const leftMs = timedEndRef.current - Date.now();
            if (leftMs <= 0) {
              break;
            }
            setRemainingSec(Number((leftMs / 1000).toFixed(1)));
          }
          const stepStart = performance.now();
          try {
            if (!leaseRef.current || !challengeRef.current) {
              const acq = await api<TeleopReply>(endpoint, "POST", {
                action: "acquire",
                run_id: currentRunId,
              });
              leaseRef.current = acq.lease ?? null;
              challengeRef.current = acq.challenge ?? null;
              if (acq.safety) setLiveSafety(acq.safety);
              retrySince = null;
              setError(null);
              if (!runningRef.current || genRef.current !== myGen || !desiredRef.current) {
                break;
              }
            }
            const vec = desiredRef.current;
            if (!vec || !leaseRef.current || !challengeRef.current) {
              break;
            }
            const res = await api<TeleopReply>(endpoint, "POST", {
              action: "drive",
              run_id: currentRunId,
              lease: leaseRef.current,
              challenge: challengeRef.current,
              deadman: true,
              linear: vec.linear,
              angular: vec.angular,
            });
            challengeRef.current = res.challenge ?? null;
            if (res.safety) setLiveSafety(res.safety);
            retrySince = null;
            setError(null);
          } catch (err) {
            if (err instanceof ApiError && err.status === 401) {
              expired();
              break;
            }
            const msg = err instanceof Error ? err.message : "";
            const isTransient = (
              err instanceof ApiError
              && err.status === 409
              && !estoppedRef.current
              && !msg.includes("急停锁存")
              && !msg.includes("未解锁")
              && (msg.includes("遥控租约无效")
                  || msg.includes("遥控指令重复或已过期")
                  || msg.includes("反馈异常")
                  || msg.includes("遥控未放行"))
            );
            if (isTransient && runningRef.current && genRef.current === myGen && desiredRef.current) {
              leaseRef.current = null;
              challengeRef.current = null;
              const now = performance.now();
              if (retrySince === null) retrySince = now;
              if (now - retrySince <= MAX_TRANSIENT_RETRY_MS) {
                await sleepStep(55);
                continue;
              }
            }
            setError(msg || "底盘控制指令发送失败，已自动归零");
            break;
          }
          if (!runningRef.current || genRef.current !== myGen) {
            break;
          }
          // RTT-compensated 65 ms heartbeat cadence preserves ~185 ms Wi-Fi jitter headroom under the 250 ms vehicle watchdog.
          const elapsed = performance.now() - stepStart;
          await sleepStep(Math.max(15, 65 - elapsed));
        }
      } finally {
        if (genRef.current === myGen) {
          runningRef.current = false;
          desiredRef.current = null;
          timedEndRef.current = null;
          setActiveDir(null);
          setActiveLabel("静止");
          setRemainingSec(null);
        }
        const heldLease = leaseRef.current;
        leaseRef.current = null;
        challengeRef.current = null;
        if (heldLease) {
          try {
            const rel = await api<TeleopReply>(endpoint, "POST", {
              action: "release",
              run_id: currentRunId,
              lease: heldLease,
            });
            if (rel.safety) setLiveSafety(rel.safety);
          } catch {
            // Vehicle-side 250 ms deadman watchdog guarantees zero speed on network drop.
          }
        }
      }
    };

    const currentPromise = runLoop().finally(() => {
      if (loopPromiseRef.current === currentPromise) {
        loopPromiseRef.current = null;
      }
    });
    loopPromiseRef.current = currentPromise;
  }, [canHoldSession, endpoint, expired, runId]);

  // Update target vector smoothly if slider changes mid-drive.
  useEffect(() => {
    if (runningRef.current && activeDir && activeDir !== "stop") {
      desiredRef.current = computeVector(activeDir);
    }
  }, [activeDir, computeVector]);

  // Safety auto-stop whenever arming drops, E-Stop latches, session changes, tab hides, or window blurs.
  // Transient 100 ms CAN 0x211 jitter (safetyReady blip) does NOT permanently kill an active hold;
  // vehicle-side DriveSafety stops output during the blip and runLoop smoothly re-acquires while still held.
  useEffect(() => {
    if (!canHoldSession && runningRef.current) {
      stopDriving();
    }
  }, [canHoldSession, stopDriving]);

  useEffect(() => {
    const halt = () => stopDriving();
    const haltHoldOnly = () => {
      if (runningRef.current && timedEndRef.current === null) {
        stopDriving();
      }
    };
    const onVis = () => {
      if (document.visibilityState !== "visible") stopDriving();
    };
    window.addEventListener("blur", halt);
    window.addEventListener("pointerup", haltHoldOnly);
    window.addEventListener("pointercancel", haltHoldOnly);
    document.addEventListener("visibilitychange", onVis);
    return () => {
      window.removeEventListener("blur", halt);
      window.removeEventListener("pointerup", haltHoldOnly);
      window.removeEventListener("pointercancel", haltHoldOnly);
      document.removeEventListener("visibilitychange", onVis);
      stopDriving();
    };
  }, [stopDriving]);

  // Optional desktop keyboard W/A/S/D + Arrow keys hold-to-drive.
  useEffect(() => {
    if (!keyboardEnabled || !canHoldSession || mode !== "hold") return;
    let activeKey: string | null = null;

    function onKeyDown(event: KeyboardEvent) {
      if (event.repeat || event.ctrlKey || event.metaKey || event.altKey) return;
      const target = event.target as HTMLElement | null;
      if (target) {
        if (target.isContentEditable || ["TEXTAREA", "SELECT"].includes(target.tagName)) {
          return;
        }
        if (target.tagName === "INPUT") {
          const inputType = (target as HTMLInputElement).type;
          if (!["checkbox", "radio", "range", "button"].includes(inputType)) {
            return;
          }
        }
      }
      const dir = KEY_TO_DIR[event.code];
      if (!dir) return;
      event.preventDefault();
      activeKey = event.code;
      ensureDriveLoop(computeVector(dir), null);
    }

    function onKeyUp(event: KeyboardEvent) {
      if (activeKey && event.code === activeKey) {
        activeKey = null;
        stopDriving();
      }
    }

    window.addEventListener("keydown", onKeyDown);
    window.addEventListener("keyup", onKeyUp);
    return () => {
      window.removeEventListener("keydown", onKeyDown);
      window.removeEventListener("keyup", onKeyUp);
      if (activeKey) stopDriving();
    };
  }, [canHoldSession, computeVector, ensureDriveLoop, keyboardEnabled, mode, stopDriving]);

  function startHold(dir: DirectionId) {
    if (dir === "stop") {
      stopDriving();
      return;
    }
    if (!canHoldSession) return;
    ensureDriveLoop(computeVector(dir), null);
  }

  function startTimed() {
    if (!canHoldSession) return;
    const vec = computeVector(timedDir);
    if (Math.abs(vec.linear) < 1e-4 && Math.abs(vec.angular) < 1e-4) {
      setError("当前目标线速度与角速度均为 0，请调整速度或方向");
      return;
    }
    const clampedDur = clamp(durationSec, 0.3, 5.0);
    setDurationSec(clampedDur);
    ensureDriveLoop(vec, Date.now() + Math.round(clampedDur * 1000));
  }

  const canQuickStart = Boolean((localOperator && driveWindow) || remoteMotionAllowed || remoteS0StartAllowed);
  const canQuickMotion = Boolean((localOperator && motionWindow) || remoteMotionAllowed);

  async function handleQuickStart() {
    if (!onQuickStart || quickStarting || !quickConfirmDrive) return;
    setQuickStarting(true);
    setError(null);
    try {
      await onQuickStart(canQuickMotion && quickEnableMotion, linearSpeed, angularSpeed);
    } catch (err) {
      if (err instanceof ApiError && err.status === 401) expired();
      else setError(err instanceof Error ? err.message : "启动 Scout 底盘失败");
    } finally {
      setQuickStarting(false);
    }
  }

  const badgeText = !hasChassis || phase !== "RUNNING"
    ? "底盘未就绪"
    : estopped
      ? "急停已锁存"
      : motionAllowed
        ? (effectiveSafety?.lease_active ? "正在输出速度" : "遥控已解锁")
        : "静态零速保护";

  const badgeClass = estopped
    ? "badge-unsupported"
    : canDrive
      ? "badge-ready"
      : "badge-warn";

  return (
    <section className={"panel chassis-panel " + (onClose ? "drawer-panel" : "")} aria-label="底盘移动控制面板">
      <div className="section-heading">
        <div className="inline-tools">
          <h2>底盘移动控制（速度与方向）</h2>
          <span className={"status-badge " + badgeClass}>{badgeText}</span>
          {hasChassis && phase === "RUNNING" && (
            <span className="form-hint">{scenarioLabel}</span>
          )}
        </div>
        <div className="inline-tools">
          {onEstop && (
            <button type="button" className="danger compact-btn" onClick={() => { stopDriving(); onEstop(); }}>
              急停 (Space)
            </button>
          )}
          {onClose && (
            <button type="button" className="compact-btn" onClick={() => { stopDriving(); onClose(); }}>
              收起面板
            </button>
          )}
        </div>
      </div>

      <div className="option-body">
        {error && <p className="notice bad" role="alert">{error}</p>}

        {(!hasChassis || phase !== "RUNNING") && (
          <div className="chassis-idle-box">
            <p className="muted" style={{ marginTop: 0, marginBottom: 10 }}>
              {phase && phase !== "IDLE" && phase !== "ERROR"
                ? `当前正在运行 ${scenarioLabel}（状态：${phase}），${hasChassis ? "正在等待底盘与安全出口就绪..." : "该场景未启用 Scout 底盘驱动"}。`
                : "当前尚未启动 Scout 底盘驱动。请先启动带底盘的场景（S0 选 Scout、S1 底盘定位、S2 带底盘建图、S4 导航或 S5 带底盘 ORB-SLAM3）后再操控移动。"}
            </p>
            {onJumpScenario && (
              <div className="actions" style={{ marginBottom: onQuickStart && (!phase || phase === "IDLE" || phase === "ERROR") ? 12 : 0 }}>
                <button type="button" className="compact-btn" onClick={() => { onJumpScenario("s0"); onClose?.(); }}>前往 S0 硬件点检</button>
                <button type="button" className="compact-btn" onClick={() => { onJumpScenario("s1"); onClose?.(); }}>前往 S1 底盘定位</button>
                <button type="button" className="compact-btn" onClick={() => { onJumpScenario("s2"); onClose?.(); }}>前往 S2 二维建图</button>
                <button type="button" className="compact-btn" onClick={() => { onJumpScenario("s4"); onClose?.(); }}>前往 S4 自主导航</button>
                <button type="button" className="compact-btn" onClick={() => { onJumpScenario("s5"); onClose?.(); }}>前往 S5 ORB-SLAM3</button>
              </div>
            )}
            {onQuickStart && (!phase || phase === "IDLE" || phase === "ERROR") && (
              <div className="chassis-quickstart">
                <p className="muted" style={{ margin: "0 0 8px", fontSize: 12 }}>
                  {!localOperator
                    ? (remoteMotionAllowed
                      ? "车端已开启远程底盘全流程控制（--allow-remote-chassis-motion），可直接快捷启动 S0 Scout 并解锁移动（受 250 ms 看门狗与限速保护）。"
                      : remoteS0StartAllowed
                        ? "车端已授权本客户端静态启动 S0 Scout；新会话保持零速，不开放非零遥控。"
                        : "当前未开启远程启动授权；可在车端本机访问 https://127.0.0.1:8443 启动，或车端加 --allow-remote-chassis-motion 后远程直接启动操控。")
                    : driveWindow
                      ? (motionWindow
                        ? "车端已开启底盘驱动与运动窗口（CONSOLE_SCOUT_MOTION_WINDOW=1），可一键启动 S0 Scout 遥控。"
                        : "车端仅开启静态窗口（CONSOLE_SCOUT_STATIC_WINDOW=1），如需真机移动请额外加 CONSOLE_SCOUT_MOTION_WINDOW=1 或使用 --allow-chassis-motion。")
                      : "车端未开启底盘授权窗口（启动时加 CONSOLE_SCOUT_STATIC_WINDOW=1 CONSOLE_SCOUT_MOTION_WINDOW=1 或 --allow-chassis-motion）。"}
                </p>
                {canQuickStart && (
                  <>
                    <label className="check-field">
                      <input type="checkbox" checked={quickConfirmDrive} disabled={quickStarting}
                        onChange={(e) => {
                          setQuickConfirmDrive(e.target.checked);
                          if (!e.target.checked) setQuickEnableMotion(false);
                        }} />
                      确认连接 can0 启动真实 Scout 底盘驱动
                    </label>
                    <label className="check-field">
                      <input type="checkbox" checked={quickEnableMotion}
                        disabled={quickStarting || !quickConfirmDrive || !canQuickMotion}
                        onChange={(e) => setQuickEnableMotion(e.target.checked)} />
                      解锁底盘非零运动（已确认周边无障碍、物理急停拍钮触手可及，受 250 ms 看门狗与限速保护）
                    </label>
                    <div className="actions" style={{ marginTop: 10, marginBottom: 0 }}>
                      <button type="button" className="primary compact-btn"
                        disabled={!quickConfirmDrive || quickStarting}
                        onClick={() => void handleQuickStart()}>
                        {quickStarting ? "正在启动 Scout..." : "快捷启动 S0 Scout 底盘"}
                      </button>
                    </div>
                  </>
                )}
              </div>
            )}
          </div>
        )}

        {hasChassis && phase === "RUNNING" && !motionAllowed && (
          <p className="notice" role="note" style={{ marginBottom: 12 }}>
            {!localOperator ? "当前会话处于静态零速模式；远程 S0 启动权限不允许解锁非零运动，方向和速度控制保持禁用。" : <>
            当前会话处于<strong>静态零速模式</strong>（车端安全出口固定输出 0 m/s）。如需实际移动底盘，请以{" "}
            <code>CONSOLE_SCOUT_STATIC_WINDOW=1 CONSOLE_SCOUT_MOTION_WINDOW=1</code>（或{" "}
            <code>bash start_console.sh --allow-chassis-motion</code>）启动，并在启动底盘前勾选「解锁底盘非零运动」。
            {motionWindowArmed ? "（车端已开启运动窗口，停止当前静态会话并勾选解锁后即可移动）" : ""}
            </>}
          </p>
        )}

        <div className="chassis-telemetry">
          <span>当前指令：<strong>{activeLabel}{remainingSec !== null ? ` (${remainingSec.toFixed(1)}s)` : ""}</strong></span>
          <span>车端实际线速度：<code>{fmtSigned(effectiveSafety?.linear_cmd, "m/s")}</code></span>
          <span>车端实际角速度：<code>{fmtSigned(effectiveSafety?.angular_cmd, "rad/s")}</code></span>
          <span>安全上限：<code>≤ {maxLinear.toFixed(2)} m/s</code> · <code>≤ {maxAngular.toFixed(2)} rad/s</code> · <code>250 ms 看门狗</code></span>
        </div>

        <div className="chassis-grid">
          <div className="chassis-speed-box">
            <div className="chassis-subhead">
              <h3>速度参数设定</h3>
              <div className="inline-tools">
                {[
                  { label: "慢速", v: 0.10, w: 0.25 },
                  { label: "标准", v: 0.20, w: 0.45 },
                  { label: "较快", v: 0.35, w: 0.70 },
                ].map((preset) => (
                  <button key={preset.label} type="button" className="compact-btn"
                    onClick={() => {
                      setLinearSpeed(clamp(preset.v, 0.05, maxLinear));
                      setAngularSpeed(clamp(preset.w, 0.1, maxAngular));
                    }}>
                    {preset.label}
                  </button>
                ))}
              </div>
            </div>

            <label className="field" style={{ marginBottom: 10 }}>
              前进 / 后退线速度 v：{linearSpeed.toFixed(2)} m/s（上限 {maxLinear.toFixed(2)} m/s）
              <div className="slider-row">
                <input type="range" min={0.05} max={maxLinear} step={0.01} value={linearSpeed}
                  aria-label="线速度滑块"
                  onChange={(e) => setLinearSpeed(clamp(Number(e.target.value), 0.05, maxLinear))} />
                <input type="number" min={0.05} max={maxLinear} step={0.01} value={linearSpeed}
                  aria-label="线速度数值"
                  onChange={(e) => setLinearSpeed(clamp(Number(e.target.value), 0.05, maxLinear))} />
              </div>
            </label>

            <label className="field">
              转向角速度 ω：{angularSpeed.toFixed(2)} rad/s（上限 {maxAngular.toFixed(2)} rad/s）
              <div className="slider-row">
                <input type="range" min={0.10} max={maxAngular} step={0.05} value={angularSpeed}
                  aria-label="角速度滑块"
                  onChange={(e) => setAngularSpeed(clamp(Number(e.target.value), 0.1, maxAngular))} />
                <input type="number" min={0.10} max={maxAngular} step={0.05} value={angularSpeed}
                  aria-label="角速度数值"
                  onChange={(e) => setAngularSpeed(clamp(Number(e.target.value), 0.1, maxAngular))} />
              </div>
            </label>

            <div className="mode-switch" role="tablist" aria-label="底盘移动模式">
              <button type="button" role="tab" aria-selected={mode === "hold"}
                className={mode === "hold" ? "primary compact-btn" : "compact-btn"}
                onClick={() => { stopDriving(); setMode("hold"); }}>
                按住点动（松手即停）
              </button>
              <button type="button" role="tab" aria-selected={mode === "timed"}
                className={mode === "timed" ? "primary compact-btn" : "compact-btn"}
                onClick={() => { stopDriving(); setMode("timed"); }}>
                定速定向定时移动
              </button>
            </div>

            {mode === "hold" && (
              <label className="check-field" style={{ marginTop: 10 }}>
                <input type="checkbox" checked={keyboardEnabled} disabled={!canHoldSession}
                  onChange={(e) => setKeyboardEnabled(e.target.checked)} />
                启用键盘 W/A/S/D 与方向键按住移动（Q/E 左前/右前，松键即停，Space 全局急停）
              </label>
            )}
          </div>

          <div className="chassis-pad-box">
            {mode === "hold" ? (
              <>
                <div className="dpad-grid" role="group" aria-label="底盘方向控制板">
                  {PAD_BUTTONS.map((btn) => {
                    const isStop = btn.id === "stop";
                    const isActive = activeDir === btn.id;
                    return (
                      <button
                        key={btn.id}
                        type="button"
                        className={
                          "dpad-btn "
                          + (isStop ? "danger dpad-stop " : "")
                          + (isActive ? "dpad-active" : "")
                        }
                        disabled={!isStop && !canHoldSession}
                        onContextMenu={(e) => e.preventDefault()}
                        onPointerDown={(e) => {
                          if (!isStop) {
                            e.preventDefault();
                            try {
                              e.currentTarget.setPointerCapture(e.pointerId);
                            } catch {
                              // Ignore synthetic pointer events without an active pointerId.
                            }
                            startHold(btn.id);
                          }
                        }}
                        onPointerUp={() => { if (!isStop) stopDriving(); }}
                        onPointerCancel={() => { if (!isStop) stopDriving(); }}
                        onPointerLeave={(e) => {
                          if (!isStop && activeDir === btn.id && !(e.currentTarget.hasPointerCapture && e.currentTarget.hasPointerCapture(e.pointerId))) {
                            stopDriving();
                          }
                        }}
                        onClick={() => { if (isStop) stopDriving(); }}
                      >
                        <span className="dpad-glyph" aria-hidden="true">{btn.glyph}</span>
                        <span>{btn.label}</span>
                      </button>
                    );
                  })}
                </div>
                <p className="muted" style={{ margin: "8px 0 0", fontSize: 12 }}>
                  按住方向键以 10 Hz 发送带单次令牌的心跳指令；松手、切屏或断网超过 250 ms 车端自动归零停车。
                </p>
              </>
            ) : (
              <div className="timed-box">
                <div className="settings" style={{ marginBottom: 10 }}>
                  <label className="field">前进 / 转向方向
                    <select value={timedDir} onChange={(e) => setTimedDir(e.target.value as DirectionId)}>
                      <option value="forward">↑ 直线前进 (+v, 0)</option>
                      <option value="backward">↓ 直线后退 (-v, 0)</option>
                      <option value="turn_left">↺ 原地左转 (0, +ω)</option>
                      <option value="turn_right">↻ 原地右转 (0, -ω)</option>
                      <option value="forward_left">↖ 左前弧线 (+v, +ω)</option>
                      <option value="forward_right">↗ 右前弧线 (+v, -ω)</option>
                      <option value="backward_left">↙ 左后弧线 (-v, -ω)</option>
                      <option value="backward_right">↘ 右后弧线 (-v, +ω)</option>
                      <option value="custom">⚙ 自定义精确速度矢量 (v, ω)</option>
                    </select>
                  </label>
                  <label className="field">持续时长 (0.3 – 5.0 s)
                    <input type="number" min={0.3} max={5.0} step={0.1} value={durationSec}
                      onChange={(e) => setDurationSec(clamp(Number(e.target.value), 0.3, 5.0))} />
                  </label>
                  {timedDir === "custom" && (
                    <>
                      <label className="field">目标线速度 v (-{maxLinear.toFixed(2)} ~ +{maxLinear.toFixed(2)} m/s)
                        <input type="number" min={-maxLinear} max={maxLinear} step={0.01} value={customLinear}
                          onChange={(e) => setCustomLinear(clamp(Number(e.target.value), -maxLinear, maxLinear))} />
                      </label>
                      <label className="field">目标角速度 ω (-{maxAngular.toFixed(2)} ~ +{maxAngular.toFixed(2)} rad/s)
                        <input type="number" min={-maxAngular} max={maxAngular} step={0.05} value={customAngular}
                          onChange={(e) => setCustomAngular(clamp(Number(e.target.value), -maxAngular, maxAngular))} />
                      </label>
                    </>
                  )}
                </div>
                <div className="inline-tools" style={{ marginBottom: 10 }}>
                  <span className="form-hint">快捷时长：</span>
                  {[0.5, 1.5, 3.0, 5.0].map((sec) => (
                    <button key={sec} type="button" className="compact-btn" onClick={() => setDurationSec(sec)}>
                      {sec}s
                    </button>
                  ))}
                </div>
                <div className="actions" style={{ marginBottom: 0 }}>
                  <button type="button" className="primary" disabled={!canHoldSession || Boolean(activeDir)}
                    onClick={startTimed}>
                    {activeDir ? `正在移动 (${remainingSec?.toFixed(1) ?? "0.0"}s)...` : "按设定方向移动"}
                  </button>
                  <button type="button" className="danger" onClick={stopDriving}>
                    ■ 立即停车
                  </button>
                </div>
                <p className="muted" style={{ margin: "8px 0 0", fontSize: 12 }}>
                  定时移动由浏览器每 65 ms（RTT 补偿）续期心跳驱动；到达时长、点击停车、切屏或网络中断超过 250 ms 立即触发车端零速停止。
                </p>
              </div>
            )}
          </div>
        </div>
      </div>
    </section>
  );
}
