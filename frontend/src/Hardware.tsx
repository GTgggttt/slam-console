import { useEffect, useState } from "react";
import { ChassisControl, ChassisSafetyState } from "./ChassisControl";
import { ResizableSplit, RuntimeParamStrip } from "./ResizablePanels";
import { api, ApiError, LogLine, SessionState, TopicState } from "./session";
import { ZedCalibPanel } from "./ZedCalibPanel";

type Scenario = "s0" | "s1";
type Module = "can" | "scout" | "imu" | "lidar" | "zed";
interface OdometryReadout {
  x: number;
  y: number;
  z?: number;
  yaw_deg: number;
  vx: number;
  wz: number;
}
interface HardwareState {
  scenario: Scenario;
  phase: SessionState["phase"];
  step: string | null;
  run_id: string | null;
  error: string | null;
  diagnostic: string | null;
  log_directory: string;
  topics: Record<string, Partial<TopicState>>;
  odometry?: Record<string, OdometryReadout>;
  tf: boolean;
  rviz: boolean;
  can_protocol: string | null;
  safety: ChassisSafetyState;
  motion_allowed?: boolean;
  motion_window?: boolean;
  settings?: Record<string, unknown>;
  logs: LogLine[];
}

const stageLabels: Record<string, string> = {
  preflight: "硬件预检", master: "ROS Master", probe: "诊断探针", safety: "车端安全出口",
  scout: "Scout 驱动", imu: "HI12H3", lidar: "Helios 雷达", zed: "ZED 2i 相机",
  ekf: "EKF 与 TF", stopping: "停止本轮进程",
};
const phaseLabels: Record<HardwareState["phase"], string> = {
  IDLE: "待命", PREFLIGHT: "预检中", STARTING: "启动中", RUNNING: "运行中",
  STOPPING_SAVING: "正在停止", ERROR: "异常",
};
const modules: Record<Module, string> = {
  can: "CAN 只收点检",
  imu: "HI12H3 IMU",
  lidar: "Helios 雷达",
  zed: "ZED 2i 相机",
  scout: "Scout 驱动静态点检",
};

export function Hardware({ scenario, expired, renderLogs }: {
  scenario: Scenario; expired: () => void; renderLogs: (lines: LogLine[]) => React.ReactNode;
}) {
  const [state, setState] = useState<HardwareState | null>(null);
  const [windowOpen, setWindowOpen] = useState(false);
  const [motionWindow, setMotionWindow] = useState(false);
  const [motionWindowArmed, setMotionWindowArmed] = useState(false);
  const [localOperator, setLocalOperator] = useState(true);
  const [remoteS0StartAllowed, setRemoteS0StartAllowed] = useState(false);
  const [remoteMotionAllowed, setRemoteMotionAllowed] = useState(false);
  const [selected, select] = useState<Module[]>(["can"]);
  const [port, setPort] = useState("/dev/ttyUSB0");
  const [baud, setBaud] = useState(115200);
  const [frame, setFrame] = useState("imu_link");
  const [frequency, setFrequency] = useState(30);
  const [extrinsics, setExtrinsics] = useState({ imu_x: 0, imu_y: 0, imu_z: 0, imu_roll: 0, imu_pitch: 0, imu_yaw: 0 });
  const [confirmed, confirm] = useState(false);
  const [enableMotion, setEnableMotion] = useState(false);
  const [maxLinear, setMaxLinear] = useState(0.35);
  const [maxAngular, setMaxAngular] = useState(0.80);
  const [paramsCollapsed, setParamsCollapsed] = useState(false);
  const [statusCollapsed, setStatusCollapsed] = useState(false);
  const [pending, setPending] = useState(false);
  const [message, setMessage] = useState<{ ok: boolean; detail: string }>();

  useEffect(() => {
    let live = true;
    let timer: number;
    function reportError(error: unknown) {
      if (!live) return;
      if (error instanceof ApiError && error.status === 401) expired();
      else setMessage({ ok: false, detail: error instanceof Error ? error.message : "无法连接控制台" });
    }
    async function poll() {
      try {
        const result = await api<HardwareState>("hardware/session");
        if (live) setState(result);
      } catch (error) { reportError(error); }
      if (live) timer = window.setTimeout(poll, 350);
    }
    void poll();
    void api<{ drive_window: boolean; motion_window?: boolean; motion_window_armed?: boolean; local_operator?: boolean; remote_s0_start_allowed?: boolean; remote_chassis_motion_allowed?: boolean }>("hardware/scenarios")
      .then((result) => {
        if (live) {
          setWindowOpen(result.drive_window);
          setMotionWindow(Boolean(result.motion_window));
          setMotionWindowArmed(Boolean(result.motion_window_armed));
          setLocalOperator(result.local_operator !== false);
          setRemoteS0StartAllowed(Boolean(result.remote_s0_start_allowed));
          setRemoteMotionAllowed(Boolean(result.remote_chassis_motion_allowed));
        }
      }).catch(reportError);
    return () => { live = false; window.clearTimeout(timer); };
  }, [expired]);

  const active = Boolean(state && state.phase !== "IDLE" && state.phase !== "ERROR");
  const forPage = state?.scenario === scenario ? state : null;
  const drive = scenario === "s1" || selected.includes("scout");
  const usesImu = scenario === "s1" || selected.includes("imu");
  const hasRosTopics = Object.keys(forPage?.topics ?? {}).length > 0;
  const disabled = !state || active || pending;
  const canStartDrive = windowOpen || remoteMotionAllowed || (scenario === "s0" && remoteS0StartAllowed);
  const canUnlockMotion = (localOperator && motionWindow) || remoteMotionAllowed;
  const canStart = !disabled && (scenario === "s1" || selected.length > 0) && (!drive || canStartDrive && confirmed);

  async function send(action: "preflight" | "start" | "stop" | "estop" | "reset" | "rviz") {
    setPending(true);
    setMessage(undefined);
    try {
      if (action === "start" || action === "preflight") {
        const payload = { scenario, modules: scenario === "s1" ? [] : selected,
          imu_port: port, imu_baudrate: baud, imu_frame: frame, frequency,
          ...extrinsics, confirm_drive: confirmed,
          enable_motion: Boolean(drive && confirmed && canUnlockMotion && enableMotion),
          max_linear: maxLinear, max_angular: maxAngular };
        if (action === "preflight") setMessage(await api("hardware/preflight", "POST", payload));
        else setState(await api("hardware/start", "POST", payload));
      } else if (action === "stop") setState(await api("hardware/stop", "POST"));
      else if (action === "rviz") setState(await api("hardware/rviz/toggle", "POST"));
      else await api("hardware/control", "POST", { action, run_id: state?.run_id });
    } catch (error) {
      if (error instanceof ApiError && error.status === 401) expired();
      else setMessage({ ok: false, detail: error instanceof Error ? error.message : "操作失败" });
    } finally { setPending(false); }
  }

  return <main className="container dashboard">
    <div className="headline">
      <div>
        <div className="eyebrow"><span>{scenario.toUpperCase()}</span> {scenario === "s0" ? "CAN / IMU / Helios / ZED 2i" : "Scout Mini / HI12H3 / robot_localization"}</div>
        <h1>{scenario === "s0" ? "S0 硬件点检" : "S1 Scout Mini + HI12H3 EKF"}</h1>
      </div>
      <span role="status" className={"state state-" + (state?.phase ?? "IDLE")}>
        <i />{state ? phaseLabels[state.phase] : "等待状态"}
      </span>
    </div>
    {active && !forPage && <p className="notice bad">{state?.scenario.toUpperCase()} 正在运行。</p>}
    <div className="actions">
      <button disabled={disabled || (scenario === "s0" && !selected.length)} onClick={() => void send("preflight")}>运行预检</button>
      <button className="primary" disabled={!canStart} onClick={() => void send("start")}>启动{scenario === "s0" ? "点检" : "静态 EKF"}</button>
      <button className="danger" disabled={!active || pending} onClick={() => void send("stop")}>停止 S0/S1 会话</button>
      <button disabled={forPage?.phase !== "RUNNING" || !hasRosTopics || pending} onClick={() => void send("rviz")}>
        {forPage?.rviz ? "关闭本机 RViz" : "打开本机 RViz"}
      </button>
      <span className="step">{forPage?.step ? stageLabels[forPage.step] ?? forPage.step : ""}</span>
    </div>
    {message && <p role="status" className={"notice " + (message.ok ? "good" : "bad")}>{message.detail}</p>}
    {(forPage?.error || forPage?.diagnostic) && <p role="alert" className="notice bad">{forPage.error || forPage.diagnostic}</p>}
    <ResizableSplit
      id={`hw-${scenario}`}
      leftCollapsed={paramsCollapsed}
      rightCollapsed={statusCollapsed}
      left={
        <section className="panel hardware">
          <div className="section-heading">
            <h2>硬件与参数</h2>
            <button type="button" className="compact-btn" onClick={() => setParamsCollapsed((v) => !v)}>
              {paramsCollapsed ? "展开参数" : "折叠参数"}
            </button>
          </div>
          <RuntimeParamStrip
            running={Boolean(forPage && active)}
            items={(() => {
              const live = Boolean(forPage && active);
              const rs = live ? forPage?.settings : undefined;
              const liveMods = Array.isArray(rs?.modules) ? (rs?.modules as string[]) : selected;
              const livePort = typeof rs?.imu_port === "string" ? rs.imu_port : port;
              const liveBaud = typeof rs?.imu_baudrate === "number" ? rs.imu_baudrate : baud;
              const liveFreq = typeof rs?.frequency === "number" ? rs.frequency : frequency;
              const liveLin = typeof rs?.max_linear === "number" ? rs.max_linear : maxLinear;
              const liveAng = typeof rs?.max_angular === "number" ? rs.max_angular : maxAngular;
              const liveHasImu = scenario === "s1" || liveMods.includes("imu");
              const liveHasScout = scenario === "s1" || liveMods.includes("scout");
              return [
                ["模块", scenario === "s1" ? "Scout + IMU + EKF" : (liveMods.length ? liveMods.join("+") : "未选")],
                ...(liveHasImu ? [["IMU", `${livePort} @ ${liveBaud}`] as [string, string]] : []),
                ...(scenario === "s1" ? [["EKF 频率", `${liveFreq} Hz`] as [string, string]] : []),
                ...(liveHasScout ? [["底盘限速", `${liveLin.toFixed(2)} m/s · ${liveAng.toFixed(2)} rad/s`] as [string, string]] : []),
              ];
            })()}
          />
          {!paramsCollapsed && (
            <div className="option-body">
              <div className="settings">
                {scenario === "s0" && (Object.entries(modules) as [Module, string][]).map(([module, label]) => (
                  <label className="follow" key={module}><input type="checkbox" checked={selected.includes(module)}
                    disabled={disabled || (module === "can" && selected.includes("scout")) || (module === "scout" && selected.includes("can"))}
                    onChange={(event) => select(event.target.checked ? [...selected, module] : selected.filter((item) => item !== module))} />{label}</label>
                ))}
                {usesImu && <>
                  <label className="field">IMU 串口<input value={port} disabled={disabled} onChange={(event) => setPort(event.target.value)} /></label>
                  <label className="field">波特率<select value={baud} disabled={disabled} onChange={(event) => setBaud(Number(event.target.value))}>
                    {[115200, 230400, 460800, 921600].map((value) => <option key={value}>{value}</option>)}
                  </select></label>
                  <label className="field">IMU frame<input value={frame} disabled={disabled} onChange={(event) => setFrame(event.target.value)} /></label>
                </>}
                {scenario === "s1" && <>
                  <label className="field">EKF 频率 (Hz)<input type="number" min={10} max={50} value={frequency}
                    disabled={disabled} onChange={(event) => setFrequency(Number(event.target.value))} /></label>
                  {Object.entries(extrinsics).map(([key, value]) => <label className="field" key={key}>{key} ({key.length === 5 ? "m" : "rad"})
                    <input type="number" step="any" value={value} disabled={disabled}
                      onChange={(event) => setExtrinsics({ ...extrinsics, [key]: Number(event.target.value) })} /></label>)}
                  <p className="muted wide">IMU 外参初值为零，需按实际安装核实；S1 由 EKF 独占发布 odom → base_link。</p>
                </>}
                {drive && <>
                  <p className="muted wide">CAN 接口固定为 can0（500 kbit/s）。{!localOperator ? (remoteMotionAllowed ? "车端已开启远程底盘全流程控制（--allow-remote-chassis-motion），可直接远程启动并勾选解锁非零遥控（急停复位与进程接管仍在车端 https://127.0.0.1:8443 操作）。" : scenario === "s0" && remoteS0StartAllowed ? "车端已授权本客户端静态启动 S0 Scout，速度保持零；非零运动、S1 启动与急停复位不在远程授权范围。" : "当前 LAN 客户端未获本场景底盘启动权限；可在车端 https://127.0.0.1:8443 本机启动，或车端加 --allow-remote-chassis-motion 开启远程全流程遥控。") : windowOpen ? (motionWindow ? "车端已开启底盘驱动与运动遥控窗口。" : "车端已开启静态调试窗口（如需移动底盘请追加 CONSOLE_SCOUT_MOTION_WINDOW=1 或 --allow-chassis-motion）。") : "车端静态窗口未授权（需启动时设置 CONSOLE_SCOUT_STATIC_WINDOW=1）。"}</p>
                  <label className="follow wide"><input type="checkbox" checked={confirmed}
                    disabled={disabled || !canStartDrive} onChange={(event) => {
                      confirm(event.target.checked);
                      if (!event.target.checked) setEnableMotion(false);
                    }} />确认启动真实 Scout 驱动</label>
                  <label className="follow wide"><input type="checkbox" checked={enableMotion}
                    disabled={disabled || !confirmed || !canUnlockMotion}
                    onChange={(event) => setEnableMotion(event.target.checked)} />解锁底盘非零运动（允许控制台与受信手机设定速度与方向移动）</label>
                  {enableMotion && <>
                    <label className="field">遥控线速度上限 (m/s)
                      <input type="number" min={0.05} max={0.5} step={0.05} value={maxLinear} disabled={disabled}
                        onChange={(event) => setMaxLinear(Number(event.target.value))} />
                    </label>
                    <label className="field">遥控角速度上限 (rad/s)
                      <input type="number" min={0.1} max={1.0} step={0.05} value={maxAngular} disabled={disabled}
                        onChange={(event) => setMaxAngular(Number(event.target.value))} />
                    </label>
                  </>}
                </>}
              </div>
            </div>
          )}
        </section>
      }
      right={
        <section className="panel streams">
          <div className="section-heading">
            <h2>反馈与安全</h2>
            <button type="button" className="compact-btn" onClick={() => setStatusCollapsed((v) => !v)}>
              {statusCollapsed ? "展开状态" : "折叠状态"}
            </button>
          </div>
          {!statusCollapsed && (
            <>
              <table><thead><tr><th>话题 / 检查项</th><th>频率</th><th>状态</th></tr></thead><tbody>
                {Object.entries(forPage?.topics ?? {}).map(([name, value]) => <tr key={name}><td><code>{name}</code></td>
                  <td>{value.hz == null ? "—" : `${value.hz.toFixed(1)} Hz`}</td>
                  <td><span className="health"><i className={value.ready ? "green" : ""} />{value.ready ? "就绪" : "待就绪"}</span></td></tr>)}
                {forPage?.odometry?.["/odometry/filtered"] && (
                  <tr>
                    <td>EKF 里程计位姿</td>
                    <td colSpan={2}>
                      <code>
                        x={forPage.odometry["/odometry/filtered"].x.toFixed(2)}m, y={forPage.odometry["/odometry/filtered"].y.toFixed(2)}m,
                        yaw={forPage.odometry["/odometry/filtered"].yaw_deg.toFixed(1)}°,
                        v={forPage.odometry["/odometry/filtered"].vx.toFixed(2)}m/s, ω={forPage.odometry["/odometry/filtered"].wz.toFixed(2)}rad/s
                      </code>
                    </td>
                  </tr>
                )}
                {forPage?.odometry?.["/odom"] && (
                  <tr>
                    <td>轮速里程计位姿</td>
                    <td colSpan={2}>
                      <code>
                        x={forPage.odometry["/odom"].x.toFixed(2)}m, y={forPage.odometry["/odom"].y.toFixed(2)}m,
                        yaw={forPage.odometry["/odom"].yaw_deg.toFixed(1)}°,
                        v={forPage.odometry["/odom"].vx.toFixed(2)}m/s, ω={forPage.odometry["/odom"].wz.toFixed(2)}rad/s
                      </code>
                    </td>
                  </tr>
                )}
                <tr><td>CAN 实际反馈</td><td colSpan={2}>{forPage?.can_protocol?.toUpperCase() ?? "—"}</td></tr>
                <tr><td>odom → base_link</td><td colSpan={2}>{forPage?.tf ? "归属已确认" : "—"}</td></tr>
                <tr><td>车端安全出口</td><td colSpan={2}>{forPage?.safety.estopped ? "急停锁存" : forPage?.safety.ready ? (forPage.safety.motion_allowed ? "遥控已解锁（250 ms 看门狗）" : "零速出口就绪") : "—"}</td></tr>
              </tbody></table>
              <div className="option-body">
                <p className="muted" style={{ marginTop: 0, marginBottom: 10 }}>
                  {forPage?.safety.motion_allowed
                    ? "已解锁底盘人工遥控：请在下方控制板设定速度与前进方向，松手或断网超过 250 ms 自动归零停车。"
                    : "默认零速保护：未解锁 CONSOLE_SCOUT_MOTION_WINDOW=1 与页面确认前，车端安全进程固定输出零速。"}
                </p>
                <div className="actions" style={{ marginBottom: 0 }}>
                  <button className="danger" disabled={!forPage?.safety.ready || pending} onClick={() => void send("estop")}>软件急停</button>
                  <button disabled={!forPage?.safety.estopped || forPage.phase !== "RUNNING" || pending} onClick={() => void send("reset")}>复位急停</button>
                </div>
              </div>
            </>
          )}
        </section>
      }
    />
    {drive && (
      <ChassisControl
        endpoint="hardware/teleop"
        runId={forPage?.run_id ?? null}
        phase={forPage?.phase ?? null}
        scenarioLabel={scenario === "s0" ? "S0 · Scout 底盘控制" : "S1 · Scout + EKF"}
        safety={forPage?.safety ?? null}
        hasChassis={Boolean(forPage && drive)}
        driveWindow={windowOpen}
        motionWindow={motionWindow}
        motionWindowArmed={motionWindowArmed}
        localOperator={localOperator}
        remoteS0StartAllowed={scenario === "s0" && remoteS0StartAllowed}
        remoteMotionAllowed={remoteMotionAllowed}
        expired={expired}
        onEstop={() => void send("estop")}
      />
    )}
    {scenario === "s0" && <ZedCalibPanel expired={expired} />}
    {renderLogs(forPage?.logs ?? [])}
    {forPage?.log_directory && <p className="run-id">运行日志目录 <code>{forPage.log_directory}</code></p>}
  </main>;
}
