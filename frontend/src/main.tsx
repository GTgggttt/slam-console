import { FormEvent, useEffect, useLayoutEffect, useRef, useState } from "react";
import { createRoot } from "react-dom/client";
import {
  api, ApiError, ArchiveRecord, followSession, LogLine, OverviewState,
  RvizSettings, ScenarioId, ScenarioOptions, SessionState, Settings,
  triggerImmediateReconnect, useSession,
} from "./session";
import { BagRecorderPanel, ConflictModal } from "./BagRecorder";
import { ChassisControl } from "./ChassisControl";
import { FastLivo } from "./FastLivo";
import { Hardware } from "./Hardware";
import { LidarNicHint } from "./LidarNicHint";
import { NavSlam } from "./NavSlam";
import { ProjectCatalog } from "./ProjectCatalog";
import { PendingResults } from "./PendingResults";
import { ResizableSplit, RuntimeParamStrip } from "./ResizablePanels";
import { S3LiveView } from "./S3LiveView";
import { RecentArchives, S3Options } from "./S3Options";
import { Vision } from "./Vision";
import "./style.css";

const BRAND_NAME = "SLAM 真机控制台";

const phases: Record<SessionState["phase"], string> = {
  IDLE: "待命", PREFLIGHT: "预检中", STARTING: "启动中", RUNNING: "建图中",
  STOPPING_SAVING: "正在停止", ERROR: "异常",
};

const steps: Record<string, string> = {
  preflight: "硬件预检", lidar: "启动雷达", imu: "启动 IMU", adapter: "启动点云适配",
  mapping: "FAST-LIO2", stopping: "正在停止进程", saving: "等待 PCD 写盘", archiving: "校验并暂存结果",
};

const streams = [
  ["/rslidar_points", "雷达点云"], ["/imu/data", "HI12H3 IMU"],
  ["/points_fastlio", "适配点云"], ["/Odometry", "建图里程计"],
  ["/cloud_registered", "配准点云"],
] as const;

const fields = [
  ["imu_port", "IMU 串口"], ["imu_baudrate", "波特率"], ["lidar_interface", "雷达网卡"],
  ["lidar_address", "雷达 IP"], ["lidar_host_cidr", "本机 IP / 前缀"],
] as const;

const scenarioTabs: { id: ScenarioId; label: string; group: "slam" | "aux" }[] = [
  { id: "s0", label: "S0 硬件点检", group: "aux" },
  { id: "s1", label: "S1 底盘定位", group: "aux" },
  { id: "s2", label: "S2 二维建图", group: "slam" },
  { id: "s3", label: "S3 三维建图", group: "slam" },
  { id: "s4", label: "S4 自主导航", group: "aux" },
  { id: "s5", label: "S5 ORB-SLAM3", group: "slam" },
  { id: "s6", label: "S6 VINS-Fusion", group: "slam" },
  { id: "s7", label: "S7 FAST-LIVO2", group: "slam" },
];

const scenarioFullNames: Record<string, string> = {
  s3: "S3 · FAST-LIO2 三维建图",
  s7: "S7 · FAST-LIVO2 纯 LIO 建图",
  s2: "S2 · Cartographer 二维建图",
  s5: "S5 · ORB-SLAM3 实时视觉",
  s6: "S6 · VINS-Fusion 双目惯性",
  s4: "S4 · Scout 自主导航",
  s1: "S1 · Scout + EKF 定位",
  s0: "S0 · 硬件点检",
};

function errorText(error: unknown) {
  return error instanceof Error ? error.message : "请求失败";
}

function Login({ onLogin }: { onLogin: () => void }) {
  const [pin, setPin] = useState("");
  const [pending, setPending] = useState(false);
  const [error, setError] = useState("");
  async function submit(event: FormEvent) {
    event.preventDefault();
    setPending(true);
    setError("");
    try {
      await api("auth/login", "POST", { pin });
      onLogin();
    } catch (failure) {
      setError(errorText(failure));
    } finally {
      setPending(false);
    }
  }
  return (
    <main className="login-layout">
      <form className="panel login" onSubmit={submit}>
        <span className="brand-mark" aria-hidden="true"><i /><i /><i /></span>
        <h1>{BRAND_NAME}</h1>
        <p className="muted login-sub">支持本机与受信同局域网 HTTPS 手机/平板协同控制</p>
        <label className="field">控制台 PIN
          <input autoFocus type="password" autoComplete="current-password" required
            value={pin} onChange={(event) => setPin(event.target.value)} />
        </label>
        {error && <p className="notice bad" role="alert">{error}</p>}
        <button className="primary" disabled={pending}>{pending ? "正在验证" : "登录"}</button>
      </form>
    </main>
  );
}

function LogPanel({ lines }: { lines: LogLine[] }) {
  const rowHeight = 26;
  const viewport = useRef<HTMLDivElement>(null);
  const [top, setTop] = useState(0);
  const [follow, setFollow] = useState(true);
  const [source, setSource] = useState("");
  const [collapsed, setCollapsed] = useState(false);
  const visible = source ? lines.filter((line) => line.process === source) : lines;
  const last = visible[visible.length - 1]?.seq;
  const sources = Array.from(new Set(lines.map((line) => line.process))).sort();
  const first = Math.max(0, Math.floor(top / rowHeight) - 4);
  useLayoutEffect(() => {
    const element = viewport.current;
    if (element && follow && !collapsed) {
      element.scrollTop = element.scrollHeight;
      setTop(element.scrollTop);
    }
  }, [last, source, follow, collapsed]);
  return (
    <section className="panel logs">
      <div className="section-heading">
        <h2>运行日志（{lines.length}）</h2>
        <div className="log-tools">
          {!collapsed && (
            <>
              <select aria-label="按进程筛选日志" value={source} onChange={(event) => {
                setSource(event.target.value);
                setTop(0);
                if (viewport.current) viewport.current.scrollTop = 0;
              }}>
                <option value="">全部进程</option>
                {sources.map((name) => <option key={name}>{name}</option>)}
              </select>
              <label className="follow"><input type="checkbox" checked={follow}
                onChange={(event) => setFollow(event.target.checked)} /> 跟随最新</label>
            </>
          )}
          <button type="button" className="compact-btn" onClick={() => setCollapsed((v) => !v)}>
            {collapsed ? "展开日志" : "折叠日志"}
          </button>
        </div>
      </div>
      {!collapsed && (
        <div className="log-window" ref={viewport} onScroll={(event) => setTop(event.currentTarget.scrollTop)}
          tabIndex={0} aria-label="运行日志内容">
          {visible.length === 0 ? <p className="muted empty">暂无日志</p> :
            <div style={{ height: visible.length * rowHeight, position: "relative" }}>
              <div style={{ position: "absolute", inset: first * rowHeight + "px 0 auto" }}>
                {visible.slice(first, first + 22).map((line) => (
                  <div className="log-line" key={line.seq}>
                    <span>{String(line.seq).padStart(3, "0")}</span>
                    <span>{line.process}</span>
                    <span title={line.line}>{line.line}</span>
                  </div>
                ))}
              </div>
            </div>}
        </div>
      )}
    </section>
  );
}

function Dashboard({ expired }: { expired: () => void }) {
  const state = useSession((store) => store.state);
  const receive = useSession((store) => store.receive);
  const [draft, setDraft] = useState<Settings | null>(null);
  const [rvizDraft, setRvizDraft] = useState<RvizSettings | null>(null);
  const [scenario, setScenario] = useState<ScenarioOptions | null>(null);
  const [archives, setArchives] = useState<ArchiveRecord[]>([]);
  const [hwCollapsed, setHwCollapsed] = useState(false);
  const [streamsCollapsed, setStreamsCollapsed] = useState(false);
  const [pending, setPending] = useState("");
  const [notice, setNotice] = useState<{ ok: boolean; detail: string } | null>(null);

  useEffect(() => {
    api<ScenarioOptions>("scenarios/s3").then(setScenario).catch((error: unknown) => {
      if (error instanceof ApiError && error.status === 401) expired();
      else setNotice({ ok: false, detail: "无法读取 S3 预设" });
    });
  }, [expired]);

  useEffect(() => {
    let current = true;
    api<{ archives: ArchiveRecord[] }>("assets/recent").then((result) => {
      if (current) setArchives(result.archives);
    }).catch((error: unknown) => {
      if (current && error instanceof ApiError && error.status === 401) expired();
    });
    return () => { current = false; };
  }, [expired, state?.manifest_path]);

  const idle = state?.phase === "IDLE" || state?.phase === "ERROR";
  const settings = (idle ? draft : null) ?? state?.settings;
  const stoppable = state && !idle && state.phase !== "STOPPING_SAVING";
  const phase = state?.phase || "IDLE";

  async function command(action: "preflight" | "start" | "stop" | "rviz" | "apply-rviz") {
    if (!settings || pending) return;
    setPending(action);
    setNotice(null);
    try {
      if (action === "preflight") {
        setNotice(await api("preflight", "POST", settings));
      } else if (action === "apply-rviz") {
        receive(await api<SessionState>("session/rviz/apply", "POST", rvizDraft ?? settings.rviz));
        setRvizDraft(null);
        setNotice({ ok: true, detail: state?.rviz ? "已刷新本机 RViz" : "已应用显示参数，下次打开 RViz 时生效" });
      } else {
        const path = action === "rviz" ? "session/rviz/toggle" : "session/" + action;
        receive(await api<SessionState>(path, "POST", action === "start" ? settings : action === "stop" ? { defer_save: true } : undefined));
        if (action === "start") {
          setDraft(null);
          setRvizDraft(null);
        }
      }
    } catch (failure) {
      if (failure instanceof ApiError && failure.status === 401) expired();
      else setNotice({ ok: false, detail: errorText(failure) });
    } finally {
      setPending("");
    }
  }

  return (
    <main className="container dashboard">
      <div className="headline">
        <div>
          <div className="eyebrow"><span>S3</span> RS-Helios-16P / HI12H3</div>
          <h1>FAST-LIO2 真机建图</h1>
        </div>
        <span role="status" className={"state state-" + phase}>
          <i />{state ? phases[phase] : "等待状态"}
        </span>
      </div>

      <div className="actions primary-action-bar">
        <button className="primary" disabled={!idle || Boolean(pending)} onClick={() => void command("start")}>启动建图</button>
        <button className="danger" disabled={!stoppable || Boolean(pending)} onClick={() => void command("stop")}>结束运行并选择保存</button>
        <button disabled={phase !== "RUNNING" || Boolean(pending)} onClick={() => void command("rviz")}>
          {state?.rviz ? "关闭本机 RViz" : "打开本机 RViz"}
        </button>
        <span className="step">{state?.step ? steps[state.step] ?? state.step : ""}</span>
      </div>

      {state?.error && <p className="notice bad" role="alert">{state.error}</p>}
      {state?.manifest_path && <div className="notice good" role="status">
        <strong>{state.save_status === "skipped" ? "已保存运行清单，本轮关闭 PCD" : "地图已保存"}</strong>
        {state.map_path && <code>{state.map_path}</code>}
        <code>{state.manifest_path}</code>
      </div>}

      <S3LiveView state={state} expired={expired} />

      <ResizableSplit
        id="s3-main"
        leftCollapsed={hwCollapsed}
        rightCollapsed={streamsCollapsed}
        left={
          <section className="panel hardware">
            <div className="section-heading">
              <h2>硬件配置</h2>
              <button type="button" className="compact-btn" onClick={() => setHwCollapsed((v) => !v)}>
                {hwCollapsed ? "展开配置" : "折叠配置"}
              </button>
            </div>
            {settings && (
              <RuntimeParamStrip
                running={!idle}
                items={[
                  ["IMU", `${settings.imu_port} @ ${settings.imu_baudrate}`],
                  ["雷达网卡", settings.lidar_interface],
                  ["雷达 IP", settings.lidar_address],
                  ["本机 IP", settings.lidar_host_cidr],
                ]}
              />
            )}
            {!hwCollapsed && (
              <form onSubmit={(event) => { event.preventDefault(); void command("preflight"); }}>
                <div className="settings">
                  {settings && fields.map(([key, label]) => (
                    <label key={key} className={"field " + (key === "imu_port" ? "wide" : "")}>{label}
                      <input value={settings[key]} disabled={!idle || !!pending}
                        type={key === "imu_baudrate" ? "number" : "text"}
                        list={key === "imu_baudrate" ? "s3-baud-list" : undefined}
                        onChange={(event) => setDraft({ ...settings,
                          [key]: key === "imu_baudrate" ? Number(event.target.value) : event.target.value })} />
                      {key === "lidar_interface" && <LidarNicHint value={String(settings[key])} />}
                    </label>
                  ))}
                  <datalist id="s3-baud-list">
                    <option value="115200" />
                    <option value="230400" />
                    <option value="460800" />
                    <option value="921600" />
                  </datalist>
                </div>
                <button type="submit" disabled={!idle || Boolean(pending)}>
                  {pending === "preflight" ? "检查中" : "运行预检"}
                </button>
              </form>
            )}
            {notice && <pre className={"notice " + (notice.ok ? "good" : "bad")} role="status">{notice.detail}</pre>}
          </section>
        }
        right={
          <section className="panel stream">
            <div className="section-heading">
              <h2>ROS 数据流</h2>
              <button type="button" className="compact-btn" onClick={() => setStreamsCollapsed((v) => !v)}>
                {streamsCollapsed ? "展开状态" : "折叠状态"}
              </button>
            </div>
            {!streamsCollapsed && (
              <>
                <table>
                  <thead><tr><th>话题</th><th>频率</th><th>状态</th></tr></thead>
                  <tbody>
                    {streams.map(([topic, label]) => {
                      const metric = state?.topics[topic];
                      return <tr key={topic}>
                        <th scope="row">{label}<code>{topic}</code></th>
                        <td>{metric?.hz == null ? "—" : metric.hz.toFixed(1) + " Hz"}</td>
                        <td><span className="health"><i className={metric?.ready ? "green" : ""} />{metric?.ready ? "就绪" : "待就绪"}</span></td>
                      </tr>;
                    })}
                    {state?.odometry && (
                      <tr>
                        <th scope="row">实时里程计位姿<code>/Odometry</code></th>
                        <td colSpan={2}>
                          <code>
                            x={state.odometry.x.toFixed(2)}m, y={state.odometry.y.toFixed(2)}m, z={state.odometry.z.toFixed(2)}m ·
                            yaw={state.odometry.yaw_deg.toFixed(1)}° · v={state.odometry.speed.toFixed(2)}m/s · s={state.odometry.distance_m.toFixed(2)}m
                          </code>
                        </td>
                      </tr>
                    )}
                  </tbody>
                </table>
                <div className="tf">
                  <span>TF <code>camera_init → body</code></span>
                  <span className="health"><i className={state?.tf ? "green" : ""} />{state?.tf ? "连通" : "待就绪"}</span>
                </div>
              </>
            )}
          </section>
        }
      />
      {settings && <S3Options
        settings={settings} scenario={scenario} idle={idle} running={phase === "RUNNING"}
        busy={!!pending} rviz={rvizDraft ?? settings.rviz} change={setDraft}
        changeRviz={(display) => idle ? setDraft({ ...settings, rviz: display }) : setRvizDraft(display)}
        applyRviz={() => void command("apply-rviz")} />}
      <RecentArchives records={archives} />
      <LogPanel lines={state?.logs ?? []} />
      {state?.run_id && <p className="run-id">运行编号 <code>{state.run_id}</code></p>}
    </main>
  );
}

function App() {
  const [scenario, setScenario] = useState<ScenarioId>("s0");
  const [authenticated, setAuthenticated] = useState<boolean | null>(null);
  const [connectionError, setConnectionError] = useState(false);
  const [connection, setConnection] = useState("正在连接");
  const [overview, setOverview] = useState<(OverviewState & { remote_s0_start_allowed?: boolean }) | null>(null);
  const [showCatalog, setShowCatalog] = useState(false);
  const [showChassis, setShowChassis] = useState(false);
  const [showBag, setShowBag] = useState(false);
  const [showConflicts, setShowConflicts] = useState(false);
  const [estopNotice, setEstopNotice] = useState<string | null>(null);
  const receive = useSession((store) => store.receive);
  const expire = useRef(() => { receive(null); setOverview(null); setAuthenticated(false); }).current;

  useEffect(() => {
    document.title = BRAND_NAME;
    api<{ authenticated: boolean }>("auth/session").then((result) => {
      setAuthenticated(result.authenticated);
    }).catch(() => setConnectionError(true));
  }, []);

  // Keep WS + HTTP fallback session & overview sync alive across all scenarios and mobile screen locks.
  useEffect(() => {
    if (!authenticated) return;
    return followSession(receive, setConnection, expire, setOverview);
  }, [authenticated, receive, expire]);

  useEffect(() => {
    if (!authenticated) return;
    let live = true;
    let timer: number;
    async function pollOverview() {
      try {
        const snap = await api<OverviewState>("overview");
        if (live) setOverview(snap);
      } catch (err) {
        if (live && err instanceof ApiError && err.status === 401) expire();
        else if (live) setConnection("无法连接车端");
      }
      if (live) timer = window.setTimeout(pollOverview, 1200);
    }
    void pollOverview();
    return () => { live = false; window.clearTimeout(timer); };
  }, [authenticated, expire]);

  async function triggerGlobalEstop() {
    try {
      const res = await api<{ detail: string }>("estop", "POST");
      setEstopNotice(res.detail);
    } catch (err) {
      if (err instanceof ApiError && err.status === 401) expire();
      else setEstopNotice(errorText(err));
    }
  }

  useEffect(() => {
    if (!authenticated) return;
    function onKeyDown(event: KeyboardEvent) {
      if (event.code !== "Space" || event.repeat || event.ctrlKey || event.metaKey || event.altKey) return;
      const target = event.target as HTMLElement | null;
      if (target && (target.isContentEditable || ["INPUT", "TEXTAREA", "SELECT", "BUTTON"].includes(target.tagName))) {
        return;
      }
      event.preventDefault();
      void triggerGlobalEstop();
    }
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [authenticated]);

  async function handleLogout() {
    try {
      await api("auth/logout", "POST");
    } catch {
      // Ignore network errors during logout cleanup.
    }
    receive(null);
    setOverview(null);
    setAuthenticated(false);
    window.location.reload();
  }

  if (authenticated === null) {
    return (
      <main className="login-layout">
        <p role="status">{connectionError ? "无法连接控制台服务，请刷新重试。" : "正在连接控制台"}</p>
      </main>
    );
  }
  if (!authenticated) {
    return <Login onLogin={() => setAuthenticated(true)} />;
  }

  const activeInfo = overview?.active;
  const activeScenarioId = activeInfo?.scenario?.toLowerCase() as ScenarioId | undefined;
  const runningElsewhere = Boolean(activeScenarioId && activeScenarioId !== scenario);
  const bagRecording = overview?.bag.phase === "RECORDING";
  const disconnected = connection !== "实时连接";

  return (
    <>
      <header className="topbar">
        <div className="container topbar-inner">
          <div className="brand-group">
            <span className="brand-mark" aria-hidden="true"><i /><i /><i /></span>
            <span className="brand-title">{BRAND_NAME}</span>
            {overview?.lan_mode === "lan" && <span className="lan-pill">LAN HTTPS</span>}
            {activeInfo && (
              <span className={"active-pill " + (activeInfo.estopped ? "bad" : "")}>
                {activeInfo.scenario.toUpperCase()} · {activeInfo.estopped ? "急停已锁存" : activeInfo.phase}
              </span>
            )}
          </div>
          <div className="topbar-tools">
            <span className="connection">
              <i className={!disconnected ? "green" : ""} />{connection}
            </span>
            {disconnected && (
              <button type="button" className="compact-btn" onClick={triggerImmediateReconnect}>重连</button>
            )}
            <button type="button" className={"compact-btn " + (showCatalog ? "primary" : "")}
              onClick={() => setShowCatalog((v) => !v)}>
              项目清单
            </button>
            <button type="button"
              className={"compact-btn " + (showChassis ? "primary" : activeInfo?.motion_allowed ? "running-tab" : "")}
              onClick={() => setShowChassis((v) => !v)}>
              {activeInfo?.motion_allowed ? "底盘遥控 · 已解锁" : "底盘遥控"}
            </button>
            <button type="button" className={"compact-btn " + (bagRecording ? "primary" : "")}
              onClick={() => setShowBag((v) => !v)}>
              {bagRecording ? "录包中" : "Rosbag 录制"}
              {overview?.bag.low_space_warning ? " (低空间!)" : ""}
            </button>
            <button type="button" className="compact-btn" onClick={() => setShowConflicts(true)}>
              冲突接管
            </button>
            <button type="button" className="danger estop-btn" onClick={() => void triggerGlobalEstop()}
              title="快捷键 Space（不替代车体物理急停拍钮）">
              全局急停 (Space)
            </button>
            <button type="button" className="compact-btn" onClick={() => void handleLogout()}>退出</button>
          </div>
        </div>
      </header>

      {estopNotice && (
        <div className="container banner-wrap">
          <div className="notice bad inline-banner" role="alert">
            <span>{estopNotice}（提醒：网页软件急停不替代车体物理急停拍钮）</span>
            <button type="button" className="compact-btn" onClick={() => setEstopNotice(null)}>知道了</button>
          </div>
        </div>
      )}

      {runningElsewhere && activeScenarioId && (
        <div className="container banner-wrap">
          <div className="notice good inline-banner" role="status">
            <span>
              运行提醒：当前车端正在运行 <strong>{scenarioFullNames[activeScenarioId] ?? activeScenarioId.toUpperCase()}</strong>（状态：{activeInfo?.phase}），多端访问共享同一互斥会话。
            </span>
            <button type="button" className="primary compact-btn" onClick={() => setScenario(activeScenarioId)}>
              切换到运行项目
            </button>
          </div>
        </div>
      )}

      <PendingResults expired={expire} />

      <div className="container nav-tabs-wrap">
        <nav className="nav-tabs" aria-label="场景选择">
          {scenarioTabs.map(({ id, label }) => (
            <button key={id} aria-pressed={id === scenario}
              className={(id === scenario ? "primary " : "") + (activeScenarioId === id && id !== scenario ? "running-tab" : "")}
              onClick={() => setScenario(id)}>
              {label}
            </button>
          ))}
        </nav>
      </div>

      {showCatalog && (
        <div className="container drawer-wrap">
          <ProjectCatalog
            currentScenario={scenario}
            activeScenario={activeScenarioId ?? null}
            expired={expire}
            onSelect={setScenario}
            onClose={() => setShowCatalog(false)}
          />
        </div>
      )}

      {showChassis && (
        <div className="container drawer-wrap">
          <ChassisControl
            endpoint="chassis/teleop"
            runId={activeInfo?.run_id ?? null}
            phase={activeInfo?.phase ?? null}
            scenarioLabel={activeScenarioId ? (scenarioFullNames[activeScenarioId] ?? activeScenarioId.toUpperCase()) : "未启动"}
            safety={activeInfo ? {
              ready: activeInfo.safety_ready,
              estopped: activeInfo.estopped,
              motion_allowed: activeInfo.motion_allowed,
              lease_active: activeInfo.lease_active,
              linear_cmd: activeInfo.linear_cmd,
              angular_cmd: activeInfo.angular_cmd,
              max_linear: activeInfo.max_linear,
              max_angular: activeInfo.max_angular,
            } : null}
            hasChassis={Boolean(activeInfo?.has_chassis)}
            driveWindow={Boolean(overview?.drive_window)}
            motionWindow={Boolean(overview?.motion_window)}
            motionWindowArmed={Boolean(overview?.motion_window_armed)}
            localOperator={overview?.local_operator !== false}
            remoteS0StartAllowed={Boolean(overview?.remote_s0_start_allowed)}
            remoteMotionAllowed={Boolean(overview?.remote_chassis_motion_allowed)}
            expired={expire}
            onEstop={() => void triggerGlobalEstop()}
            onJumpScenario={setScenario}
            onQuickStart={async (enableMotion, vLim, wLim) => {
              await api("hardware/start", "POST", {
                scenario: "s0",
                modules: ["scout"],
                confirm_drive: true,
                enable_motion: enableMotion,
                max_linear: Math.min(0.5, Math.max(0.05, Math.max(vLim, 0.35))),
                max_angular: Math.min(1.0, Math.max(0.1, Math.max(wLim, 0.80))),
              });
              setScenario("s0");
            }}
            onClose={() => setShowChassis(false)}
          />
        </div>
      )}

      {showBag && (
        <div className="container drawer-wrap">
          <BagRecorderPanel scenario={scenario} expired={expire} onClose={() => setShowBag(false)} />
        </div>
      )}

      {showConflicts && (
        <ConflictModal
          expired={expire}
          onClose={() => setShowConflicts(false)}
          localOperator={overview?.local_operator !== false}
        />
      )}

      {scenario === "s3" && <Dashboard expired={expire} />}
      {scenario === "s7" && (
        <FastLivo expired={expire} renderLogs={(lines) => <LogPanel lines={lines} />} />
      )}
      {(scenario === "s0" || scenario === "s1") && (
        <Hardware key={scenario} scenario={scenario} expired={expire}
          renderLogs={(lines) => <LogPanel lines={lines} />} />
      )}
      {(scenario === "s2" || scenario === "s4") && (
        <NavSlam key={scenario} scenario={scenario} expired={expire}
          renderLogs={(lines) => <LogPanel lines={lines} />} />
      )}
      {(scenario === "s5" || scenario === "s6") && (
        <Vision key={scenario} scenario={scenario} expired={expire}
          renderLogs={(lines) => <LogPanel lines={lines} />} />
      )}
    </>
  );
}

createRoot(document.getElementById("root")!).render(<App />);
