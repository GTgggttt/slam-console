import { useEffect, useState } from "react";
import { ChassisControl, ChassisSafetyState } from "./ChassisControl";
import { LidarNicHint } from "./LidarNicHint";
import { ResizableSplit, RuntimeParamStrip } from "./ResizablePanels";
import { RecentArchives } from "./S3Options";
import { api, ApiError, ArchiveRecord, LogLine, RunPhase, SaveStatus, TopicState } from "./session";

type NavScenario = "s2" | "s4";

interface Map2DItem {
  name: string;
  yaml_path: string;
  rel_path: string;
  pgm_path: string;
  resolution: number;
  size: [number, number];
}

interface NavSlamState {
  scenario: NavScenario;
  phase: RunPhase;
  step: string | null;
  run_id: string | null;
  error: string | null;
  map_path: string | null;
  manifest_path: string | null;
  save_status: SaveStatus;
  topics: Record<string, TopicState>;
  tf: boolean;
  rviz: boolean;
  can_protocol: string | null;
  safety: ChassisSafetyState;
  nav_status: { code: number | null; text: string; goal_id: string } | null;
  last_goal: { x: number; y: number; yaw: number } | null;
  drive_window: boolean;
  motion_window?: boolean;
  motion_allowed?: boolean;
  nav_motion_window: boolean;
  settings?: Record<string, unknown>;
  logs: LogLine[];
  log_directory: string;
}

const phaseLabels: Record<RunPhase, string> = {
  IDLE: "待命", PREFLIGHT: "预检中", STARTING: "启动中",
  RUNNING: "运行中", STOPPING_SAVING: "正在停止", ERROR: "异常",
};

const stepLabels: Record<string, string> = {
  preflight: "硬件与目录预检", master: "ROS Master", probe: "状态探针",
  safety: "车端速度仲裁器", scout: "Scout 底盘驱动", lidar: "Helios 雷达",
  slam: "Cartographer 2D", navigation: "AMCL + move_base",
  saving: "生成 pbstream 与待保存地图", stopping: "停止本轮进程",
};

export function NavSlam({ scenario, expired, renderLogs }: {
  scenario: NavScenario;
  expired: () => void;
  renderLogs: (lines: LogLine[]) => React.ReactNode;
}) {
  const [state, setState] = useState<NavSlamState | null>(null);
  const [maps, setMaps] = useState<Map2DItem[]>([]);
  const [archives, setArchives] = useState<ArchiveRecord[]>([]);
  const [driveWindow, setDriveWindow] = useState(false);
  const [motionWindow, setMotionWindow] = useState(false);
  const [motionWindowArmed, setMotionWindowArmed] = useState(false);
  const [localOperator, setLocalOperator] = useState(true);
  const [remoteMotionAllowed, setRemoteMotionAllowed] = useState(false);
  const [enableMotion, setEnableMotion] = useState(false);

  // S2 draft state
  const [useScout, setUseScout] = useState(false);
  const [resolution, setResolution] = useState(0.05);
  const [luaConfig] = useState<"rs_helios_16p_2d.lua">("rs_helios_16p_2d.lua");
  const [lidarZ, setLidarZ] = useState(0.5);
  const [lidarIface, setLidarIface] = useState("auto");
  const [lidarAddr, setLidarAddr] = useState("192.168.1.200");
  const [lidarHost, setLidarHost] = useState("192.168.1.102/24");
  const [saveOnStop, setSaveOnStop] = useState(true);
  const [outputDir, setOutputDir] = useState("");
  const [mapName, setMapName] = useState("");
  const [confirmDrive, setConfirmDrive] = useState(false);

  // S4 draft state
  const [mapFile, setMapFile] = useState("data/maps/occupancy/robot-123-lab/robot-123-lab.yaml");
  const [poseX, setPoseX] = useState(0);
  const [poseY, setPoseY] = useState(0);
  const [poseA, setPoseA] = useState(0);
  const [minHeight, setMinHeight] = useState(0.1);
  const [maxHeight, setMaxHeight] = useState(1.2);
  const [maxVelX, setMaxVelX] = useState(0.2);
  const [maxVelTheta, setMaxVelTheta] = useState(0.4);

  // S4 goal form
  const [goalX, setGoalX] = useState(1.0);
  const [goalY, setGoalY] = useState(0.0);
  const [goalYaw, setGoalYaw] = useState(0.0);

  const [paramsCollapsed, setParamsCollapsed] = useState(false);
  const [statusCollapsed, setStatusCollapsed] = useState(false);
  const [pending, setPending] = useState("");
  const [notice, setNotice] = useState<{ ok: boolean; detail: string } | null>(null);

  async function loadMapsAndArchives() {
    try {
      const [mapRes, archRes] = await Promise.all([
        api<{ maps: Map2DItem[] }>("maps/2d"),
        api<{ archives: ArchiveRecord[] }>("nav_slam/archives"),
      ]);
      setMaps(mapRes.maps);
      setArchives(archRes.archives);
      if (mapRes.maps.length > 0 && !mapRes.maps.some((m) => m.rel_path === mapFile || m.yaml_path === mapFile)) {
        setMapFile(mapRes.maps[0].rel_path);
      }
    } catch (err) {
      if (err instanceof ApiError && err.status === 401) expired();
    }
  }

  useEffect(() => {
    let live = true;
    let timer: number;
    async function poll() {
      try {
        const snap = await api<NavSlamState>("nav_slam/session");
        if (live) {
          setState(snap);
        }
      } catch (err) {
        if (live && err instanceof ApiError && err.status === 401) expired();
      }
      if (live) timer = window.setTimeout(poll, 450);
    }
    void poll();
    void api<{ drive_window: boolean; motion_window?: boolean; motion_window_armed?: boolean; local_operator?: boolean; remote_chassis_motion_allowed?: boolean }>("nav_slam/scenarios").then((res) => {
      if (live) {
        setDriveWindow(res.drive_window);
        setMotionWindow(Boolean(res.motion_window));
        setMotionWindowArmed(Boolean(res.motion_window_armed));
        setLocalOperator(res.local_operator !== false);
        setRemoteMotionAllowed(Boolean(res.remote_chassis_motion_allowed));
      }
    }).catch(() => undefined);
    void loadMapsAndArchives();
    return () => { live = false; window.clearTimeout(timer); };
  }, [expired, scenario]);

  useEffect(() => {
    if (state?.manifest_path) void loadMapsAndArchives();
  }, [state?.manifest_path]);

  const active = Boolean(state && state.phase !== "IDLE" && state.phase !== "ERROR");
  const forPage = state?.scenario === scenario ? state : null;
  const editable = Boolean(state) && !active && !pending;
  const effectiveDriveWindow = (driveWindow && localOperator) || remoteMotionAllowed;
  const effectiveMotionWindow = (motionWindow && localOperator) || remoteMotionAllowed;
  const needsDriveAuth = scenario === "s4" || useScout;
  const canStart = editable && (!needsDriveAuth || (effectiveDriveWindow && confirmDrive)) && (scenario !== "s4" || Boolean(mapFile.trim()));

  function buildPayload() {
    const output = { output_dir: outputDir.trim() || null, map_name: mapName.trim() || null };
    if (scenario === "s2") {
      return {
        use_scout: useScout,
        resolution,
        configuration_basename: luaConfig,
        lidar_z: lidarZ,
        lidar_interface: lidarIface,
        lidar_address: lidarAddr,
        lidar_host_cidr: lidarHost,
        save_on_stop: saveOnStop,
        confirm_drive: confirmDrive,
        enable_motion: Boolean(useScout && confirmDrive && effectiveMotionWindow && enableMotion),
        output,
      };
    }
    return {
      map_file: mapFile.trim(),
      initial_pose_x: poseX,
      initial_pose_y: poseY,
      initial_pose_a: poseA,
      lidar_z: lidarZ,
      min_height: minHeight,
      max_height: maxHeight,
      max_vel_x: maxVelX,
      max_vel_theta: maxVelTheta,
      lidar_interface: lidarIface,
      lidar_address: lidarAddr,
      lidar_host_cidr: lidarHost,
      confirm_drive: confirmDrive,
      enable_motion: Boolean(confirmDrive && effectiveMotionWindow && enableMotion),
      output,
    };
  }

  async function act(action: "preflight" | "start" | "stop" | "save_map" | "rviz" | "estop" | "reset" | "cancel_nav" | "goal") {
    if (pending) return;
    setPending(action);
    setNotice(null);
    try {
      if (action === "preflight") {
        setNotice(await api(`nav_slam/${scenario}/preflight`, "POST", buildPayload()));
      } else if (action === "start") {
        setState(await api<NavSlamState>(`nav_slam/${scenario}/start`, "POST", buildPayload()));
      } else if (action === "stop") {
        setState(await api<NavSlamState>("nav_slam/stop", "POST", { defer_save: true }));
      } else if (action === "save_map") {
        const snap = await api<NavSlamState>("nav_slam/s2/save_map", "POST");
        setState(snap);
        setNotice({ ok: true, detail: `已导出并归档栅格地图：${snap.map_path ?? ""}` });
        await loadMapsAndArchives();
      } else if (action === "rviz") {
        setState(await api<NavSlamState>("nav_slam/rviz/toggle", "POST"));
      } else if (action === "goal") {
        const snap = await api<NavSlamState>("nav_slam/s4/goal", "POST", {
          run_id: state?.run_id, x: goalX, y: goalY, yaw: goalYaw,
        });
        setState(snap);
        setNotice({ ok: true, detail: `已向 /move_base_simple/goal 发送目标 (${goalX}, ${goalY}, yaw=${goalYaw})` });
      } else {
        await api("nav_slam/control", "POST", { action, run_id: state?.run_id });
        if (action === "cancel_nav") {
          setNotice({ ok: true, detail: "已取消当前 move_base 导航目标并清空导航速度" });
        }
      }
    } catch (err) {
      if (err instanceof ApiError && err.status === 401) expired();
      else setNotice({ ok: false, detail: err instanceof Error ? err.message : "请求失败" });
    } finally {
      setPending("");
    }
  }

  return (
    <main className="container dashboard">
      <div className="headline">
        <div>
          <div className="eyebrow">
            <span>{scenario.toUpperCase()}</span>
            {scenario === "s2" ? "RS-Helios-16P / Cartographer 2D" : "Scout Mini / AMCL / move_base DWA"}
          </div>
          <h1>{scenario === "s2" ? "Cartographer 2D 建图与存图" : "Scout ROS 原生自主导航"}</h1>
        </div>
        <span role="status" className={"state state-" + (forPage?.phase ?? "IDLE")}>
          <i />{forPage ? phaseLabels[forPage.phase] : "待命"}
        </span>
      </div>

      {active && !forPage && (
        <p className="notice bad" role="alert">{state?.scenario.toUpperCase()} 会话正在运行，请先停止后再切换启动。</p>
      )}

      <div className="actions">
        <button disabled={!editable || (scenario === "s4" && !mapFile.trim())} onClick={() => void act("preflight")}>
          {pending === "preflight" ? "检查中" : "运行预检"}
        </button>
        <button className="primary" disabled={!canStart} onClick={() => void act("start")}>
          {scenario === "s2" ? "启动 2D 建图" : "启动自主导航"}
        </button>
        {scenario === "s2" && (
          <button disabled={forPage?.phase !== "RUNNING" || Boolean(pending)} onClick={() => void act("save_map")}>
            {pending === "save_map" ? "正在存图..." : "一键保存栅格地图"}
          </button>
        )}
        <button className="danger" disabled={!forPage || !active || forPage.phase === "STOPPING_SAVING" || Boolean(pending)}
          onClick={() => void act("stop")}>
          {scenario === "s2" && saveOnStop ? "结束运行并选择保存" : "结束运行"}
        </button>
        <button disabled={forPage?.phase !== "RUNNING" || Boolean(pending)} onClick={() => void act("rviz")}>
          {forPage?.rviz ? "关闭本机 RViz" : "打开本机 RViz"}
        </button>
        <span className="step">{forPage?.step ? stepLabels[forPage.step] ?? forPage.step : ""}</span>
      </div>

      {notice && <pre className={"notice " + (notice.ok ? "good" : "bad")} role="status">{notice.detail}</pre>}
      {forPage?.error && <p className="notice bad" role="alert">{forPage.error}</p>}
      {forPage?.manifest_path && forPage.save_status === "saved" && (
        <div className="notice good" role="status">
          <strong>{scenario === "s2" ? "2D 栅格地图与 pbstream 已归档（可直接用于 S4 导航）" : "S4 导航运行清单已归档"}</strong>
          {forPage.map_path && <code>{forPage.map_path}</code>}
          <code>{forPage.manifest_path}</code>
        </div>
      )}

      <ResizableSplit
        id={`nav-${scenario}`}
        leftCollapsed={paramsCollapsed}
        rightCollapsed={statusCollapsed}
        left={
          <section className="panel hardware">
            <div className="section-heading">
              <h2>{scenario === "s2" ? "S2 建图与保存参数" : "S4 地图、位姿与 DWA 限速"}</h2>
              <button type="button" className="compact-btn" onClick={() => setParamsCollapsed((v) => !v)}>
                {paramsCollapsed ? "展开参数" : "折叠参数"}
              </button>
            </div>
            <RuntimeParamStrip
              running={Boolean(forPage && active)}
              items={(() => {
                const rs = Boolean(forPage && active) ? forPage?.settings : undefined;
                if (scenario === "s2") {
                  const resVal = typeof rs?.resolution === "number" ? rs.resolution : resolution;
                  const lzVal = typeof rs?.lidar_z === "number" ? rs.lidar_z : lidarZ;
                  const nicVal = typeof rs?.lidar_interface === "string" ? rs.lidar_interface : lidarIface;
                  const scoutVal = typeof rs?.use_scout === "boolean" ? rs.use_scout : useScout;
                  const motVal = typeof rs?.enable_motion === "boolean" ? rs.enable_motion : enableMotion;
                  return [
                    ["分辨率", `${resVal}m`],
                    ["雷达高度", `${lzVal}m`],
                    ["雷达网卡", nicVal],
                    ["底盘", scoutVal ? (motVal ? "Scout 已解锁" : "Scout 静态") : "仅雷达"],
                  ];
                }
                const mfVal = typeof rs?.map_file === "string" ? rs.map_file : mapFile;
                const pxVal = typeof rs?.initial_pose_x === "number" ? rs.initial_pose_x : poseX;
                const pyVal = typeof rs?.initial_pose_y === "number" ? rs.initial_pose_y : poseY;
                const paVal = typeof rs?.initial_pose_a === "number" ? rs.initial_pose_a : poseA;
                const vxVal = typeof rs?.max_vel_x === "number" ? rs.max_vel_x : maxVelX;
                const vtVal = typeof rs?.max_vel_theta === "number" ? rs.max_vel_theta : maxVelTheta;
                const minHVal = typeof rs?.min_height === "number" ? rs.min_height : minHeight;
                const maxHVal = typeof rs?.max_height === "number" ? rs.max_height : maxHeight;
                return [
                  ["地图", mfVal.split("/").pop() || mfVal],
                  ["初始位姿", `(${pxVal}, ${pyVal}, ${paVal})`],
                  ["DWA 限速", `${vxVal}m/s · ${vtVal}rad/s`],
                  ["激光高度", `${minHVal}~${maxHVal}m`],
                ];
              })()}
            />
            {!paramsCollapsed && (
              <div className="option-body">
            {scenario === "s2" ? (
              <div className="settings">
                <label className="field">栅格分辨率 (m)
                  <select value={resolution} disabled={!editable} onChange={(e) => setResolution(Number(e.target.value))}>
                    <option value={0.02}>0.02 m（精细）</option>
                    <option value={0.05}>0.05 m（标准默认）</option>
                    <option value={0.1}>0.10 m（大场景）</option>
                  </select>
                </label>
                <label className="field">Lua 配置档
                  <select value={luaConfig} disabled>
                    <option value="rs_helios_16p_2d.lua">rs_helios_16p_2d.lua</option>
                  </select>
                </label>
                <label className="field">雷达高度 lidar_z (m)
                  <input type="number" step={0.01} min={0.05} max={2} value={lidarZ}
                    disabled={!editable} onChange={(e) => setLidarZ(Number(e.target.value))} />
                </label>
                <label className="field">雷达网卡
                  <input value={lidarIface} disabled={!editable} onChange={(e) => setLidarIface(e.target.value)} />
                  <LidarNicHint value={lidarIface} />
                </label>
                <label className="field">雷达 IP
                  <input value={lidarAddr} disabled={!editable} onChange={(e) => setLidarAddr(e.target.value)} />
                </label>
                <label className="field">本机 IP / 前缀
                  <input value={lidarHost} disabled={!editable} onChange={(e) => setLidarHost(e.target.value)} />
                </label>
                <label className="field">保存目录（默认 data/maps/cartographer）
                  <input placeholder="data/maps/cartographer" value={outputDir}
                    disabled={!editable} onChange={(e) => setOutputDir(e.target.value)} />
                </label>
                <label className="field">地图名 / 实验名
                  <input placeholder="可选，自动附加运行编号防覆盖" maxLength={48} value={mapName}
                    disabled={!editable} onChange={(e) => setMapName(e.target.value)} />
                </label>
                <label className="check-field wide">
                  <input type="checkbox" checked={saveOnStop} disabled={!editable}
                    onChange={(e) => setSaveOnStop(e.target.checked)} />
                  结束时生成最终地图，停止后由我决定是否保存
                </label>
                <label className="check-field wide">
                  <input type="checkbox" checked={useScout} disabled={!editable}
                    onChange={(e) => setUseScout(e.target.checked)} />
                  同步拉起真实 Scout 底盘（强制 simulated_robot:=false、pub_tf:=false，经车端零速保护出口）
                </label>
                {useScout && (
                  <>
                    <p className="muted wide">
                      {!localOperator ? (remoteMotionAllowed ? "车端已开启远程底盘全流程控制（--allow-remote-chassis-motion），可直接远程启动并解锁人工移动底盘。" : "当前为局域网远程连接：需在车端 https://127.0.0.1:8443 本机启动，或车端加 --allow-remote-chassis-motion 开启远程底盘控制（也可取消勾选仅用雷达建图）。") : effectiveDriveWindow ? "车端已开启静态窗口授权。" : "未开启 CONSOLE_SCOUT_STATIC_WINDOW=1，无法拉起真实 Scout 驱动（可取消勾选仅用雷达建图）。"}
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
                      解锁底盘人工移动（建图时可在控制台与受信手机设定速度与方向推动底盘）
                    </label>
                  </>
                )}
              </div>
            ) : (
              <div className="settings">
                <div className="field wide">
                  <div className="inline-tools" style={{ justifyContent: "space-between" }}>
                    <span>选择 2D 栅格地图（data/maps 与 S2 归档自动扫描）</span>
                    <button type="button" className="compact-btn" disabled={!editable} onClick={() => void loadMapsAndArchives()}>刷新列表</button>
                  </div>
                  <select value={mapFile} disabled={!editable} onChange={(e) => setMapFile(e.target.value)}>
                    {maps.length === 0 && <option value={mapFile}>{mapFile}（未扫描到可用地图）</option>}
                    {maps.map((m) => (
                      <option key={m.yaml_path} value={m.rel_path}>
                        {m.name} ({m.resolution}m · {m.size[0]}×{m.size[1]} · {m.rel_path})
                      </option>
                    ))}
                  </select>
                </div>
                <label className="field wide">地图 YAML 相对路径（允许 data/ 内）
                  <input value={mapFile} disabled={!editable} onChange={(e) => setMapFile(e.target.value)} />
                </label>
                <label className="field">初始位姿 X (m)
                  <input type="number" step={0.05} value={poseX} disabled={!editable} onChange={(e) => setPoseX(Number(e.target.value))} />
                </label>
                <label className="field">初始位姿 Y (m)
                  <input type="number" step={0.05} value={poseY} disabled={!editable} onChange={(e) => setPoseY(Number(e.target.value))} />
                </label>
                <label className="field">初始朝向 initial_pose_a (rad)
                  <input type="number" step={0.05} min={-3.142} max={3.142} value={poseA}
                    disabled={!editable} onChange={(e) => setPoseA(Number(e.target.value))} />
                </label>
                <label className="field">雷达高度 lidar_z (m)
                  <input type="number" step={0.01} min={0.05} max={2} value={lidarZ}
                    disabled={!editable} onChange={(e) => setLidarZ(Number(e.target.value))} />
                </label>
                <label className="field">点云转激光最低高度 min_height (m)
                  <input type="number" step={0.05} value={minHeight} disabled={!editable} onChange={(e) => setMinHeight(Number(e.target.value))} />
                </label>
                <label className="field">点云转激光最高高度 max_height (m)
                  <input type="number" step={0.05} value={maxHeight} disabled={!editable} onChange={(e) => setMaxHeight(Number(e.target.value))} />
                </label>
                <label className="field">DWA 最大线速度 max_vel_x (m/s)
                  <input type="number" step={0.02} min={0.05} max={0.8} value={maxVelX}
                    disabled={!editable} onChange={(e) => setMaxVelX(Number(e.target.value))} />
                </label>
                <label className="field">DWA 最大角速度 max_vel_theta (rad/s)
                  <input type="number" step={0.05} min={0.1} max={1.5} value={maxVelTheta}
                    disabled={!editable} onChange={(e) => setMaxVelTheta(Number(e.target.value))} />
                </label>
                <label className="field">清单保存目录
                  <input placeholder="data/logs/navigation" value={outputDir}
                    disabled={!editable} onChange={(e) => setOutputDir(e.target.value)} />
                </label>
                <label className="field">实验名
                  <input placeholder="可选" maxLength={48} value={mapName}
                    disabled={!editable} onChange={(e) => setMapName(e.target.value)} />
                </label>
                <p className="muted wide">
                  安全通路与运动禁控：<code>move_base</code> 速度强制重映射至 <code>drive_worker</code> 私有通道，禁止直连 <code>/cmd_vel</code>。因独立下游 ≤300 ms 硬件失联兜底尚未验证，S4 与手动遥控一致固定零速输出（保留静态定位、规划与目标/取消联调，环境变量不可单独解锁实车运动）。
                  {!localOperator ? (remoteMotionAllowed ? " 车端已开启远程底盘全流程控制，可直接远程启动并解锁人工遥控（急停复位仍限车端 https://127.0.0.1:8443）。" : " 当前为局域网远程连接：需在车端 https://127.0.0.1:8443 启动，或车端加 --allow-remote-chassis-motion 开启远程控制。") : effectiveDriveWindow ? " 车端底盘静态窗口已开启。" : " 车端未开启 CONSOLE_SCOUT_STATIC_WINDOW=1，禁止启动真实底盘。"}
                </p>
                <label className="check-field wide">
                  <input type="checkbox" checked={confirmDrive} disabled={!editable || !effectiveDriveWindow}
                    onChange={(e) => {
                      setConfirmDrive(e.target.checked);
                      if (!e.target.checked) setEnableMotion(false);
                    }} />
                  确认连接 can0 启动真实 Scout 驱动（move_base 自主速度保持 0 m/s）
                </label>
                <label className="check-field wide">
                  <input type="checkbox" checked={enableMotion}
                    disabled={!editable || !confirmDrive || !effectiveMotionWindow}
                    onChange={(e) => setEnableMotion(e.target.checked)} />
                  解锁人工底盘遥控（需 CONSOLE_SCOUT_MOTION_WINDOW=1，允许控制台与受信手机按住/定时移动底盘）
                </label>
              </div>
            )}
              </div>
            )}
          </section>
        }
        right={
          <section className="panel stream">
            <div className="section-heading">
              <h2>实时数据流、TF 与安全控制</h2>
              <button type="button" className="compact-btn" onClick={() => setStatusCollapsed((v) => !v)}>
                {statusCollapsed ? "展开状态" : "折叠状态"}
              </button>
            </div>
            {!statusCollapsed && (
              <>
                <table>
            <thead><tr><th>话题 / 状态项</th><th>频率 / 详情</th><th>状态</th></tr></thead>
            <tbody>
              {Object.entries(forPage?.topics ?? {}).map(([topic, metric]) => (
                <tr key={topic}>
                  <th scope="row"><code>{topic}</code></th>
                  <td>
                    {topic === "/map"
                      ? (metric.size ? `${metric.size[0]}×${metric.size[1]} (${metric.count} 帧)` : `${metric.count} 帧`)
                      : (metric.hz == null ? "—" : `${metric.hz.toFixed(1)} Hz`)}
                  </td>
                  <td>
                    <span className="health">
                      <i className={metric.ready ? "green" : ""} />{metric.ready ? "就绪" : "待就绪"}
                    </span>
                  </td>
                </tr>
              ))}
              <tr>
                <th scope="row">TF <code>map → base_link</code></th>
                <td>坐标系连通</td>
                <td><span className="health"><i className={forPage?.tf ? "green" : ""} />{forPage?.tf ? "连通" : "待就绪"}</span></td>
              </tr>
              {(scenario === "s4" || useScout) && (
                <>
                  <tr>
                    <th scope="row">Scout CAN 反馈</th>
                    <td>{forPage?.can_protocol?.toUpperCase() ?? "—"}</td>
                    <td>{forPage?.safety.estopped ? "急停锁存" : forPage?.safety.ready ? (forPage.safety.motion_allowed ? "人工遥控已解锁（250 ms 看门狗）" : "零速出口就绪（运动禁控）") : "—"}</td>
                  </tr>
                </>
              )}
              {scenario === "s4" && (
                <tr>
                  <th scope="row">move_base 目标诊断</th>
                  <td colSpan={2}>
                    {forPage?.nav_status?.text || "尚无活动导航目标"}
                    {forPage?.last_goal && ` · 最近下发 (${forPage.last_goal.x}, ${forPage.last_goal.y}, yaw=${forPage.last_goal.yaw})`}
                  </td>
                </tr>
              )}
            </tbody>
          </table>

          {scenario === "s4" && (
            <div className="option-body" style={{ borderTop: "1px solid var(--border)" }}>
              <h3 style={{ margin: "0 0 10px", fontSize: 14 }}>导航目标下发与取消（经安全速度仲裁）</h3>
              <div className="settings">
                <label className="field">目标 X (m, map)
                  <input type="number" step={0.1} value={goalX}
                    disabled={forPage?.phase !== "RUNNING" || Boolean(pending)}
                    onChange={(e) => setGoalX(Number(e.target.value))} />
                </label>
                <label className="field">目标 Y (m, map)
                  <input type="number" step={0.1} value={goalY}
                    disabled={forPage?.phase !== "RUNNING" || Boolean(pending)}
                    onChange={(e) => setGoalY(Number(e.target.value))} />
                </label>
                <label className="field">目标朝向 yaw (rad)
                  <input type="number" step={0.1} min={-3.142} max={3.142} value={goalYaw}
                    disabled={forPage?.phase !== "RUNNING" || Boolean(pending)}
                    onChange={(e) => setGoalYaw(Number(e.target.value))} />
                </label>
              </div>
              <div className="actions" style={{ marginBottom: 0 }}>
                <button type="button" className="primary"
                  disabled={forPage?.phase !== "RUNNING" || Boolean(forPage?.safety.estopped) || Boolean(pending)}
                  onClick={() => void act("goal")}>
                  下发导航目标
                </button>
                <button type="button" disabled={forPage?.phase !== "RUNNING" || Boolean(pending)}
                  onClick={() => void act("cancel_nav")}>
                  取消当前目标
                </button>
                <button type="button" className="danger" disabled={!forPage?.safety.ready || Boolean(pending)}
                  onClick={() => void act("estop")}>
                  软件急停
                </button>
                <button type="button" disabled={!forPage?.safety.estopped || forPage?.phase !== "RUNNING" || Boolean(pending)}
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

      {(scenario === "s4" || useScout) && (
        <ChassisControl
          endpoint="nav_slam/teleop"
          runId={forPage?.run_id ?? null}
          phase={forPage?.phase ?? null}
          scenarioLabel={scenario === "s2" ? "S2 · Cartographer 2D + Scout" : "S4 · Scout 导航联调"}
          safety={forPage?.safety ?? null}
          hasChassis={Boolean(forPage && (scenario === "s4" || useScout))}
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
