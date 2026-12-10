import { useEffect, useState } from "react";
import { LidarNicHint } from "./LidarNicHint";
import { ResizableSplit, RuntimeParamStrip } from "./ResizablePanels";
import { RecentArchives } from "./S3Options";
import {
  api, ApiError, ArchiveRecord, LogLine, OutputSettings,
  RunPhase, SaveStatus, TopicState,
} from "./session";

interface S7Settings {
  imu_port: string;
  imu_baudrate: number;
  lidar_interface: string;
  lidar_address: string;
  lidar_host_cidr: string;
  voxel_size: number;
  filter_size_surf: number;
  point_filter_num: number;
  blind: number;
  filter_size_pcd: number;
  save_pcd: boolean;
  save_pose: boolean;
  output: OutputSettings;
}

interface LivoState {
  scenario: "s7";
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
  logs: LogLine[];
  settings: S7Settings;
  log_directory: string;
}

interface LivoScenarioMeta {
  default_output_dir: string;
  allowed_output_roots: string[];
}

const phaseLabels: Record<RunPhase, string> = {
  IDLE: "待命",
  PREFLIGHT: "预检中",
  STARTING: "启动中",
  RUNNING: "建图中",
  STOPPING_SAVING: "正在结束运行",
  ERROR: "异常",
};

const stepLabels: Record<string, string> = {
  preflight: "硬件与配置预检",
  lidar: "启动雷达 (原生 XYZIRT)",
  imu: "启动 HI12H3 IMU",
  mapping: "启动 FAST-LIVO2 纯 LIO",
  stopping: "正在停止节点",
  saving: "等待 all_raw_points.pcd 落盘",
  archiving: "校验并暂存产物",
};

const livoStreams = [
  ["/rslidar_points", "原生雷达点云"],
  ["/imu/data", "HI12H3 IMU"],
  ["/fast_livo2/odometry", "LIO 里程计"],
  ["/fast_livo2/cloud_registered", "配准点云"],
] as const;

const hwFields = [
  ["imu_port", "IMU 串口"],
  ["imu_baudrate", "波特率"],
  ["lidar_interface", "雷达网卡"],
  ["lidar_address", "雷达 IP"],
  ["lidar_host_cidr", "本机 IP / 前缀"],
] as const;

const lioNumericFields: {
  key: "voxel_size" | "filter_size_surf" | "point_filter_num" | "blind" | "filter_size_pcd";
  label: string;
  min: number;
  max: number;
  step: number;
}[] = [
  { key: "voxel_size", label: "体素地图尺寸 (m)", min: 0.05, max: 1.5, step: 0.05 },
  { key: "filter_size_surf", label: "平面滤波体素 (m)", min: 0.05, max: 1.0, step: 0.01 },
  { key: "point_filter_num", label: "点云抽稀步长", min: 1, max: 8, step: 1 },
  { key: "blind", label: "近距盲区 (m)", min: 0.05, max: 5.0, step: 0.05 },
  { key: "filter_size_pcd", label: "保存 PCD 体素 (m)", min: 0.05, max: 1.0, step: 0.01 },
];

export function FastLivo({ expired, renderLogs }: {
  expired: () => void;
  renderLogs: (lines: LogLine[]) => React.ReactNode;
}) {
  const [state, setState] = useState<LivoState | null>(null);
  const [draft, setDraft] = useState<S7Settings | null>(null);
  const [meta, setMeta] = useState<LivoScenarioMeta | null>(null);
  const [archives, setArchives] = useState<ArchiveRecord[]>([]);
  const [hwCollapsed, setHwCollapsed] = useState(false);
  const [streamsCollapsed, setStreamsCollapsed] = useState(false);
  const [lioCollapsed, setLioCollapsed] = useState(false);
  const [archiveOptsCollapsed, setArchiveOptsCollapsed] = useState(false);
  const [pending, setPending] = useState("");
  const [notice, setNotice] = useState<{ ok: boolean; detail: string } | null>(null);

  useEffect(() => {
    api<LivoScenarioMeta>("livo/scenario").then(setMeta).catch((err: unknown) => {
      if (err instanceof ApiError && err.status === 401) expired();
    });
  }, [expired]);

  useEffect(() => {
    let live = true;
    let timer: number;
    async function poll() {
      try {
        const snap = await api<LivoState>("livo/session");
        if (live) setState(snap);
      } catch (err) {
        if (live && err instanceof ApiError && err.status === 401) expired();
      }
      if (live) timer = window.setTimeout(poll, 450);
    }
    void poll();
    return () => { live = false; window.clearTimeout(timer); };
  }, [expired]);

  useEffect(() => {
    let live = true;
    api<{ archives: ArchiveRecord[] }>("livo/archives").then((res) => {
      if (live) setArchives(res.archives);
    }).catch((err: unknown) => {
      if (live && err instanceof ApiError && err.status === 401) expired();
    });
    return () => { live = false; };
  }, [expired, state?.manifest_path]);

  const phase = state?.phase ?? "IDLE";
  const idle = phase === "IDLE" || phase === "ERROR";
  const settings = (idle ? draft : null) ?? state?.settings ?? null;
  const stoppable = Boolean(state && !idle && phase !== "STOPPING_SAVING");

  async function command(action: "preflight" | "start" | "stop" | "rviz") {
    if (!settings || pending) return;
    setPending(action);
    setNotice(null);
    try {
      if (action === "preflight") {
        setNotice(await api<{ ok: boolean; detail: string }>("livo/preflight", "POST", settings));
      } else if (action === "start") {
        const next = await api<LivoState>("livo/start", "POST", settings);
        setState(next);
        setDraft(null);
      } else if (action === "stop") {
        setState(await api<LivoState>("livo/stop", "POST", { defer_save: true }));
      } else {
        setState(await api<LivoState>("livo/rviz/toggle", "POST"));
      }
    } catch (err) {
      if (err instanceof ApiError && err.status === 401) expired();
      else setNotice({ ok: false, detail: err instanceof Error ? err.message : "FAST-LIVO2 请求失败" });
    } finally {
      setPending("");
    }
  }

  return (
    <main className="container dashboard">
      <div className="headline">
        <div>
          <div className="eyebrow"><span>S7</span> RS-Helios-16P / HI12H3 · 原生 /rslidar_points</div>
          <h1>FAST-LIVO2 纯 LIO 建图</h1>
        </div>
        <span role="status" className={"state state-" + phase}>
          <i />{state ? phaseLabels[phase] : "等待状态"}
        </span>
      </div>

      <p className="notice" role="note" style={{ marginBottom: 14 }}>
        当前开放已验证的 <strong>纯激光惯性模式（<code>visual_enabled=false</code>，<code>img_en=0</code>）</strong>，直读原生 <code>/rslidar_points</code>，无需点云适配节点；视觉融合（LIVO）因外参临时与曝光同步未闭合，保留在「项目清单」扩展项中暂不直跑。
      </p>

      <div className="actions primary-action-bar">
        <button type="button" className="primary" disabled={!idle || !settings || Boolean(pending)}
          onClick={() => void command("start")}>启动纯 LIO 建图</button>
        <button type="button" className="danger" disabled={!stoppable || Boolean(pending)}
          onClick={() => void command("stop")}>结束运行并选择保存</button>
        <button type="button" disabled={phase !== "RUNNING" || Boolean(pending)}
          onClick={() => void command("rviz")}>
          {state?.rviz ? "关闭本机 RViz" : "打开本机 RViz"}
        </button>
        <span className="step">{state?.step ? stepLabels[state.step] ?? state.step : ""}</span>
      </div>

      {state?.error && <p className="notice bad" role="alert">{state.error}</p>}
      {state?.manifest_path && (
        <div className="notice good" role="status">
          <strong>{state.save_status === "skipped" ? "已归档轨迹/运行清单（本轮关闭 PCD）" : "FAST-LIVO2 点云与清单已归档"}</strong>
          {state.map_path && <code>{state.map_path}</code>}
          <code>{state.manifest_path}</code>
        </div>
      )}

      <ResizableSplit
        id="s7-main"
        leftCollapsed={hwCollapsed}
        rightCollapsed={streamsCollapsed}
        left={
          <section className="panel hardware">
            <div className="section-heading">
              <h2>雷达与 IMU 接入配置</h2>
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
              <form onSubmit={(e) => { e.preventDefault(); void command("preflight"); }}>
                <div className="settings">
                  {settings && hwFields.map(([key, label]) => (
                    <label key={key} className={"field " + (key === "imu_port" ? "wide" : "")}>{label}
                      <input
                        value={settings[key]}
                        disabled={!idle || Boolean(pending)}
                        type={key === "imu_baudrate" ? "number" : "text"}
                        onChange={(e) => setDraft({
                          ...settings,
                          [key]: key === "imu_baudrate" ? Number(e.target.value) : e.target.value,
                        })}
                      />
                      {key === "lidar_interface" && <LidarNicHint value={String(settings[key])} />}
                    </label>
                  ))}
                </div>
                <button type="submit" disabled={!idle || !settings || Boolean(pending)}>
                  {pending === "preflight" ? "检查中..." : "运行预检"}
                </button>
              </form>
            )}
            {notice && <pre className={"notice " + (notice.ok ? "good" : "bad")} role="status">{notice.detail}</pre>}
          </section>
        }
        right={
          <section className="panel stream">
            <div className="section-heading">
              <h2>FAST-LIVO2 独立就绪监控</h2>
              <button type="button" className="compact-btn" onClick={() => setStreamsCollapsed((v) => !v)}>
                {streamsCollapsed ? "展开状态" : "折叠状态"}
              </button>
            </div>
            {!streamsCollapsed && (
              <>
                <table>
                  <thead><tr><th>话题</th><th>频率</th><th>状态</th></tr></thead>
                  <tbody>
                    {livoStreams.map(([topic, label]) => {
                      const metric = state?.topics[topic];
                      return (
                        <tr key={topic}>
                          <th scope="row">{label}<code>{topic}</code></th>
                          <td>{metric?.hz == null ? "—" : metric.hz.toFixed(1) + " Hz"}</td>
                          <td>
                            <span className="health">
                              <i className={metric?.ready ? "green" : ""} />
                              {metric?.ready ? "就绪" : "待就绪"}
                            </span>
                          </td>
                        </tr>
                      );
                    })}
                  </tbody>
                </table>
                <div className="tf">
                  <span>TF <code>camera_init → aft_mapped</code></span>
                  <span className="health">
                    <i className={state?.tf ? "green" : ""} />
                    {state?.tf ? "连通" : "待就绪"}
                  </span>
                </div>
              </>
            )}
          </section>
        }
      />

      {settings && (
        <div className="options-grid">
          <section className="panel option-panel">
            <div className="section-heading">
              <h2>纯 LIO 体素与滤波参数</h2>
              <div className="inline-tools">
                <span>{idle ? "下次启动生效" : "本轮生效"}</span>
                <button type="button" className="compact-btn" onClick={() => setLioCollapsed((v) => !v)}>
                  {lioCollapsed ? "展开" : "折叠"}
                </button>
              </div>
            </div>
            <RuntimeParamStrip
              running={!idle}
              items={[
                ["体素", `${settings.voxel_size}m`],
                ["平面滤波", `${settings.filter_size_surf}m`],
                ["抽稀", `${settings.point_filter_num}`],
                ["盲区", `${settings.blind}m`],
                ["PCD 体素", `${settings.filter_size_pcd}m`],
              ]}
            />
            {!lioCollapsed && (
              <div className="option-body">
                <div className="settings">
                  {lioNumericFields.map(({ key, label, min, max, step }) => (
                    <label className="field" key={key}>{label}
                      <input
                        type="number" min={min} max={max} step={step}
                        value={settings[key]}
                        disabled={!idle || Boolean(pending)}
                        onChange={(e) => setDraft({ ...settings, [key]: Number(e.target.value) })}
                      />
                    </label>
                  ))}
                </div>
              </div>
            )}
          </section>

          <section className="panel option-panel">
            <div className="section-heading">
              <h2>无覆盖隔离与归档设置</h2>
              <button type="button" className="compact-btn" onClick={() => setArchiveOptsCollapsed((v) => !v)}>
                {archiveOptsCollapsed ? "展开" : "折叠"}
              </button>
            </div>
            <RuntimeParamStrip
              running={!idle}
              items={[
                ["PCD", settings.save_pcd ? "开启" : "关闭"],
                ["TUM 轨迹", settings.save_pose ? "开启" : "关闭"],
                ["实验名", settings.output.map_name || "默认编号"],
              ]}
            />
            {!archiveOptsCollapsed && (
              <div className="option-body">
                <label className="field">保存目录
                  <input
                    placeholder={meta?.default_output_dir ?? "data/maps/fast_livo2"}
                    value={settings.output.output_dir ?? ""}
                    disabled={!idle || Boolean(pending)}
                    onChange={(e) => setDraft({
                      ...settings,
                      output: { ...settings.output, output_dir: e.target.value },
                    })}
                  />
                </label>
                {meta && <span className="form-hint">允许目录 <code>{meta.allowed_output_roots.join(" · ")}</code></span>}
                <label className="field">实验名
                  <input
                    placeholder="可选，自动附加 s7 运行编号"
                    maxLength={48}
                    value={settings.output.map_name ?? ""}
                    disabled={!idle || Boolean(pending)}
                    onChange={(e) => setDraft({
                      ...settings,
                      output: { ...settings.output, map_name: e.target.value },
                    })}
                  />
                </label>
                <label className="check-field">
                  <input
                    type="checkbox"
                    checked={settings.save_pcd}
                    disabled={!idle || Boolean(pending)}
                    onChange={(e) => setDraft({ ...settings, save_pcd: e.target.checked })}
                  />
                  结束时生成待保存点云（<code>all_raw_points.pcd</code> + <code>lidar_poses.txt</code>）
                </label>
                <label className="check-field">
                  <input
                    type="checkbox"
                    checked={settings.save_pose}
                    disabled={!idle || Boolean(pending)}
                    onChange={(e) => setDraft({ ...settings, save_pose: e.target.checked })}
                  />
                  输出 TUM 轨迹（<code>Log/result/&lt;run_id&gt;.txt</code>）
                </label>
              </div>
            )}
          </section>
        </div>
      )}

      <RecentArchives records={archives} />
      {renderLogs(state?.logs ?? [])}
      {state?.run_id && <p className="run-id">运行编号 <code>{state.run_id}</code></p>}
    </main>
  );
}
