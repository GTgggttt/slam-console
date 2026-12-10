import { useEffect, useState } from "react";
import { api, ApiError, ConflictItem, ScenarioId } from "./session";

interface BagRecent {
  bag_id: string;
  scenario: string;
  bag_path: string;
  manifest_path: string;
  size_bytes: number;
  duration_s: number;
}

interface BagState {
  phase: "IDLE" | "RECORDING" | "STOPPING" | "ERROR";
  run_id?: string | null;
  bag_id: string | null;
  bag_path: string | null;
  manifest_path: string | null;
  save_status?: string;
  topics: string[];
  size_bytes: number;
  free_bytes: number | null;
  duration_s: number;
  low_space_warning: boolean;
  warning_detail: string | null;
  error: string | null;
  recent: BagRecent[];
}

interface BagPresets {
  presets: Record<string, string[]>;
  default_output_dir: string;
  allowed_output_roots: string[];
}

const bagPhaseLabels: Record<BagState["phase"], string> = {
  IDLE: "待命",
  RECORDING: "录制中",
  STOPPING: "正在封包",
  ERROR: "异常",
};

function formatBytes(bytes: number | null | undefined): string {
  if (bytes == null) return "—";
  if (bytes >= 1024 ** 3) return (bytes / 1024 ** 3).toFixed(2) + " GiB";
  return (bytes / 1024 ** 2).toFixed(1) + " MiB";
}

export function BagRecorderPanel({ scenario, expired, onClose }: {
  scenario: ScenarioId;
  expired: () => void;
  onClose: () => void;
}) {
  const [presets, setPresets] = useState<BagPresets | null>(null);
  const [state, setState] = useState<BagState | null>(null);
  const [targetScenario, setTargetScenario] = useState<ScenarioId>(scenario);
  const [selectedTopics, setSelectedTopics] = useState<string[]>([]);
  const [customTopic, setCustomTopic] = useState("");
  const [outputDir, setOutputDir] = useState("");
  const [bagName, setBagName] = useState("");
  const [pending, setPending] = useState(false);
  const [notice, setNotice] = useState<{ ok: boolean; detail: string } | null>(null);
  const [copied, setCopied] = useState("");

  useEffect(() => {
    setTargetScenario(scenario);
  }, [scenario]);

  useEffect(() => {
    let live = true;
    api<BagPresets>("bag/presets").then((res) => {
      if (!live) return;
      setPresets(res);
      setSelectedTopics(res.presets[scenario] ?? []);
    }).catch((err: unknown) => {
      if (err instanceof ApiError && err.status === 401) expired();
    });
    return () => { live = false; };
  }, [expired, scenario]);

  useEffect(() => {
    if (presets?.presets[targetScenario]) {
      setSelectedTopics(presets.presets[targetScenario]);
    }
  }, [presets, targetScenario]);

  useEffect(() => {
    let live = true;
    let timer: number;
    async function poll() {
      try {
        const snap = await api<BagState>("bag/status");
        if (live) setState(snap);
      } catch (err) {
        if (live && err instanceof ApiError && err.status === 401) expired();
      }
      if (live) timer = window.setTimeout(poll, 700);
    }
    void poll();
    return () => { live = false; window.clearTimeout(timer); };
  }, [expired]);

  const recording = state?.phase === "RECORDING" || state?.phase === "STOPPING";
  const canEdit = !recording && !pending;
  const candidateTopics = Array.from(new Set([...(presets?.presets[targetScenario] ?? []), ...selectedTopics]));

  function addTopic() {
    const trimmed = customTopic.trim();
    if (!trimmed) return;
    if (!/^\/[A-Za-z0-9_]+(?:\/[A-Za-z0-9_]+)*$/.test(trimmed)) {
      setNotice({ ok: false, detail: "话题必须以 / 开头且仅含字母、数字、下划线与斜杠" });
      return;
    }
    if (!selectedTopics.includes(trimmed)) {
      setSelectedTopics([...selectedTopics, trimmed]);
    }
    setCustomTopic("");
    setNotice(null);
  }

  async function toggleBag(action: "start" | "stop") {
    setPending(true);
    setNotice(null);
    try {
      if (action === "start") {
        const snap = await api<BagState>("bag/start", "POST", {
          scenario: targetScenario,
          topics: selectedTopics,
          output_dir: outputDir.trim() || null,
          bag_name: bagName.trim() || null,
          defer_save: true,
        });
        setState(snap);
        setNotice({ ok: true, detail: "已启动 rosbag record 后台录制（停录后需您确认才保存到正式目录）" });
      } else {
        const snap = await api<BagState>("bag/stop", "POST");
        setState(snap);
        setNotice({ ok: true, detail: "已发送停录信号，封包完成后请在页面顶部「待保存结果」确认保存或丢弃" });
      }
    } catch (err) {
      if (err instanceof ApiError && err.status === 401) expired();
      else setNotice({ ok: false, detail: err instanceof Error ? err.message : "录包操作失败" });
    } finally {
      setPending(false);
    }
  }

  async function copyPath(path: string, id: string) {
    try {
      await navigator.clipboard.writeText(path);
      setCopied(id);
    } catch {
      setCopied("manual");
    }
  }

  return (
    <section className="panel drawer-panel" aria-label="跨场景通用 Rosbag 录制器">
      <div className="section-heading">
        <h2>通用 Rosbag 录制器（S0–S7）</h2>
        <div className="inline-tools">
          <span className={"state state-" + (state?.phase === "RECORDING" ? "RUNNING" : state?.phase === "STOPPING" ? "STOPPING_SAVING" : state?.phase ?? "IDLE")}>
            <i />{state ? bagPhaseLabels[state.phase] : "加载中"}
          </span>
          <button type="button" className="compact-btn" onClick={onClose}>收起</button>
        </div>
      </div>
      <div className="option-body">
        {notice && <p role="status" className={"notice " + (notice.ok ? "good" : "bad")}>{notice.detail}</p>}
        {state?.error && <p role="alert" className="notice bad">{state.error}</p>}
        {state?.warning_detail && <p role="alert" className="notice bad">{state.warning_detail}</p>}
        {state?.phase === "IDLE" && state.save_status === "awaiting_decision" && !state.error && (
          <div className="notice" role="status">
            <strong>本轮 Rosbag 已封包并暂存，等待您确认是否保存</strong>
            <span>请在页面顶部的「待保存结果」面板点击“保存结果”归档至正式目录，或点击“丢弃本轮结果”清理暂存文件。</span>
          </div>
        )}
        {state?.phase === "IDLE" && state.save_status === "discarded" && !state.error && (
          <div className="notice" role="status">
            <strong>最近一次 Rosbag 暂存包已丢弃</strong>
            <span>未写入正式保存目录，录制诊断日志仍保留。</span>
          </div>
        )}
        {state?.phase === "IDLE" && state.bag_path && state.save_status !== "awaiting_decision" && !state.error && (
          <div className="notice good" role="status">
            <strong>最近一次 Rosbag 已确认保存</strong>
            <code>{state.bag_path}</code>
            {state.manifest_path && <code>{state.manifest_path}</code>}
          </div>
        )}

        <div className="settings">
          <label className="field">预设场景话题组
            <select value={targetScenario} disabled={!canEdit}
              onChange={(e) => setTargetScenario(e.target.value as ScenarioId)}>
              {(["s0", "s1", "s2", "s3", "s7", "s4", "s5", "s6"] as const).map((id) => (
                <option key={id} value={id}>{id.toUpperCase()} 预设话题组</option>
              ))}
            </select>
          </label>
          <label className="field">包名前缀
            <input placeholder="可选，仅字母数字_-（如 lab_test）" maxLength={48}
              value={bagName} disabled={!canEdit} onChange={(e) => setBagName(e.target.value)} />
          </label>
          <label className="field wide">保存目录（受限白名单：{presets?.allowed_output_roots.join(" · ") ?? "data"}）
            <input placeholder={presets?.default_output_dir ?? "data/bags"}
              value={outputDir} disabled={!canEdit} onChange={(e) => setOutputDir(e.target.value)} />
          </label>
        </div>

        <div className="topic-chips">
          {candidateTopics.map((topic) => (
            <label key={topic} className="chip-check">
              <input type="checkbox" disabled={!canEdit} checked={selectedTopics.includes(topic)}
                onChange={(e) => setSelectedTopics(e.target.checked
                  ? [...selectedTopics, topic]
                  : selectedTopics.filter((item) => item !== topic))} />
              <code>{topic}</code>
            </label>
          ))}
        </div>

        <div className="inline-add">
          <input placeholder="追加自定义话题，如 /cmd_vel 或 /diagnostics" value={customTopic}
            disabled={!canEdit} onChange={(e) => setCustomTopic(e.target.value)} />
          <button type="button" disabled={!canEdit || !customTopic.trim()} onClick={addTopic}>添加话题</button>
        </div>

        <div className="bag-metrics">
          <span>录制时长：<strong>{state?.duration_s ?? 0} s</strong></span>
          <span>当前体积：<strong>{formatBytes(state?.size_bytes)}</strong></span>
          <span>目标盘余量：<strong>{formatBytes(state?.free_bytes)}</strong>（启动 ≥ 2.0 GiB，&lt; 1.0 GiB 自动封包）</span>
        </div>

        <div className="actions" style={{ marginTop: 12, marginBottom: 0 }}>
          <button type="button" className="primary" disabled={!canEdit || selectedTopics.length === 0}
            onClick={() => void toggleBag("start")}>开始录制 Rosbag</button>
          <button type="button" className="danger" disabled={state?.phase !== "RECORDING" || pending}
            onClick={() => void toggleBag("stop")}>停止并选择保存</button>
        </div>

        {state && state.recent.length > 0 && (
          <div className="sub-archives">
            <h3>本次会话已录包记录</h3>
            <ul>
              {state.recent.map((item) => (
                <li key={item.bag_id}>
                  <div>
                    <strong>{item.bag_id}</strong>
                    <span className="form-hint">{formatBytes(item.size_bytes)} · {item.duration_s}s</span>
                    <code>{item.bag_path}</code>
                  </div>
                  <button type="button" onClick={() => void copyPath(item.bag_path, item.bag_id)}>
                    {copied === item.bag_id ? "已复制" : "复制路径"}
                  </button>
                </li>
              ))}
            </ul>
            {copied === "manual" && <p className="muted">请手动选中路径复制。</p>}
          </div>
        )}
      </div>
    </section>
  );
}

export function ConflictModal({ expired, onClose, localOperator = true }: {
  expired: () => void;
  onClose: () => void;
  localOperator?: boolean;
}) {
  const [conflicts, setConflicts] = useState<ConflictItem[]>([]);
  const [selectedKey, setSelectedKey] = useState<Record<string, boolean>>({});
  const [confirmed, setConfirmed] = useState(false);
  const [loading, setLoading] = useState(false);
  const [notice, setNotice] = useState<{ ok: boolean; detail: string } | null>(null);

  async function refresh() {
    setLoading(true);
    setNotice(null);
    try {
      const res = await api<{ conflicts: ConflictItem[] }>("conflicts");
      setConflicts(res.conflicts);
      const next: Record<string, boolean> = {};
      for (const item of res.conflicts) {
        if (item.takeable) next[`${item.pid}:${item.start_time}`] = true;
      }
      setSelectedKey(next);
      setConfirmed(false);
    } catch (err) {
      if (err instanceof ApiError && err.status === 401) expired();
      else setNotice({ ok: false, detail: err instanceof Error ? err.message : "读取外部冲突失败" });
    } finally {
      setLoading(false);
    }
  }

  useEffect(() => {
    void refresh();
  }, []);

  const chosen = conflicts.filter((c) => c.takeable && selectedKey[`${c.pid}:${c.start_time}`]);

  async function submitTakeover() {
    if (!confirmed || chosen.length === 0 || loading) return;
    setLoading(true);
    setNotice(null);
    try {
      const res = await api<{ stopped_pids: number[]; remaining: ConflictItem[] }>("conflicts/takeover", "POST", {
        confirm: true,
        targets: chosen.map((c) => ({ pid: c.pid, start_time: c.start_time })),
      });
      setConflicts(res.remaining);
      setConfirmed(false);
      setNotice({
        ok: true,
        detail: `已按 PID + 启动时间核验并优雅终止 ${res.stopped_pids.length} 个外部进程（PID: ${res.stopped_pids.join(", ") || "无"}）`,
      });
    } catch (err) {
      if (err instanceof ApiError && err.status === 401) expired();
      else setNotice({ ok: false, detail: err instanceof Error ? err.message : "冲突接管失败" });
    } finally {
      setLoading(false);
    }
  }

  return (
    <div className="modal-backdrop" role="dialog" aria-modal="true" aria-label="外部 ROS 进程冲突核验与接管">
      <div className="panel modal-card">
        <div className="section-heading">
          <h2>外部 ROS 进程冲突核验与接管</h2>
          <div className="inline-tools">
            <button type="button" className="compact-btn" disabled={loading} onClick={() => void refresh()}>刷新检测</button>
            <button type="button" className="compact-btn" onClick={onClose}>关闭</button>
          </div>
        </div>
        <div className="option-body">
          <p className="muted" style={{ marginTop: 0, marginBottom: 10 }}>
            仅允许终止当前登录用户所有、且复核 <code>PID + /proc/&lt;pid&gt;/stat starttime</code> 与白名单角色一致的本机 ROS 进程；归属不明或非本用户进程一律拦截。
          </p>
          {!localOperator && (
            <p className="notice bad" role="note">
              当前为局域网远程会话：可只读核验冲突进程，但终止/接管操作仅限车端本机回环执行（服务端强制拦截）。
            </p>
          )}
          {notice && <p role="status" className={"notice " + (notice.ok ? "good" : "bad")}>{notice.detail}</p>}
          {conflicts.length === 0 ? (
            <p className="notice good">当前未检测到控制台托管之外的本机 ROS / SLAM 冲突进程。</p>
          ) : (
            <>
              <div className="conflict-list">
                {conflicts.map((item) => {
                  const key = `${item.pid}:${item.start_time}`;
                  return (
                    <label key={key} className="conflict-row">
                      <input type="checkbox" disabled={!item.takeable || loading}
                        checked={Boolean(selectedKey[key])}
                        onChange={(e) => setSelectedKey({ ...selectedKey, [key]: e.target.checked })} />
                      <div>
                        <strong>PID {item.pid} · {item.role}</strong>
                        <span className="form-hint">UID {item.uid} · starttime {item.start_time}</span>
                        <code>{item.cmdline}</code>
                        {item.reason && <span className="bad-inline">{item.reason}</span>}
                      </div>
                    </label>
                  );
                })}
              </div>
              <label className="check-field" style={{ marginTop: 12 }}>
                <input type="checkbox" checked={confirmed} disabled={!localOperator || chosen.length === 0 || loading}
                  onChange={(e) => setConfirmed(e.target.checked)} />
                本人已核实上述外部 ROS 进程身份与现场状态，确认定向停止所选进程以释放设备/Master
              </label>
              <div className="actions" style={{ marginTop: 12, marginBottom: 0 }}>
                <button type="button" className="danger" disabled={!localOperator || !confirmed || chosen.length === 0 || loading}
                  onClick={() => void submitTakeover()}>
                  确认终止选中冲突（{chosen.length}）
                </button>
              </div>
            </>
          )}
        </div>
      </div>
    </div>
  );
}
