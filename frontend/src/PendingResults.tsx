import { useEffect, useState } from "react";
import { api, ApiError } from "./session";

type Result = {
  run_id: string; scenario: string; state: string; name: string;
  output_dir: string; result_status: string; error?: string;
  files: { name: string; bytes: number }[];
  record?: { manifest_path: string };
};

function size(bytes: number) {
  return bytes >= 1024 ** 2 ? `${(bytes / 1024 ** 2).toFixed(1)} MiB` : `${(bytes / 1024).toFixed(1)} KiB`;
}

export function PendingResults({ expired }: { expired: () => void }) {
  const [items, setItems] = useState<Result[]>([]);
  const [pending, setPending] = useState("");
  const [armed, setArmed] = useState("");
  const [collapsed, setCollapsed] = useState(false);
  const [notice, setNotice] = useState("");
  useEffect(() => {
    let live = true;
    let timer: number;
    async function poll() {
      try {
        const res = await api<{ results: Result[] }>("results/pending");
        if (live) setItems(res.results);
      } catch (error) {
        if (live && error instanceof ApiError && error.status === 401) expired();
      }
      if (live) timer = window.setTimeout(poll, 1200);
    }
    void poll();
    return () => { live = false; window.clearTimeout(timer); };
  }, [expired]);

  async function decide(item: Result, action: "save" | "discard") {
    if (pending) return;
    setPending(item.run_id);
    setNotice("");
    try {
      const result = await api<Result>(`results/${item.run_id}/${action}`, "POST");
      setItems((previous) => previous.filter((entry) => entry.run_id !== item.run_id));
      setArmed("");
      setNotice(action === "save" ? `已保存 ${item.name}。清单位置：${result.record?.manifest_path ?? ""}`
        : `已丢弃 ${item.name} 的待处理产物，运行诊断日志保留。`);
    } catch (error) {
      if (error instanceof ApiError && error.status === 401) expired();
      else setNotice(error instanceof Error ? error.message : "处理失败，结果仍待处理");
    } finally {
      setPending("");
    }
  }

  if (!items.length && !notice) return null;
  return <section className="container results-wrap" aria-label="运行结果保存选择">
    {notice && <p className="notice" role="status">{notice}
      <button className="compact-btn" onClick={() => setNotice("")}>关闭提示</button></p>}
    {items.length > 0 && <div className="panel">
      <div className="section-heading">
        <h2>待保存结果（{items.length}）</h2>
        <button className="compact-btn" onClick={() => setCollapsed((value) => !value)}>
          {collapsed ? "展开处理" : "稍后处理"}
        </button>
      </div>
      {!collapsed && <div className="results-body">
        <p className="muted">运行或录包已结束。地图、轨迹、Rosbag 等实际产物暂存在车端，选择保存后才进入正式归档；暂存占用磁盘，刷新或重启控制台后仍可处理。</p>
        {items.map((item) => <article className="result-item" key={item.run_id}>
          <h3>{item.scenario.toUpperCase()} · {item.name}</h3>
          <code>{item.run_id}</code>
          {item.result_status === "diagnostics_only" && <p className="notice">本轮没有有效轨迹，只有诊断清单。</p>}
          {item.error && <p className="notice bad" role="alert">{item.error}</p>}
          <p>保存目录 <code>{item.output_dir}</code></p>
          <details><summary>查看本轮文件（{item.files.length}，{size(item.files.reduce((total, file) => total + file.bytes, 0))}）</summary>
            <ul>{item.files.map((file) => <li key={file.name}><code>{file.name}</code> · {size(file.bytes)}</li>)}</ul>
          </details>
          <div className="actions">
            <button className="primary" disabled={Boolean(pending)} onClick={() => void decide(item, "save")}>
              {pending === item.run_id ? "正在处理…" : "保存结果"}
            </button>
            {armed === item.run_id ? <>
              <span>确认丢弃本轮地图、轨迹、Rosbag 等待处理文件？</span>
              <button className="danger" disabled={Boolean(pending)} onClick={() => void decide(item, "discard")}>确认丢弃</button>
              <button disabled={Boolean(pending)} onClick={() => setArmed("")}>取消</button>
            </> : <button className="danger" disabled={Boolean(pending)} onClick={() => setArmed(item.run_id)}>丢弃本轮结果</button>}
          </div>
        </article>)}
      </div>}
    </div>}
  </section>;
}
