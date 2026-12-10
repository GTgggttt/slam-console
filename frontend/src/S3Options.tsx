import { useState } from "react";
import { RuntimeParamStrip } from "./ResizablePanels";
import { ArchiveRecord, MappingSettings, RvizSettings, ScenarioOptions, Settings } from "./session";

type NumericMappingKey = Exclude<keyof MappingSettings, "save_pcd" | "save_pose_log">;

const mappingInputs: { key: NumericMappingKey; label: string; min: number; max: number; step: number }[] = [
  { key: "filter_size_map", label: "地图体素 (m)", min: 0.05, max: 1, step: 0.01 },
  { key: "filter_size_surf", label: "平面体素 (m)", min: 0.05, max: 1, step: 0.01 },
  { key: "point_filter_num", label: "点云抽稀步长", min: 1, max: 8, step: 1 },
  { key: "blind", label: "盲区 (m)", min: 0.05, max: 5, step: 0.01 },
  { key: "det_range", label: "局部地图范围 (m)", min: 1, max: 200, step: 1 },
];

export function S3Options({ settings, scenario, idle, running, busy, rviz, change, changeRviz, applyRviz }: {
  settings: Settings;
  scenario: ScenarioOptions | null;
  idle: boolean;
  running: boolean;
  busy: boolean;
  rviz: RvizSettings;
  change: (settings: Settings) => void;
  changeRviz: (settings: RvizSettings) => void;
  applyRviz: () => void;
}) {
  const [mappingCollapsed, setMappingCollapsed] = useState(false);
  const [archiveCollapsed, setArchiveCollapsed] = useState(false);
  const [rvizCollapsed, setRvizCollapsed] = useState(false);
  const disableStartup = !idle || busy;
  const disableDisplay = (!idle && !running) || busy;
  const mapping = settings.mapping;
  const presetId = Object.entries(scenario?.presets ?? {}).find(([, preset]) =>
    mappingInputs.every(({ key }) => preset.mapping[key] === mapping[key]))?.[0] ?? "";
  return (
    <div className="options-grid">
      <section className="panel option-panel">
        <div className="section-heading">
          <h2>建图参数</h2>
          <div className="inline-tools">
            <span>{idle ? "下次启动应用" : "本轮生效"}</span>
            <button type="button" className="compact-btn" onClick={() => setMappingCollapsed((v) => !v)}>
              {mappingCollapsed ? "展开" : "折叠"}
            </button>
          </div>
        </div>
        <RuntimeParamStrip
          running={!idle}
          items={[
            ["地图体素", `${mapping.filter_size_map}m`],
            ["平面体素", `${mapping.filter_size_surf}m`],
            ["抽稀", `${mapping.point_filter_num}`],
            ["盲区", `${mapping.blind}m`],
            ["范围", `${mapping.det_range}m`],
          ]}
        />
        {!mappingCollapsed && (
          <div className="option-body">
            <label className="field">预设
              <select value={presetId} disabled={disableStartup || !scenario} onChange={(event) => {
                const preset = scenario?.presets[event.target.value];
                if (preset) change({ ...settings, mapping: { ...preset.mapping,
                  save_pcd: mapping.save_pcd, save_pose_log: mapping.save_pose_log } });
              }}>
                <option value="">自定义</option>
                {Object.entries(scenario?.presets ?? {}).map(([id, item]) =>
                  <option key={id} value={id}>{item.label}</option>)}
              </select>
            </label>
            <div className="settings">
              {mappingInputs.map(({ key, label, min, max, step }) =>
                <label className="field" key={key}>{label}
                  <input type="number" min={min} max={max} step={step} value={mapping[key]}
                    disabled={disableStartup} onChange={(event) =>
                      change({ ...settings, mapping: { ...mapping, [key]: Number(event.target.value) } })} />
                </label>)}
            </div>
          </div>
        )}
      </section>
      <section className="panel option-panel">
        <div className="section-heading">
          <h2>保存与归档</h2>
          <button type="button" className="compact-btn" onClick={() => setArchiveCollapsed((v) => !v)}>
            {archiveCollapsed ? "展开" : "折叠"}
          </button>
        </div>
        <RuntimeParamStrip
          running={!idle}
          items={[
            ["PCD", mapping.save_pcd ? "开启" : "关闭"],
            ["位姿日志", mapping.save_pose_log ? "开启" : "关闭"],
            ["实验名", settings.output.map_name || "默认编号"],
          ]}
        />
        {!archiveCollapsed && (
          <div className="option-body">
            <label className="field">保存目录
              <input placeholder={scenario?.default_output_dir ?? "data/maps/fastlio"}
                value={settings.output.output_dir ?? ""} disabled={disableStartup}
                onChange={(event) => change({ ...settings, output: { ...settings.output, output_dir: event.target.value } })} />
            </label>
            {scenario && <span className="form-hint">允许目录 <code>{scenario.allowed_output_roots.join(" · ")}</code></span>}
            <label className="field">实验名
              <input placeholder="可选，自动附加运行编号" maxLength={48}
                value={settings.output.map_name ?? ""} disabled={disableStartup}
                onChange={(event) => change({ ...settings, output: { ...settings.output, map_name: event.target.value } })} />
            </label>
            <label className="check-field">
              <input type="checkbox" checked={mapping.save_pcd} disabled={disableStartup} onChange={(event) =>
                change({ ...settings, mapping: { ...mapping, save_pcd: event.target.checked } })} />
              生成 PCD，结束后选择是否保存
            </label>
            <label className="check-field">
              <input type="checkbox" checked={mapping.save_pose_log} disabled={disableStartup} onChange={(event) =>
                change({ ...settings, mapping: { ...mapping, save_pose_log: event.target.checked } })} />
              生成 FAST-LIO2 位姿调试日志（与轨迹文件有区别）
            </label>
          </div>
        )}
      </section>
      <section className="panel option-panel">
        <div className="section-heading">
          <h2>RViz 显示</h2>
          <button type="button" className="compact-btn" onClick={() => setRvizCollapsed((v) => !v)}>
            {rvizCollapsed ? "展开" : "折叠"}
          </button>
        </div>
        <RuntimeParamStrip
          running={running}
          items={[
            ["样式", rviz.style],
            ["点尺寸", rviz.style === "Points" ? `${rviz.point_size_px}px` : `${rviz.point_size_m}m`],
            ["残影", `${rviz.decay_time}s`],
          ]}
        />
        {!rvizCollapsed && (
          <div className="option-body">
            <label className="field">点云样式
              <select value={rviz.style} disabled={disableDisplay} onChange={(event) =>
                changeRviz({ ...rviz, style: event.target.value as RvizSettings["style"] })}>
                <option value="Flat Squares">平面方块</option>
                <option value="Points">点</option>
                <option value="Spheres">球体</option>
              </select>
            </label>
            <div className="settings">
              <label className="field">点大小 (m)
                <input type="number" min={0.001} max={1} step={0.001} value={rviz.point_size_m}
                  disabled={disableDisplay || rviz.style === "Points"} onChange={(event) =>
                    changeRviz({ ...rviz, point_size_m: Number(event.target.value) })} />
              </label>
              <label className="field">点大小 (px)
                <input type="number" min={1} max={24} step={1} value={rviz.point_size_px}
                  disabled={disableDisplay || rviz.style !== "Points"} onChange={(event) =>
                    changeRviz({ ...rviz, point_size_px: Number(event.target.value) })} />
              </label>
              <label className="field">残影时长 (s)
                <input type="number" min={0} max={30} step={0.1} value={rviz.decay_time}
                  disabled={disableDisplay} onChange={(event) =>
                    changeRviz({ ...rviz, decay_time: Number(event.target.value) })} />
              </label>
            </div>
            <button type="button" disabled={!running || busy} onClick={applyRviz}>应用到 RViz</button>
          </div>
        )}
      </section>
    </div>
  );
}

export function RecentArchives({ records }: { records: ArchiveRecord[] }) {
  const [copied, setCopied] = useState("");
  const [collapsed, setCollapsed] = useState(false);
  async function copy(path: string, id: string) {
    try {
      await navigator.clipboard.writeText(path);
      setCopied(id);
    } catch {
      setCopied("error");
    }
  }
  return <section className="panel archives">
    <div className="section-heading">
      <h2>最近归档（{records.length}）</h2>
      <button type="button" className="compact-btn" onClick={() => setCollapsed((v) => !v)}>
        {collapsed ? "展开归档" : "折叠归档"}
      </button>
    </div>
    {!collapsed && (records.length === 0 ? <p className="empty muted">暂无归档</p> :
      <ul>{records.map((record) => {
        const path = record.map_path ?? record.manifest_path;
        return <li key={record.run_id}>
          <div><strong>{record.scenario ? `[${record.scenario.toUpperCase()}] ` : ""}{record.name}</strong>
            <span className="form-hint">{
              record.status === "legacy" ? "参数未记录" :
              record.status === "skipped" ? "已保存运行清单" :
              record.status === "diagnostics_only" ? "仅诊断清单（无有效位姿）" :
              record.scenario === "s2" ? "2D 栅格地图与清单" :
              record.scenario === "s4" ? "导航运行清单" :
              record.scenario === "s7" ? "FAST-LIVO2 点云与清单" :
              (record.scenario === "s5" || record.scenario === "s6") ? "视觉轨迹与清单" :
              "PCD 与运行清单"
            }</span>
            <code>{path}</code>
          </div>
          {path && <button onClick={() => void copy(path, record.run_id)}>
            {copied === record.run_id ? "已复制" : "复制路径"}
          </button>}
        </li>;
      })}</ul>)}
    {!collapsed && copied === "error" && <p className="empty muted" role="status">请手动选中路径复制。</p>}
  </section>;
}
