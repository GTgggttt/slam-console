import { create } from "zustand";

export type ScenarioId = "s0" | "s1" | "s2" | "s3" | "s4" | "s5" | "s6" | "s7";
export type RunPhase = "IDLE" | "PREFLIGHT" | "STARTING" | "RUNNING" | "STOPPING_SAVING" | "ERROR";
export type SaveStatus = "idle" | "pending" | "saving" | "saved" | "skipped" | "diagnostics_only" | "failed" | "cancelled" | "awaiting_decision" | "discarded";

export interface Settings {
  imu_port: string;
  imu_baudrate: number;
  lidar_interface: string;
  lidar_address: string;
  lidar_host_cidr: string;
  mapping: MappingSettings;
  output: OutputSettings;
  rviz: RvizSettings;
}

export interface MappingSettings {
  filter_size_map: number;
  filter_size_surf: number;
  point_filter_num: number;
  blind: number;
  det_range: number;
  save_pcd: boolean;
  save_pose_log: boolean;
}

export interface OutputSettings {
  output_dir: string | null;
  map_name: string | null;
}

export interface RvizSettings {
  point_size_m: number;
  point_size_px: number;
  style: "Points" | "Flat Squares" | "Spheres";
  decay_time: number;
}

export interface ScenarioOptions {
  presets: Record<string, { label: string; mapping: MappingSettings }>;
  default_output_dir: string;
  allowed_output_roots: string[];
}

export interface ArchiveRecord {
  scenario?: string;
  run_id: string;
  name: string;
  status: "saved" | "skipped" | "legacy" | "diagnostics_only";
  map_path: string | null;
  manifest_path: string | null;
}

export interface TopicState {
  hz: number | null;
  age: number | null;
  count: number;
  ready: boolean;
  size?: [number, number] | null;
}

export interface LogLine {
  seq: number;
  process: string;
  line: string;
}

export interface S3Odometry {
  x: number;
  y: number;
  z: number;
  roll_deg: number;
  pitch_deg: number;
  yaw_deg: number;
  vx: number;
  vy: number;
  vz: number;
  speed: number;
  distance_m: number;
  count: number;
}

export interface S3Trajectory {
  points: [number, number, number][];
  distance_m: number;
  count: number;
}

export interface S3CloudPreview {
  seq: number;
  map_points: [number, number, number][];
  scan_points: [number, number, number][];
  map_count: number;
  scan_count: number;
}

export interface SessionState {
  phase: RunPhase;
  step: string | null;
  run_id: string | null;
  error: string | null;
  map_path: string | null;
  manifest_path: string | null;
  save_status: SaveStatus;
  topics: Record<string, TopicState>;
  tf: boolean;
  odometry?: S3Odometry | null;
  trajectory?: S3Trajectory;
  cloud_seq?: number;
  cloud_points?: number;
  has_visualization?: boolean;
  rviz: boolean;
  logs: LogLine[];
  settings: Settings;
}

export interface OverviewState {
  active: {
    scenario: string;
    phase: RunPhase;
    step?: string | null;
    run_id: string | null;
    estopped: boolean;
    safety_ready: boolean;
    has_chassis?: boolean;
    motion_allowed?: boolean;
    lease_active?: boolean;
    linear_cmd?: number;
    angular_cmd?: number;
    max_linear?: number;
    max_angular?: number;
    can_protocol?: string | null;
  } | null;
  bag: {
    phase: "IDLE" | "RECORDING" | "STOPPING" | "ERROR";
    size_bytes: number;
    low_space_warning: boolean;
  };
  lan_mode?: "local" | "lan";
  local_operator?: boolean;
  remote_s0_start_allowed?: boolean;
  remote_chassis_motion_allowed?: boolean;
  drive_window?: boolean;
  motion_window?: boolean;
  motion_window_armed?: boolean;
}

export interface ConflictItem {
  pid: number;
  start_time: number;
  uid: number;
  role: string;
  cmdline: string;
  takeable: boolean;
  reason: string | null;
}

export interface DeviceCheck {
  id: string;
  label: string;
  ok: boolean;
  detail: string;
}

export interface ProjectEntry {
  id: string;
  project_code: string;
  category: "slam" | "aux" | "extension";
  name: string;
  short_label: string;
  subtitle: string;
  supported: boolean;
  ready_now: boolean;
  availability_summary: string;
  package_checks: { label: string; path: string; ok: boolean }[];
  missing_packages: string[];
  required_devices: DeviceCheck[];
  optional_devices: DeviceCheck[];
  missing_devices: string[];
  tunable_params: string[];
  readiness_checks: string[];
  artifacts: string[];
  default_output_dir: string;
  api_entry: string;
  unsupported_reason: string | null;
  blocking_gates: string[];
}

export interface ProjectsCatalogResponse {
  devices: Record<string, DeviceCheck>;
  projects: ProjectEntry[];
}

export const useSession = create<{
  state: SessionState | null;
  receive: (state: SessionState | null) => void;
}>((set) => ({ state: null, receive: (state) => set({ state }) }));

export class ApiError extends Error {
  constructor(public status: number, message: string) {
    super(message);
  }
}

export async function api<T>(path: string, method = "GET", body?: unknown): Promise<T> {
  const response = await fetch("/api/v1/" + path, {
    method,
    credentials: "same-origin",
    headers: body === undefined ? undefined : { "Content-Type": "application/json" },
    body: body === undefined ? undefined : JSON.stringify(body),
  });
  const payload = await response.json().catch(() => null);
  if (!response.ok) {
    const detail = payload?.detail;
    throw new ApiError(response.status, typeof detail === "string" ? detail :
      detail?.[0]?.msg || "请求失败 (" + response.status + ")");
  }
  return payload as T;
}

export function triggerImmediateReconnect(): void {
  window.dispatchEvent(new Event("console:reconnect"));
}

export function followSession(
  receive: (state: SessionState) => void,
  connection: (status: string) => void,
  expired: () => void,
  receiveOverview?: (overview: OverviewState) => void,
): () => void {
  let socket: WebSocket | undefined;
  let timer: number | undefined;
  let retry = 0;
  let closed = false;
  let generation = 0;

  async function poll() {
    const ticket = generation;
    try {
      const [state, ov] = await Promise.all([
        api<SessionState>("session"),
        receiveOverview ? api<OverviewState>("overview") : Promise.resolve(null),
      ]);
      if (!closed && ticket === generation) {
        receive(state);
        if (ov && receiveOverview) receiveOverview(ov);
        if (socket?.readyState === WebSocket.OPEN) connection("实时连接");
      }
    } catch (error) {
      if (closed || ticket !== generation) return;
      if (error instanceof ApiError && error.status === 401) expired();
      else connection("无法连接车端");
    }
  }

  function connect() {
    if (closed) return;
    window.clearTimeout(timer);
    if (socket && (socket.readyState === WebSocket.OPEN || socket.readyState === WebSocket.CONNECTING)) {
      return;
    }
    const scheme = location.protocol === "https:" ? "wss:" : "ws:";
    socket = new WebSocket(scheme + "//" + location.host + "/ws/v1/stream");
    socket.onopen = () => {
      retry = 0;
      generation += 1;
      connection("实时连接");
    };
    socket.onmessage = (event) => {
      const message = JSON.parse(event.data);
      if (closed) return;
      if (message.type === "session_state") receive(message.data);
    };
    socket.onerror = () => socket?.close();
    socket.onclose = () => {
      if (closed) return;
      connection("正在重连");
      void poll();
      timer = window.setTimeout(connect, Math.min(4000, 800 * ++retry));
    };
  }

  function resumeNow() {
    if (closed) return;
    retry = 0;
    void poll();
    if (!socket || socket.readyState === WebSocket.CLOSED || socket.readyState === WebSocket.CLOSING) {
      connect();
    }
  }

  function onVisibility() {
    if (document.visibilityState === "visible") resumeNow();
  }

  window.addEventListener("online", resumeNow);
  window.addEventListener("console:reconnect", resumeNow);
  document.addEventListener("visibilitychange", onVisibility);

  void poll();
  connect();

  return () => {
    closed = true;
    window.clearTimeout(timer);
    window.removeEventListener("online", resumeNow);
    window.removeEventListener("console:reconnect", resumeNow);
    document.removeEventListener("visibilitychange", onVisibility);
    socket?.close();
  };
}
