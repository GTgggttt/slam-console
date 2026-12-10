import asyncio
import hashlib
import hmac
import ipaddress
import os
import secrets
import threading
import time
from collections import deque
from contextlib import asynccontextmanager
from pathlib import Path

import yaml
from fastapi import Depends, FastAPI, HTTPException, Request, Response, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, PlainTextResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field
from starlette.concurrency import run_in_threadpool

from .bag_recorder import BagRecorder, BagRuntime, BagStartRequest
from .camera_calib import CalibActionRequest, CalibrationRuntime, CalibrationSession, CalibStartSettings
from .config import CONSOLE, WORKSPACE, RvizSettings, Settings, load_profile
from .fast_livo import FastLivoRuntime, FastLivoSession, S7Settings, recent_livo_archives
from .hardware import ControlRequest, HardwareRuntime, HardwareSession, HardwareSettings, TeleopRequest
from .lidar_network import detect_lidar_interface
from .lan_security import LanSecurityError, LanSecurityPolicy
from .nav_slam import (
    NavControlRequest, NavGoalRequest, NavSlamRuntime, NavSlamSession,
    S2Settings, S4Settings, recent_nav_slam_archives, scan_2d_maps,
)
from .process_takeover import TakeoverRequest, list_external_conflicts, takeover_external_conflicts
from .runtime import Runtime
from .results import PendingResults
from .session import Session
from .slam_registry import ProjectRegistry
from .vision import (
    S5Settings, S6Settings, VisionRuntime, VisionSession, ZED2I_SN30889677_CALIB,
    detect_zed_serial_numbers, list_orbslam3_configs, recent_vision_archives,
)


# TODO(security): Default mode binds http://127.0.0.1 where __Host- cookies are rejected without TLS;
# LAN mode enforces HTTPS + Secure; HttpOnly; SameSite=strict cookies.
COOKIE = "s3_console_session"
SESSION_SECONDS = 12 * 60 * 60
CSP_POLICY = (
    "default-src 'self'; script-src 'self'; "
    # React virtualized log list uses element style attributes for row offsets; scripts remain strict 'self'.
    "style-src 'self' 'unsafe-inline'; img-src 'self' data:; "
    "connect-src 'self' ws: wss:; manifest-src 'self'; object-src 'none'; frame-ancestors 'none'; base-uri 'self'"
)


class Login(BaseModel):
    pin: str = Field(min_length=1, max_length=128)


class StopRequest(BaseModel):
    # Old API callers keep automatic archives. The console requests user decisions.
    defer_save: bool = False


class Auth:
    # TODO(security): Vehicle edge console uses single-operator local PIN hashing (scrypt) instead of
    # cloud OAuth/MFA because field robots operate on air-gapped / local-LAN networks.
    def __init__(self, pin):
        if len(pin) < 6:
            raise ValueError("CONSOLE_PIN 至少需要 6 个字符")
        self.salt = secrets.token_bytes(16)
        self.password = self.digest(pin)
        self.tokens = {}
        self.attempts = {}
        self.lock = threading.Lock()

    def digest(self, pin):
        return hashlib.scrypt(pin.encode(), salt=self.salt, n=2 ** 14, r=8, p=1)

    def authenticated(self, token):
        with self.lock:
            return self.tokens.get(token, 0) > time.monotonic()

    def logout(self, token):
        with self.lock:
            if token:
                self.tokens.pop(token, None)

    def login(self, pin, address):
        with self.lock:
            now = time.monotonic()
            self.attempts = {key: attempts for key, attempts in self.attempts.items()
                             if attempts and now - attempts[-1] < 60}
            attempts = self.attempts.setdefault(address, deque())
            while attempts and now - attempts[0] >= 60:
                attempts.popleft()
            if len(attempts) >= 5:
                raise HTTPException(429, "登录尝试过多，请稍后重试")
            attempts.append(now)
        if not hmac.compare_digest(self.password, self.digest(pin)):
            raise HTTPException(401, "PIN 不正确")
        token = secrets.token_urlsafe(32)
        with self.lock:
            self.tokens = {key: expiry for key, expiry in self.tokens.items() if expiry > now}
            self.tokens[token] = now + SESSION_SECONDS
        return token


def same_origin(headers):
    policy = LanSecurityPolicy(allow_testclient=True, require_https_lan=False)
    try:
        policy.verify_request(headers, "local", "http", "POST")
        return True
    except LanSecurityError:
        return False


def _load_yaml_profiles(pattern: str) -> dict:
    profiles = {}
    for path in sorted((CONSOLE / "scenarios").glob(pattern)):
        profile = yaml.safe_load(path.read_text(encoding="utf-8"))
        profiles[profile["id"]] = profile
    return profiles


def create_app(session=None, pin=None, frontend=None, hardware=None,
               nav_slam=None, vision=None, livo=None, bag=None,
               registry=None, lan_policy=None, calib=None):
    if session is None:
        profile = load_profile()
        base_ws = hardware.workspace if hardware is not None else WORKSPACE
        session = Session(Runtime(base_ws, profile.minimum_free_bytes), profile)
    workspace = session.workspace
    if hardware is None:
        hardware = HardwareSession(HardwareRuntime(workspace), _load_yaml_profiles("s[01]_*.yaml"))
    if nav_slam is None:
        nav_slam = NavSlamSession(NavSlamRuntime(workspace), _load_yaml_profiles("s[24]_*.yaml"))
    if vision is None:
        vision = VisionSession(VisionRuntime(workspace), _load_yaml_profiles("s[56]_*.yaml"))
    if livo is None:
        s7_profile = _load_yaml_profiles("s7_*.yaml").get("s7", {})
        livo = FastLivoSession(
            FastLivoRuntime(workspace, s7_profile.get("minimum_free_bytes", 2 * 1024 ** 3)),
            s7_profile,
        )
    if bag is None:
        bag = BagRecorder(BagRuntime(workspace, session.runtime), session.profile.allowed_output_roots)
    if calib is None:
        calib = CalibrationSession(CalibrationRuntime(workspace))
    if registry is None:
        registry = ProjectRegistry(workspace, CONSOLE / "scenarios/extensions")
    if lan_policy is None:
        lan_policy = LanSecurityPolicy()
    remote_s0_enabled = os.environ.get("CONSOLE_SCOUT_REMOTE_CONTROL") == "1"
    remote_motion_enabled = os.environ.get("CONSOLE_SCOUT_REMOTE_MOTION") == "1"
    remote_s0_clients = set()
    if remote_s0_enabled or remote_motion_enabled:
        for item in os.environ.get("CONSOLE_SCOUT_REMOTE_CLIENTS", "").split(","):
            if item.strip():
                address = ipaddress.ip_address(item.strip())
                if address.is_loopback or address.is_unspecified or address.is_multicast:
                    raise ValueError("远程 Scout 操作者必须是指定的 LAN 客户端 IP")
                remote_s0_clients.add(address)

    start_lock = threading.Lock()
    auth = Auth(pin if pin is not None else os.environ.pop("CONSOLE_PIN", ""))
    frontend = Path(frontend) if frontend is not None else CONSOLE / "frontend/dist"

    managers = {
        "s3": session,
        "livo": livo,
        "hardware": hardware,
        "nav_slam": nav_slam,
        "vision": vision,
        "calib": calib,
    }
    roots = set(session.profile.allowed_output_roots) | set(livo.profile.allowed_output_roots)
    for profiles in (nav_slam.profiles, vision.profiles):
        for profile in profiles.values():
            roots.update(profile.get("allowed_output_roots", ("data",)))
    results = PendingResults(workspace, tuple(roots))
    for manager in (session, livo, nav_slam, vision, bag):
        manager.results = results

    def active_owner(exclude_key: str = ""):
        for key, mgr in managers.items():
            if key == exclude_key:
                continue
            if mgr.worker is not None:
                if key == "s3":
                    return "S3"
                if key == "livo":
                    return "S7"
                if key == "calib":
                    return "S0 相机标定"
                if key == "hardware":
                    return "S0/S1" if exclude_key == "s3" else hardware.settings.scenario.upper()
                return mgr.active_scenario.upper()
        return None

    def build_overview(is_loopback: bool = True, remote_s0_allowed: bool = False,
                       remote_motion_allowed: bool = False):
        active = None
        for key, mgr in (("s3", session), ("livo", livo), ("hardware", hardware),
                         ("nav_slam", nav_slam), ("vision", vision), ("calib", calib)):
            if mgr.worker is not None:
                snap = mgr.snapshot()
                safety = snap.get("safety") or {}
                has_chassis = (
                    (key == "hardware" and "scout" in hardware.settings.active_modules)
                    or (key == "nav_slam" and (nav_slam.active_scenario == "s4" or nav_slam.s2_settings.use_scout))
                    or (key == "vision" and vision.active_scenario == "s5" and vision.s5_settings.use_scout)
                )
                active = {
                    "scenario": "s3" if key == "s3" else ("s0" if key == "calib" else snap.get("scenario", key)),
                    "phase": snap["phase"],
                    "step": snap.get("step"),
                    "run_id": snap.get("run_id"),
                    "estopped": bool(safety.get("estopped")),
                    "safety_ready": bool(safety.get("ready")),
                    "has_chassis": has_chassis,
                    "motion_allowed": bool(safety.get("motion_allowed")),
                    "lease_active": bool(safety.get("lease_active")),
                    "linear_cmd": float(safety.get("linear_cmd", 0.0)),
                    "angular_cmd": float(safety.get("angular_cmd", 0.0)),
                    "max_linear": float(safety.get("max_linear", 0.35)),
                    "max_angular": float(safety.get("max_angular", 0.80)),
                    "can_protocol": snap.get("can_protocol"),
                }
                break
        bag_snap = bag.snapshot()
        return {
            "active": active,
            "bag": {
                "phase": bag_snap["phase"],
                "size_bytes": bag_snap["size_bytes"],
                "low_space_warning": bag_snap["low_space_warning"],
            },
            "lan_mode": lan_policy.mode,
            "local_operator": is_loopback,
            "remote_s0_start_allowed": remote_s0_allowed,
            "remote_chassis_motion_allowed": remote_motion_allowed,
            "drive_window": hardware.runtime.drive_window and is_loopback,
            "motion_window": hardware.runtime.motion_window and is_loopback,
            "motion_window_armed": hardware.runtime.motion_window,
        }

    def managed_pids():
        pids = {os.getpid()}
        for mgr in managers.values():
            with mgr.lock:
                pids.update(child.pid for child in mgr.children.values() if child.poll() is None)
        with bag.lock:
            if bag.child is not None and bag.child.poll() is None:
                pids.add(bag.child.pid)
        return pids

    @asynccontextmanager
    async def lifespan(app):
        yield
        bag.stop()
        calib.stop()
        hardware.stop()
        nav_slam.stop(defer_save=True)
        vision.stop(defer_save=True)
        livo.stop(defer_save=True)
        session.stop(defer_save=True)
        await run_in_threadpool(bag.wait_until_finished, 10)
        await run_in_threadpool(calib.wait_until_finished, 10)
        await run_in_threadpool(hardware.wait_until_finished, 10)
        await run_in_threadpool(nav_slam.wait_until_finished, 10)
        await run_in_threadpool(vision.wait_until_finished, 10)
        await run_in_threadpool(livo.wait_until_finished, 10)
        await run_in_threadpool(session.wait_until_finished, 10)

    app = FastAPI(title="SLAM 真机控制台", lifespan=lifespan, docs_url=None, redoc_url=None)

    def check_request_security(request: Request):
        client_host = request.client.host if request.client else None
        try:
            return lan_policy.verify_request_details(
                request.headers, client_host, request.url.scheme, request.method, is_websocket=False
            )
        except LanSecurityError as error:
            raise HTTPException(403, str(error)) from error

    def require_local_operator(request: Request, action_desc: str):
        _, is_loopback = check_request_security(request)
        if not is_loopback:
            raise HTTPException(403, f"{action_desc}仅限车端本机回环操作，远程 LAN 会话已拒绝")

    def remote_s0_start_allowed(request: Request):
        is_encrypted, is_loopback = check_request_security(request)
        if (is_loopback or not remote_s0_enabled or lan_policy.mode != "lan"
                or not is_encrypted or not hardware.runtime.drive_window):
            return False
        address = lan_policy.verified_client_ip(
            request.headers, request.client.host if request.client else None,
            request.url.scheme, request.method)
        return address in remote_s0_clients

    def remote_chassis_motion_allowed(request: Request, runtime=None):
        is_encrypted, is_loopback = check_request_security(request)
        target_runtime = runtime if runtime is not None else hardware.runtime
        if (is_loopback or not remote_motion_enabled or lan_policy.mode != "lan"
                or not is_encrypted
                or not target_runtime.drive_window
                or not target_runtime.motion_window):
            return False
        address = lan_policy.verified_client_ip(
            request.headers, request.client.host if request.client else None,
            request.url.scheme, request.method)
        if remote_s0_clients:
            return address in remote_s0_clients
        return address is not None

    @app.middleware("http")
    async def apply_security_and_lan_boundary(request: Request, call_next):
        client_host = request.client.host if request.client else None
        try:
            lan_policy.verify_request_details(
                request.headers, client_host, request.url.scheme, request.method, is_websocket=False
            )
        except LanSecurityError as error:
            response = JSONResponse({"detail": str(error)}, status_code=403)
        else:
            response = await call_next(request)
        response.headers.setdefault("X-Content-Type-Options", "nosniff")
        response.headers.setdefault("X-Frame-Options", "DENY")
        response.headers.setdefault("Permissions-Policy", "camera=(), microphone=(), geolocation=()")
        response.headers.setdefault("Content-Security-Policy", CSP_POLICY)
        if request.url.path.startswith("/api/"):
            response.headers["Cache-Control"] = "no-store"
        return response

    def require_auth(request: Request):
        check_request_security(request)
        if not auth.authenticated(request.cookies.get(COOKIE)):
            raise HTTPException(401, "请先登录")

    @app.get("/api/v1/auth/session")
    def auth_state(request: Request):
        _, is_loopback = check_request_security(request)
        return {
            "authenticated": auth.authenticated(request.cookies.get(COOKIE)),
            "lan_mode": lan_policy.mode,
            "local_operator": is_loopback,
        }

    @app.post("/api/v1/auth/login")
    def login(body: Login, request: Request, response: Response):
        is_encrypted, is_loopback = check_request_security(request)
        client_ip, _, _ = lan_policy._resolve_peer_and_scheme(
            request.headers, request.client.host if request.client else None, request.url.scheme
        )
        rate_key = str(client_ip) if client_ip is not None else (request.client.host if request.client else "local")
        token = auth.login(body.pin, rate_key)
        response.set_cookie(COOKIE, token, max_age=SESSION_SECONDS, httponly=True,
                            samesite="strict", secure=is_encrypted)
        return {"authenticated": True, "lan_mode": lan_policy.mode, "local_operator": is_loopback}

    @app.post("/api/v1/auth/logout", dependencies=[Depends(require_auth)])
    def logout(request: Request, response: Response):
        is_encrypted, _ = check_request_security(request)
        auth.logout(request.cookies.get(COOKIE))
        response.delete_cookie(COOKIE, httponly=True, samesite="strict", secure=is_encrypted)
        return {"authenticated": False}

    # --- Multi-SLAM Project Registry & Capability Inspection (#12) ---
    @app.get("/api/v1/projects", dependencies=[Depends(require_auth)])
    def list_projects():
        return registry.inspect()

    @app.get("/api/v1/network/lidar", dependencies=[Depends(require_auth)])
    def lidar_network():
        try:
            return {"interface": detect_lidar_interface(), "detail": "按物理有线网卡自动识别"}
        except (RuntimeError, ValueError) as error:
            return {"interface": None, "detail": str(error)}

    @app.post("/api/v1/extensions/{ext_id}/start", dependencies=[Depends(require_auth)])
    def start_extension(ext_id: str):
        try:
            return registry.start_extension(ext_id)
        except KeyError as error:
            raise HTTPException(404, "未找到该扩展项目定义") from error
        except RuntimeError as error:
            raise HTTPException(409, str(error)) from error

    # --- Global Overview, Global Software E-Stop & External Process Takeover ---
    @app.get("/api/v1/overview", dependencies=[Depends(require_auth)])
    def overview(request: Request):
        _, is_loopback = check_request_security(request)
        return build_overview(
            is_loopback,
            remote_s0_start_allowed(request),
            remote_chassis_motion_allowed(request, hardware.runtime),
        )

    @app.post("/api/v1/estop", dependencies=[Depends(require_auth)])
    def global_estop():
        latched = []
        if hardware.global_estop():
            latched.append(hardware.settings.scenario)
        if nav_slam.global_estop():
            latched.append(nav_slam.active_scenario)
        if vision.global_estop():
            latched.append(vision.active_scenario)
        return {
            "ok": True,
            "latched_scenarios": latched,
            "detail": (f"已锁存 {', '.join(s.upper() for s in latched)} 软件急停（底盘零速 + 取消导航）"
                       if latched else "当前无活跃底盘控制会话，已确认无受控速度输出"),
        }

    @app.get("/api/v1/conflicts", dependencies=[Depends(require_auth)])
    def inspect_conflicts():
        return {"conflicts": list_external_conflicts(managed_pids())}

    @app.post("/api/v1/conflicts/takeover", dependencies=[Depends(require_auth)])
    def takeover_conflicts(body: TakeoverRequest, request: Request):
        require_local_operator(request, "外部 ROS 进程接管")
        try:
            return takeover_external_conflicts(body, managed_pids())
        except (RuntimeError, ValueError) as error:
            raise HTTPException(409, str(error)) from error

    # --- S3 FAST-LIO2 Endpoints (100% backward compatible) ---
    @app.get("/api/v1/session", dependencies=[Depends(require_auth)])
    def state():
        return session.snapshot()

    @app.get("/api/v1/session/visualization", dependencies=[Depends(require_auth)])
    def session_visualization():
        path = session.visualization_path()
        if path is None:
            return Response(status_code=204)
        try:
            data = path.read_bytes()
        except OSError:
            return Response(status_code=204)
        if not data:
            return Response(status_code=204)
        return Response(content=data, media_type="application/json", headers={"Cache-Control": "no-store"})

    @app.get("/api/v1/scenarios/s3", dependencies=[Depends(require_auth)])
    def scenario():
        return {"presets": session.profile.presets, "default_output_dir": "data/maps/fastlio",
                "allowed_output_roots": session.profile.allowed_output_roots}

    @app.get("/api/v1/assets/recent", dependencies=[Depends(require_auth)])
    def archives():
        return {"archives": session.archives()}

    @app.get("/api/v1/results/pending", dependencies=[Depends(require_auth)])
    def pending_results():
        active = {manager.run_id for manager in managers.values() if manager.worker is not None}
        if bag.worker is not None and bag.run_id:
            active.add(bag.run_id)
        return {"results": [item for item in results.pending() if item["run_id"] not in active]}

    def decide_result(run_id, action):
        try:
            with start_lock:
                if (any(manager.worker is not None and manager.run_id == run_id for manager in managers.values())
                        or (bag.worker is not None and bag.run_id == run_id)):
                    raise ValueError("请等待本轮进程完全停止后再处理结果")
                result = results.decide(run_id, action)
                for manager in managers.values():
                    with manager.lock:
                        if manager.run_id == run_id and manager.worker is None:
                            record = result.get("record") or {}
                            manager.save_status = record.get("status", "discarded")
                            manager.map_path = record.get("map_path")
                            manager.manifest_path = record.get("manifest_path")
                if str(result.get("scenario") or "").startswith("bag") or bag.run_id == run_id:
                    bag.on_decision(run_id, action, result)
                return result
        except (OSError, ValueError, KeyError, TypeError) as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/results/{run_id}/save", dependencies=[Depends(require_auth)])
    def save_result(run_id: str):
        return decide_result(run_id, "save")

    @app.post("/api/v1/results/{run_id}/discard", dependencies=[Depends(require_auth)])
    def discard_result(run_id: str):
        return decide_result(run_id, "discard")

    @app.get("/api/v1/preflight", dependencies=[Depends(require_auth)])
    def default_preflight(scenario_id: str = "s3"):
        if scenario_id != "s3":
            raise HTTPException(404, "找不到该场景")
        other = active_owner("s3")
        if other:
            return {"ok": False, "detail": f"已有 {other} 会话"}
        ok, detail = session.preflight(session.profile.settings)
        return {"ok": ok, "detail": detail}

    @app.post("/api/v1/preflight", dependencies=[Depends(require_auth)])
    def preflight(settings: Settings):
        other = active_owner("s3")
        if other:
            return {"ok": False, "detail": f"已有 {other} 会话"}
        ok, detail = session.preflight(settings)
        return {"ok": ok, "detail": detail}

    @app.post("/api/v1/session/start", status_code=202, dependencies=[Depends(require_auth)])
    def start(settings: Settings):
        try:
            with start_lock:
                other = active_owner("s3")
                if other:
                    raise RuntimeError(f"已有 {other} 会话")
                return session.start(settings)
        except RuntimeError as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/session/stop", status_code=202, dependencies=[Depends(require_auth)])
    def stop(options: StopRequest = StopRequest()):
        return session.stop(defer_save=options.defer_save)

    @app.post("/api/v1/session/rviz/toggle", dependencies=[Depends(require_auth)])
    def rviz():
        try:
            return session.toggle_rviz()
        except (RuntimeError, OSError) as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/session/rviz/apply", dependencies=[Depends(require_auth)])
    def apply_rviz(settings: RvizSettings):
        try:
            return session.apply_rviz(settings)
        except (RuntimeError, OSError, ValueError) as error:
            raise HTTPException(409, str(error)) from error

    # --- S7 FAST-LIVO2 Pure LIO Endpoints (#12) ---
    @app.get("/api/v1/livo/scenario", dependencies=[Depends(require_auth)])
    def livo_scenario():
        return {
            "default_output_dir": livo.profile_dict.get("default_output_dir", "data/maps/fast_livo2"),
            "allowed_output_roots": livo.profile.allowed_output_roots,
        }

    @app.get("/api/v1/livo/session", dependencies=[Depends(require_auth)])
    def livo_state():
        return livo.snapshot()

    @app.get("/api/v1/livo/archives", dependencies=[Depends(require_auth)])
    def livo_archives():
        return {"archives": recent_livo_archives(workspace, roots=livo.profile.allowed_output_roots)}

    @app.post("/api/v1/livo/preflight", dependencies=[Depends(require_auth)])
    def livo_preflight(settings: S7Settings):
        other = active_owner("livo")
        if other:
            return {"ok": False, "detail": f"已有 {other} 会话"}
        ok, detail = livo.preflight(settings)
        return {"ok": ok, "detail": detail}

    @app.post("/api/v1/livo/start", status_code=202, dependencies=[Depends(require_auth)])
    def livo_start(settings: S7Settings):
        try:
            with start_lock:
                other = active_owner("livo")
                if other:
                    raise RuntimeError(f"已有 {other} 会话")
                return livo.start(settings)
        except RuntimeError as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/livo/stop", status_code=202, dependencies=[Depends(require_auth)])
    def livo_stop(options: StopRequest = StopRequest()):
        return livo.stop(defer_save=options.defer_save)

    @app.post("/api/v1/livo/rviz/toggle", dependencies=[Depends(require_auth)])
    def livo_rviz():
        try:
            return livo.toggle_rviz()
        except (RuntimeError, OSError) as error:
            raise HTTPException(409, str(error)) from error

    # --- S0/S1 Hardware & EKF Endpoints ---
    @app.get("/api/v1/hardware/scenarios", dependencies=[Depends(require_auth)])
    def hardware_scenarios(request: Request):
        _, is_loopback = check_request_security(request)
        return {
            "profiles": hardware.profiles,
            "drive_window": hardware.runtime.drive_window and is_loopback,
            "motion_window": hardware.runtime.motion_window and is_loopback,
            "motion_window_armed": hardware.runtime.motion_window,
            "local_operator": is_loopback,
            "remote_s0_start_allowed": remote_s0_start_allowed(request),
            "remote_chassis_motion_allowed": remote_chassis_motion_allowed(request, hardware.runtime),
        }

    @app.get("/api/v1/hardware/session", dependencies=[Depends(require_auth)])
    def hardware_state():
        return hardware.snapshot()

    @app.post("/api/v1/hardware/preflight", dependencies=[Depends(require_auth)])
    def hardware_preflight(settings: HardwareSettings):
        other = active_owner("hardware")
        if other:
            return {"ok": False, "detail": f"已有 {other} 会话"}
        ok, detail = hardware.preflight(settings)
        return {"ok": ok, "detail": detail}

    @app.post("/api/v1/hardware/start", status_code=202, dependencies=[Depends(require_auth)])
    def hardware_start(settings: HardwareSettings, request: Request):
        if "scout" in settings.active_modules:
            _, is_loopback = check_request_security(request)
            if not is_loopback and not remote_chassis_motion_allowed(request, hardware.runtime):
                if settings.scenario != "s0":
                    require_local_operator(request, "启动真实 Scout 底盘驱动")
                if not remote_s0_start_allowed(request):
                    raise HTTPException(403, "远程 Scout 底盘启动未授权：需车端开启 "
                                        "--allow-remote-chassis-motion（全流程遥控）或 "
                                        "--allow-remote-chassis --remote-chassis-client <IP>（S0 静态）")
                if settings.enable_motion:
                    raise HTTPException(403, "远程 S0 仅允许静态启动，不能请求解锁非零运动")
        try:
            with start_lock:
                other = active_owner("hardware")
                if other:
                    raise RuntimeError(f"已有 {other} 会话")
                return hardware.start(settings)
        except RuntimeError as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/hardware/stop", status_code=202, dependencies=[Depends(require_auth)])
    def hardware_stop():
        return hardware.stop()

    @app.post("/api/v1/hardware/control", dependencies=[Depends(require_auth)])
    def hardware_control(body: ControlRequest, request: Request):
        if body.action == "reset":
            require_local_operator(request, "复位软件急停")
        try:
            return hardware.control(body)
        except RuntimeError as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/hardware/teleop", dependencies=[Depends(require_auth)])
    def hardware_teleop(body: TeleopRequest):
        try:
            return hardware.teleop(body)
        except RuntimeError as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/chassis/teleop", dependencies=[Depends(require_auth)])
    def chassis_teleop(body: TeleopRequest):
        try:
            if hardware.worker is not None and hardware.run_id == body.run_id:
                return hardware.teleop(body)
            if nav_slam.worker is not None and nav_slam.run_id == body.run_id:
                return nav_slam.teleop(body)
            if vision.worker is not None and vision.run_id == body.run_id:
                return vision.teleop(body)
            raise RuntimeError("当前没有匹配该运行编号的活跃底盘会话")
        except RuntimeError as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/hardware/rviz/toggle", dependencies=[Depends(require_auth)])
    def hardware_rviz():
        try:
            return hardware.toggle_rviz()
        except (RuntimeError, OSError) as error:
            raise HTTPException(409, str(error)) from error

    # --- TASK-004: S2 (Cartographer 2D) & S4 (Scout Navigation) Endpoints ---
    @app.get("/api/v1/maps/2d", dependencies=[Depends(require_auth)])
    def list_2d_maps():
        roots = tuple(nav_slam.profiles.get("s4", {}).get("allowed_output_roots", ["data"]))
        return {"maps": scan_2d_maps(workspace, roots=roots)}

    @app.get("/api/v1/nav_slam/scenarios", dependencies=[Depends(require_auth)])
    def nav_slam_scenarios(request: Request):
        _, is_loopback = check_request_security(request)
        return {
            "profiles": nav_slam.profiles,
            "drive_window": nav_slam.runtime.drive_window and is_loopback,
            "motion_window": nav_slam.runtime.motion_window and is_loopback,
            "motion_window_armed": nav_slam.runtime.motion_window,
            "nav_motion_window": False,
            "local_operator": is_loopback,
            "remote_chassis_motion_allowed": remote_chassis_motion_allowed(request, nav_slam.runtime),
        }

    @app.get("/api/v1/nav_slam/session", dependencies=[Depends(require_auth)])
    def nav_slam_state():
        return nav_slam.snapshot()

    @app.get("/api/v1/nav_slam/archives", dependencies=[Depends(require_auth)])
    def nav_slam_archives():
        roots = tuple(nav_slam.profiles.get("s2", {}).get("allowed_output_roots", ["data"]))
        return {"archives": recent_nav_slam_archives(workspace, roots=roots)}

    @app.post("/api/v1/nav_slam/s2/preflight", dependencies=[Depends(require_auth)])
    def s2_preflight(settings: S2Settings):
        other = active_owner("nav_slam")
        if other:
            return {"ok": False, "detail": f"已有 {other} 会话"}
        ok, detail = nav_slam.preflight_s2(settings)
        return {"ok": ok, "detail": detail}

    @app.post("/api/v1/nav_slam/s2/start", status_code=202, dependencies=[Depends(require_auth)])
    def s2_start(settings: S2Settings, request: Request):
        if settings.use_scout:
            _, is_loopback = check_request_security(request)
            if not is_loopback and not remote_chassis_motion_allowed(request, nav_slam.runtime):
                require_local_operator(request, "S2 启用真实 Scout 底盘驱动")
        try:
            with start_lock:
                other = active_owner("nav_slam")
                if other:
                    raise RuntimeError(f"已有 {other} 会话")
                return nav_slam.start_s2(settings)
        except RuntimeError as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/nav_slam/s2/save_map", dependencies=[Depends(require_auth)])
    def s2_save_map():
        try:
            return nav_slam.save_map(finish_trajectory=False)
        except (RuntimeError, OSError, ValueError) as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/nav_slam/s4/preflight", dependencies=[Depends(require_auth)])
    def s4_preflight(settings: S4Settings):
        other = active_owner("nav_slam")
        if other:
            return {"ok": False, "detail": f"已有 {other} 会话"}
        ok, detail = nav_slam.preflight_s4(settings)
        return {"ok": ok, "detail": detail}

    @app.post("/api/v1/nav_slam/s4/start", status_code=202, dependencies=[Depends(require_auth)])
    def s4_start(settings: S4Settings, request: Request):
        _, is_loopback = check_request_security(request)
        if not is_loopback and not remote_chassis_motion_allowed(request, nav_slam.runtime):
            require_local_operator(request, "S4 启动真实 Scout 底盘驱动")
        try:
            with start_lock:
                other = active_owner("nav_slam")
                if other:
                    raise RuntimeError(f"已有 {other} 会话")
                return nav_slam.start_s4(settings)
        except RuntimeError as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/nav_slam/s4/goal", dependencies=[Depends(require_auth)])
    def s4_goal(request: NavGoalRequest):
        try:
            return nav_slam.send_goal(request)
        except RuntimeError as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/nav_slam/stop", status_code=202, dependencies=[Depends(require_auth)])
    def nav_slam_stop(options: StopRequest = StopRequest()):
        return nav_slam.stop(defer_save=options.defer_save)

    @app.post("/api/v1/nav_slam/control", dependencies=[Depends(require_auth)])
    def nav_slam_control(body: NavControlRequest, request: Request):
        if body.action == "reset":
            require_local_operator(request, "复位软件急停")
        try:
            return nav_slam.control(body)
        except RuntimeError as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/nav_slam/teleop", dependencies=[Depends(require_auth)])
    def nav_slam_teleop(body: TeleopRequest):
        try:
            return nav_slam.teleop(body)
        except RuntimeError as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/nav_slam/rviz/toggle", dependencies=[Depends(require_auth)])
    def nav_slam_rviz():
        try:
            return nav_slam.toggle_rviz()
        except (RuntimeError, OSError) as error:
            raise HTTPException(409, str(error)) from error

    # --- TASK-005: S5 (ORB-SLAM3) & S6 (VINS-Fusion) Endpoints ---
    @app.get("/api/v1/vision/scenarios", dependencies=[Depends(require_auth)])
    def vision_scenarios(request: Request):
        _, is_loopback = check_request_security(request)
        return {
            "profiles": vision.profiles,
            "orbslam3_configs": list_orbslam3_configs(workspace),
            "detected_serial_numbers": detect_zed_serial_numbers(),
            "resolution_presets": ZED2I_SN30889677_CALIB,
            "drive_window": vision.runtime.drive_window and is_loopback,
            "motion_window": vision.runtime.motion_window and is_loopback,
            "motion_window_armed": vision.runtime.motion_window,
            "local_operator": is_loopback,
            "remote_chassis_motion_allowed": remote_chassis_motion_allowed(request, vision.runtime),
        }

    @app.get("/api/v1/vision/session", dependencies=[Depends(require_auth)])
    def vision_state():
        return vision.snapshot()

    @app.get("/api/v1/vision/preview", dependencies=[Depends(require_auth)])
    def vision_preview():
        image_path = vision.preview_image_path()
        if image_path is None:
            return Response(status_code=204)
        try:
            data = image_path.read_bytes()
        except OSError:
            return Response(status_code=204)
        if not data:
            return Response(status_code=204)
        return Response(content=data, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.get("/api/v1/vision/archives", dependencies=[Depends(require_auth)])
    def vision_archives():
        roots = tuple(vision.profiles.get("s5", {}).get("allowed_output_roots", ["data"]))
        return {"archives": recent_vision_archives(workspace, roots=roots)}

    @app.post("/api/v1/vision/s5/preflight", dependencies=[Depends(require_auth)])
    def s5_preflight(settings: S5Settings):
        other = active_owner("vision")
        if other:
            return {"ok": False, "detail": f"已有 {other} 会话"}
        ok, detail = vision.preflight_s5(settings)
        return {"ok": ok, "detail": detail}

    @app.post("/api/v1/vision/s5/start", status_code=202, dependencies=[Depends(require_auth)])
    def s5_start(settings: S5Settings, request: Request):
        if settings.use_scout:
            _, is_loopback = check_request_security(request)
            if not is_loopback and not remote_chassis_motion_allowed(request, vision.runtime):
                require_local_operator(request, "S5 启用真实 Scout 底盘驱动")
        try:
            with start_lock:
                other = active_owner("vision")
                if other:
                    raise RuntimeError(f"已有 {other} 会话")
                return vision.start_s5(settings)
        except (RuntimeError, ValueError) as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/vision/teleop", dependencies=[Depends(require_auth)])
    def vision_teleop(body: TeleopRequest):
        try:
            return vision.teleop(body)
        except RuntimeError as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/vision/control", dependencies=[Depends(require_auth)])
    def vision_control(body: ControlRequest, request: Request):
        if body.action == "reset":
            require_local_operator(request, "复位软件急停")
        try:
            return vision.control(body)
        except RuntimeError as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/vision/s6/preflight", dependencies=[Depends(require_auth)])
    def s6_preflight(settings: S6Settings):
        other = active_owner("vision")
        if other:
            return {"ok": False, "detail": f"已有 {other} 会话"}
        ok, detail = vision.preflight_s6(settings)
        return {"ok": ok, "detail": detail}

    @app.post("/api/v1/vision/s6/start", status_code=202, dependencies=[Depends(require_auth)])
    def s6_start(settings: S6Settings):
        try:
            with start_lock:
                other = active_owner("vision")
                if other:
                    raise RuntimeError(f"已有 {other} 会话")
                return vision.start_s6(settings)
        except (RuntimeError, ValueError) as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/vision/stop", status_code=202, dependencies=[Depends(require_auth)])
    def vision_stop(options: StopRequest = StopRequest()):
        return vision.stop(defer_save=options.defer_save)

    @app.post("/api/v1/vision/rviz/toggle", dependencies=[Depends(require_auth)])
    def vision_rviz():
        try:
            return vision.toggle_rviz()
        except (RuntimeError, OSError) as error:
            raise HTTPException(409, str(error)) from error

    # --- S0 ZED 2i Camera Intrinsic Calibration Endpoints ---
    @app.get("/api/v1/calibration/info", dependencies=[Depends(require_auth)])
    def calibration_info():
        return calib.info()

    @app.get("/api/v1/calibration/session", dependencies=[Depends(require_auth)])
    def calibration_session():
        return calib.snapshot()

    @app.get("/api/v1/calibration/preview", dependencies=[Depends(require_auth)])
    def calibration_preview():
        image_path = calib.preview_image_path()
        if image_path is None:
            return Response(status_code=204)
        try:
            data = image_path.read_bytes()
        except OSError:
            return Response(status_code=204)
        if not data:
            return Response(status_code=204)
        return Response(content=data, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.post("/api/v1/calibration/start", status_code=202, dependencies=[Depends(require_auth)])
    def calibration_start(settings: CalibStartSettings):
        try:
            with start_lock:
                other = active_owner("calib")
                if other:
                    raise RuntimeError(f"已有 {other} 会话正在占用硬件，请先停止后再标定")
                return calib.start(settings)
        except (RuntimeError, ValueError) as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/calibration/action", dependencies=[Depends(require_auth)])
    def calibration_action(body: CalibActionRequest):
        try:
            return calib.action(body)
        except RuntimeError as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/calibration/compute", status_code=202, dependencies=[Depends(require_auth)])
    def calibration_compute():
        try:
            return calib.compute()
        except RuntimeError as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/calibration/stop", status_code=202, dependencies=[Depends(require_auth)])
    def calibration_stop():
        return calib.stop()

    # --- TASK-005: Cross-Scenario Rosbag Recorder Endpoints ---
    @app.get("/api/v1/bag/presets", dependencies=[Depends(require_auth)])
    def bag_presets():
        return {
            "presets": bag.presets(),
            "default_output_dir": "data/bags",
            "allowed_output_roots": bag.allowed_roots,
        }

    @app.get("/api/v1/bag/status", dependencies=[Depends(require_auth)])
    def bag_status():
        return bag.snapshot()

    @app.post("/api/v1/bag/start", status_code=202, dependencies=[Depends(require_auth)])
    def bag_start(request: BagStartRequest):
        try:
            return bag.start(request)
        except (RuntimeError, OSError, ValueError) as error:
            raise HTTPException(409, str(error)) from error

    @app.post("/api/v1/bag/stop", status_code=202, dependencies=[Depends(require_auth)])
    def bag_stop():
        return bag.stop()

    # Legacy S3 WebSocket contract preserved verbatim (only session_state frames).
    @app.websocket("/ws/v1/stream")
    async def stream(socket: WebSocket):
        token = socket.cookies.get(COOKIE)
        client_host = socket.client.host if socket.client else None
        ws_scheme = socket.url.scheme or "ws"
        try:
            lan_policy.verify_request_details(socket.headers, client_host, ws_scheme, "GET", is_websocket=True)
        except LanSecurityError:
            await socket.close(code=1008)
            return
        if not auth.authenticated(token):
            await socket.close(code=1008)
            return
        await socket.accept()
        try:
            last_sent = None
            while auth.authenticated(token):
                state = session.snapshot()
                if state != last_sent:
                    await socket.send_json({"type": "session_state", "data": state})
                    last_sent = state
                try:
                    message = await asyncio.wait_for(socket.receive(), timeout=0.5)
                    if message["type"] == "websocket.disconnect":
                        return
                except asyncio.TimeoutError:
                    pass
            await socket.close(code=1008)
        except (WebSocketDisconnect, OSError):
            pass

    if (frontend / "assets").is_dir():
        app.mount("/assets", StaticFiles(directory=frontend / "assets"), name="assets")

    @app.get("/manifest.webmanifest", include_in_schema=False)
    def webmanifest():
        manifest_file = frontend / "manifest.webmanifest"
        if manifest_file.is_file():
            return FileResponse(
                manifest_file,
                media_type="application/manifest+json",
                headers={"Cache-Control": "no-cache"},
            )
        return JSONResponse({
            "name": "SLAM 真机控制台",
            "short_name": "SLAM 真机控制台",
            "start_url": "/",
            "display": "standalone",
            "background_color": "#15191d",
            "theme_color": "#15191d",
        })

    @app.get("/", include_in_schema=False)
    def index():
        page = frontend / "index.html"
        if page.is_file():
            return FileResponse(page, headers={"Cache-Control": "no-cache"})
        return PlainTextResponse("请先在 console/frontend/ 构建页面", status_code=503)

    return app
