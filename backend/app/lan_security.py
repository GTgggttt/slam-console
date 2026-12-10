"""Trusted LAN / Loopback access control, Host/Origin validation, and proxy anti-spoofing."""
import ipaddress
import os
from typing import Iterable, Optional, Set, Tuple
from urllib.parse import urlsplit


DEFAULT_HOSTS = ("127.0.0.1", "localhost", "::1", "[::1]")
DEFAULT_CIDRS = ("127.0.0.0/8", "::1/128")


def _parse_csv(raw: str) -> Tuple[str, ...]:
    return tuple(item.strip() for item in raw.split(",") if item.strip())


def _normalize_host_entry(entry: str) -> str:
    lowered = entry.strip().lower()
    if lowered.startswith("[") and lowered.endswith("]"):
        return lowered[1:-1]
    return lowered


def _extract_hostname(raw_host: str) -> Optional[str]:
    cleaned = raw_host.strip().lower()
    if not cleaned or any(ch in cleaned for ch in ("/", "\\", "@", " ", "\t", "\r", "\n")):
        return None
    try:
        parsed = urlsplit("//" + cleaned)
    except ValueError:
        return None
    if not parsed.hostname or parsed.path or parsed.query or parsed.fragment or parsed.username:
        return None
    try:
        _ = parsed.port
    except ValueError:
        return None
    return parsed.hostname.lower()


def _parse_ip(raw: str):
    cleaned = raw.strip()
    if "%" in cleaned:
        cleaned = cleaned.split("%", 1)[0]
    return ipaddress.ip_address(cleaned)


class LanSecurityError(PermissionError):
    pass


class LanSecurityPolicy:
    def __init__(
        self,
        *,
        mode: Optional[str] = None,
        allowed_hosts: Optional[Iterable[str]] = None,
        trusted_cidrs: Optional[Iterable[str]] = None,
        trusted_proxies: Optional[Iterable[str]] = None,
        require_https_lan: Optional[bool] = None,
        allow_testclient: Optional[bool] = None,
    ):
        env_mode = (mode if mode is not None else os.environ.get("CONSOLE_MODE", "local")).strip().lower()
        self.mode = "lan" if env_mode == "lan" else "local"

        raw_hosts = (
            tuple(allowed_hosts)
            if allowed_hosts is not None
            else (_parse_csv(os.environ["CONSOLE_ALLOWED_HOSTS"]) if os.environ.get("CONSOLE_ALLOWED_HOSTS") else DEFAULT_HOSTS)
        )
        self.allowed_hosts: Set[str] = {_normalize_host_entry(item) for item in raw_hosts if item.strip()}

        if allow_testclient is None:
            self.allow_testclient = self.mode != "lan"
        else:
            self.allow_testclient = bool(allow_testclient)
        if self.allow_testclient:
            self.allowed_hosts.add("testserver")

        raw_cidrs = (
            tuple(trusted_cidrs)
            if trusted_cidrs is not None
            else (_parse_csv(os.environ["CONSOLE_TRUSTED_CIDRS"]) if os.environ.get("CONSOLE_TRUSTED_CIDRS") else DEFAULT_CIDRS)
        )
        self.trusted_networks = tuple(ipaddress.ip_network(cidr, strict=False) for cidr in raw_cidrs)

        raw_proxies = (
            tuple(trusted_proxies)
            if trusted_proxies is not None
            else _parse_csv(os.environ.get("CONSOLE_TRUSTED_PROXIES", ""))
        )
        self.trusted_proxies = {_parse_ip(item) for item in raw_proxies}

        if require_https_lan is None:
            self.require_https_lan = os.environ.get("CONSOLE_REQUIRE_HTTPS_LAN", "1") != "0"
        else:
            self.require_https_lan = bool(require_https_lan)

    def _resolve_peer_and_scheme(self, headers, client_host: Optional[str], scheme: str):
        base_scheme = (scheme or "http").lower()
        if client_host in (None, "local", "testclient"):
            if self.allow_testclient:
                return None, True, base_scheme
            raise LanSecurityError("拒绝未知客户端地址访问")

        try:
            peer_ip = _parse_ip(client_host)
        except ValueError as error:
            raise LanSecurityError("非法的客户端 IP 地址") from error

        # Ignore ALL X-Forwarded-* headers unless direct peer is an explicitly configured trusted proxy.
        if peer_ip not in self.trusted_proxies:
            return peer_ip, peer_ip.is_loopback, base_scheme

        xff = headers.get("x-forwarded-for", "").strip()
        if not xff:
            raise LanSecurityError("可信反向代理未提供有效的 X-Forwarded-For 客户端地址")
        hops = [hop.strip() for hop in xff.split(",") if hop.strip()]
        client_ip = None
        for hop in reversed(hops):
            try:
                candidate = _parse_ip(hop)
            except ValueError as error:
                raise LanSecurityError("X-Forwarded-For 包含非法 IP 地址") from error
            if candidate not in self.trusted_proxies:
                client_ip = candidate
                break
        if client_ip is None:
            raise LanSecurityError("无法从代理链解析真实客户端地址")

        xf_proto = headers.get("x-forwarded-proto", "").split(",", 1)[0].strip().lower()
        effective_scheme = xf_proto if xf_proto in ("http", "https", "ws", "wss") else base_scheme
        return client_ip, client_ip.is_loopback, effective_scheme

    def verify_request_details(self, headers, client_host: Optional[str], scheme: str,
                               method: str = "GET", *, is_websocket: bool = False) -> Tuple[bool, bool]:
        """Validate subnet, Host, HTTPS requirement, and Origin/Sec-Fetch-Site.

        Returns (is_encrypted, is_loopback).
        """
        client_ip, is_loopback, effective_scheme = self._resolve_peer_and_scheme(headers, client_host, scheme)

        if client_ip is not None and not any(client_ip in net for net in self.trusted_networks):
            raise LanSecurityError("拒绝非受信局域网网段访问")

        raw_host = headers.get("host", "").strip().lower()
        hostname = _extract_hostname(raw_host)
        if hostname is None or hostname not in self.allowed_hosts:
            raise LanSecurityError("请求 Host 不在受信任白名单内")

        is_encrypted = effective_scheme in ("https", "wss")
        if not is_loopback and self.require_https_lan and not is_encrypted:
            raise LanSecurityError("局域网访问必须使用 HTTPS / WSS 加密连接")

        state_changing = is_websocket or method.upper() in ("POST", "PUT", "DELETE", "PATCH")
        sec_fetch = headers.get("sec-fetch-site", "").strip().lower()
        if state_changing and sec_fetch and sec_fetch not in ("same-origin", "none"):
            raise LanSecurityError("拒绝跨站写请求 (Sec-Fetch-Site)")

        origin = headers.get("origin")
        if origin is not None:
            parsed = urlsplit(origin)
            expected_origin_scheme = "https" if is_encrypted else "http"
            if (parsed.scheme != expected_origin_scheme
                    or parsed.path not in ("", "/")
                    or parsed.query or parsed.fragment or parsed.username):
                raise LanSecurityError("请求来源不匹配")
            default_port = ":443" if parsed.scheme == "https" else ":80"
            origin_netloc = parsed.netloc.lower()
            if not (origin_netloc == raw_host or origin_netloc + default_port == raw_host):
                raise LanSecurityError("请求来源不匹配")
        elif state_changing and not is_loopback:
            raise LanSecurityError("局域网控制请求必须携带同源 Origin 头")

        return is_encrypted, is_loopback

    def verify_request(self, headers, client_host: Optional[str], scheme: str,
                       method: str = "GET", *, is_websocket: bool = False) -> bool:
        is_encrypted, _ = self.verify_request_details(
            headers, client_host, scheme, method, is_websocket=is_websocket
        )
        return is_encrypted

    def verified_client_ip(self, headers, client_host: Optional[str], scheme: str,
                           method: str = "GET"):
        """Return the resolved peer only after the complete request boundary passes."""
        self.verify_request_details(headers, client_host, scheme, method)
        client_ip, _, _ = self._resolve_peer_and_scheme(headers, client_host, scheme)
        return client_ip
