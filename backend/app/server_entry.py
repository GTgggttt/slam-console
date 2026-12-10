"""Single-worker Uvicorn launcher supporting explicit LAN + loopback dual-socket binding."""
import argparse
import ipaddress
import os
import socket
import sys
from typing import List

import uvicorn


def _bind_tcp(host: str, port: int) -> socket.socket:
    family = socket.AF_INET6 if ":" in host else socket.AF_INET
    sock = socket.socket(family, socket.SOCK_STREAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if family == socket.AF_INET6:
            sock.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 1)
        sock.bind((host, port))
        sock.listen(2048)
        sock.set_inheritable(True)
        return sock
    except OSError:
        sock.close()
        raise


def build_listen_hosts(host: str, dual_loopback: bool = True) -> List[str]:
    cleaned = host.strip()
    if not cleaned or cleaned in ("0.0.0.0", "::", "[::]"):
        raise ValueError(f"禁止监听通配地址 ({host})，必须指定明确回环或管理网卡 IP")
    hosts = [cleaned]
    if dual_loopback and cleaned not in ("127.0.0.1", "localhost", "::1", "[::1]"):
        try:
            addr = ipaddress.ip_address(cleaned.strip("[]"))
        except ValueError:
            addr = None
        if addr is None or not addr.is_loopback:
            hosts.append("127.0.0.1")
    return hosts


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="SLAM Console single-worker Uvicorn launcher")
    parser.add_argument("app", help="ASGI app import string")
    parser.add_argument("--factory", action="store_true", default=False)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8088)
    parser.add_argument("--proxy-headers", dest="proxy_headers", action="store_true", default=False)
    parser.add_argument("--no-proxy-headers", dest="proxy_headers", action="store_false")
    parser.add_argument("--forwarded-allow-ips", default=None)
    parser.add_argument("--ssl-certfile", default=None)
    parser.add_argument("--ssl-keyfile", default=None)
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    if args.workers != 1:
        print("错误：认证令牌与会话锁保存在单进程内存，必须使用 --workers 1", file=sys.stderr)
        raise SystemExit(1)

    dual_loopback = os.environ.get("CONSOLE_LAN_DUAL_LOOPBACK", "1") != "0"
    try:
        listen_hosts = build_listen_hosts(args.host, dual_loopback=dual_loopback)
    except ValueError as error:
        print(f"错误：{error}", file=sys.stderr)
        raise SystemExit(1)

    sockets: List[socket.socket] = []
    try:
        for bind_host in listen_hosts:
            try:
                sockets.append(_bind_tcp(bind_host, args.port))
            except OSError as error:
                print(f"错误：无法绑定 {bind_host}:{args.port}（{error}）", file=sys.stderr)
                raise SystemExit(1) from error

        scheme = "https" if args.ssl_certfile else "http"
        urls = " / ".join(f"{scheme}://{h}:{args.port}" for h in listen_hosts)
        print(f"INFO:     SLAM Console listening on {urls}", flush=True)

        config = uvicorn.Config(
            args.app,
            host=args.host,
            port=args.port,
            factory=args.factory,
            workers=1,
            proxy_headers=args.proxy_headers,
            forwarded_allow_ips=args.forwarded_allow_ips,
            ssl_certfile=args.ssl_certfile,
            ssl_keyfile=args.ssl_keyfile,
        )
        server = uvicorn.Server(config)
        server.run(sockets=sockets)
    finally:
        for sock in sockets:
            try:
                sock.close()
            except OSError:
                pass


if __name__ == "__main__":
    main()
