"""A simulator job pins one known provider for its entire lifetime."""

from http.client import HTTPConnection
import json
import os


def endpoint():
    target = os.environ.get("QUAD_SIM_MODEL", "local")
    if target == "local":
        return "http://127.0.0.1:8080/v1/chat/completions"
    if target in ("8b", "30b"):
        return f"http://127.0.0.1:18773/agent/{target}/v1/chat/completions"
    if target == "edge":
        return "http://127.0.0.1:18773/agent/offline"
    raise ValueError("未选择可用模型")


def check_route(needs_model):
    # Recheck after acquiring the shared flight lock. Standalone CLI still uses 8080.
    target = os.environ.get("QUAD_SIM_MODEL")
    if target is None:
        return
    conn = HTTPConnection("127.0.0.1", 18773, timeout=3)
    try:
        conn.request("GET", "/routing")
        route = json.loads(conn.getresponse().read(8192))
    finally:
        conn.close()
    if route["profile"] == "bench" or route["target"] != target:
        raise ValueError("工作台已切换目标")
    if needs_model and not route["online"]:
        raise ValueError("所选模型离线")
