#!/usr/bin/env python3
"""Build and verify the offline guide, or preview the working tree on loopback."""

import argparse
import hashlib
from functools import lru_cache
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
from pathlib import Path
import re
import runpy
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUTPUT = ROOT / "docs/architecture.html"
SIM = "config/navigation.yaml"
REAL = "hardware/src/sentry_real/config/vehicle.yaml"
CORE = "src/sentry_navigation"
SOURCE_GLOBS = (
    f"{CORE}/src/**/*", f"{CORE}/include/**/*", f"{CORE}/CMakeLists.txt",
    f"{CORE}/package.xml", SIM, "launch/*.py", "simulation/revision",
    "tools/adapt.py", "tools/registration.py", "tools/terrain.py", "tools/observations.py",
    "tools/drawing.py", "evaluation/navigation/run.py", "evaluation/navigation/demo.py", "evaluation/navigation/circuit.py", "evaluation/navigation/fixed_audit.py",
    "evaluation/formation/*.py", "evaluation/formation/run",
    "hardware/src/sentry_real_rviz/src/*", "hardware/src/sentry_real_rviz/rviz/nav.rviz",
    "hardware/real", "hardware/tools/check.py", "hardware/src/sentry_real_rviz/rviz/visual.urdf",
    "hardware/tools/pinned_core.sh", "hardware/src/sentry_real/**/*", "hardware/tools/slam/*.py",
    "hardware/src/point_lio/src/**/*", "hardware/src/point_lio/include/*.hpp",
    "hardware/src/point_lio/include/*.h", "hardware/src/point_lio/include/ivox/*",
    "hardware/src/point_lio/CMakeLists.txt",
)
PARAMS = {
    "max_speed": (SIM, "常规速度上限", "m/s"),
    "slope_speed": (SIM, "开放直坡中段上限", "m/s"),
    "gate_speed": (SIM, "常规过洞上限", "m/s"),
    "level_gate_speed": (SIM, "长平洞中段上限", "m/s"),
    "frame_timeout": (REAL, "扫描和速度请求时限", "s"),
    "real_speed": (REAL, "实车配置限速", "m/s"),
    "required_headroom": (REAL, "实车所需净高", "m"),
    "yaw_limit_deg": (REAL, "朝向偏差上限", "°"),
}
START = '<script id="architecture" type="application/json">'


def sources():
    paths = {p for pattern in SOURCE_GLOBS for p in ROOT.glob(pattern)
             if p.is_file() and not p.name.startswith(".") and "__pycache__" not in p.parts
             and p.suffix not in (".pyc", ".swp", ".tmp")}
    return {p.relative_to(ROOT).as_posix(): p.read_text(encoding="utf-8") for p in sorted(paths)}


def parameters(files):
    result = {}
    for key, (path, title, unit) in PARAMS.items():
        name = "max_speed" if key == "real_speed" else key
        # Only read unambiguous numeric scalars from the two shipped config files.
        matches = re.findall(rf"^[ \t]*{name}:[ \t]*([0-9]*\.?[0-9]+)[ \t]*(?:#.*)?$",
                             files[path], re.M)
        if len(matches) != 1:
            raise ValueError(f"请核对参数 {path} / {name}")
        result[key] = [title, f"{matches[0]} {unit}", path]
    path = CORE + "/src/node.cpp"
    match = re.search(r"rclcpp::create_timer\(this,get_clock\(\),rclcpp::Duration::from_seconds\(([.\d]+)\)", files[path])
    if not match:
        raise ValueError("请核对 node.cpp 中的控制周期")
    result["period"] = ["仿真控制周期", f"{float(match[1])*1000:g} ms", path]
    return result


def validate(views, nodes, stack, changes, params):
    used = set()
    for key, view in views.items():
        if len(view["rows"]) != 3 or any(len(row) != 3 for row in view["rows"]):
            raise ValueError(f"{key} 需要三行三列，调整布局时请同步修改 app.js")
        items = sum(view["rows"], [])
        order = view["order"]
        if (sorted(items) != sorted(order) or len(items) != len(set(items))
                or view["start"] not in items or not set(items) <= nodes.keys()):
            raise ValueError(f"{key} 的模块、默认选择或讲解顺序有误")
        if not view["labels"].keys() <= set(view["links"]):
            raise ValueError(f"{key} 有未连接的标注")
        connected = set()
        for edge in view["links"]:
            a, b = re.split(r"[>~?]", edge)
            if a not in items or b not in items or a == b:
                raise ValueError(f"{key} 的连线有误 {edge}")
            connected.update((a, b))
        if connected != set(items):
            raise ValueError(f"{key} 有未连接的模块")
        used.update(items)
    if used != nodes.keys():
        raise ValueError(f"存在未展示的模块 {nodes.keys() - used}")
    for key, node in nodes.items():
        if node["more"] and node["more"] not in views:
            raise ValueError(f"{key} 缺少关联流程")
        if not node["refs"] or not set(node["params"]) <= params.keys():
            raise ValueError(f"{key} 缺少源码或参数")
    for *_, target in changes + sum(stack.values(), []):
        if target not in nodes:
            raise ValueError(f"找不到关联模块 {target}")


def snapshot():
    if not OUTPUT.is_file():
        return {}
    return json.loads(OUTPUT.read_text(encoding="utf-8").split(START, 1)[1].split("</script>", 1)[0])


@lru_cache(maxsize=1)
def _field(map_stamp, extractor_stamp):
    # The browser polls while visible. Rebuild only when the source map or extractor changes.
    return runpy.run_path(str(HERE / "terrain.py"))["terrain"]()


def assemble(old, preview=False):
    guide = runpy.run_path(str(HERE / "guide.py"))
    nodes, views = guide["NODES"], guide["VIEWS"]
    glossary = runpy.run_path(str(HERE / "glossary.py"))["GLOSSARY"]
    missing = {m for n in nodes.values() for m in n["methods"] if m not in glossary}
    if missing:
        raise ValueError(f"缺少技术释义 {missing}")
    files = sources()
    hashes = {k: hashlib.sha256(v.encode()).hexdigest() for k, v in files.items()}
    prior = old.get("files", {})
    changed = sorted(k for k in hashes.keys() | prior.keys() if hashes.get(k) != prior.get(k))
    params = parameters(files)
    changes = guide["CHANGES"]
    validate(views, nodes, guide["STACK"], changes, params)
    errors = []
    for node in nodes.values():
        refs = []
        for path, anchor in node["refs"]:
            code = files.get(path, "")
            index = code.find(anchor)
            line = None if index < 0 else code.count("\n", 0, index) + 1
            if not line:
                errors.append(f"{node['name']} 缺少源码依据 {path} / {anchor}")
            refs.append([path, anchor, line])
        node["refs"] = refs
    if errors and not preview:
        raise ValueError("\n".join(errors))
    field = _field((ROOT / "maps/rmuc2027-demo.tar.xz").stat().st_mtime_ns,
                   (HERE / "terrain.py").stat().st_mtime_ns)
    data = dict(terrain=field, base=guide["BASE"], nodes=nodes, views=views, stack=guide["STACK"],
                changes=changes, glossary=glossary, params=params, files=hashes,
                pending=changed if preview else [], errors=errors)
    return render(data), changed, list(changes[0])


def render(data):
    """Wrap a reviewed snapshot with the offline viewer."""
    payload = json.dumps(data, ensure_ascii=False, indent=1).replace("<", "\\u003c")
    page = (HERE / "layout.html").read_text(encoding="utf-8")
    for name in ("style.css", "art.js", "field.js", "app.js"):
        page = page.replace("{{" + name + "}}", (HERE / name).read_text(encoding="utf-8"))
    return page.replace("{{data}}", START + payload + "</script>")


def serve(port):
    class Preview(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path not in ("/", "/architecture.html", "/revision"):
                self.send_error(404)
                return
            try:
                page, _, _ = assemble(snapshot(), preview=True)
                revision = hashlib.sha256(page.encode()).hexdigest()
                if self.path == "/revision":
                    body = revision
                else:
                    body = page.replace("<html ", f'<html data-revision="{revision}" ', 1)
            except (ValueError, OSError, KeyError, SyntaxError, IndexError) as error:
                body = f"架构图待核对\n{error}"
                self.send_response(409)
                self.send_header("Content-Type", "text/plain; charset=utf-8")
            else:
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8" if self.path != "/revision"
                                 else "text/plain; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body.encode())

        def log_message(self, *args):
            pass

    with HTTPServer(("127.0.0.1", port), Preview) as server:
        print(f"导航算法图谱 http://127.0.0.1:{server.server_port}/   Ctrl+C 停止", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="核对源码、图谱和离线页面")
    mode.add_argument("--sync", action="store_true", help="在复核解读和迭代记录后更新离线页面")
    mode.add_argument("--serve", action="store_true", help="预览工作区变化（默认）")
    parser.add_argument("--port", type=int, default=8736)
    args = parser.parse_args()
    if not (args.check or args.sync):
        serve(args.port)
        return 0
    old = snapshot()
    page, changed, latest = assemble(old)
    if old and changed:
        print("架构相关文件发生变化", *changed, sep="\n  ")
        if latest == old["changes"][0]:
            print("请核对 tools/architecture/guide.py 的解读和连线，并更新 CHANGES 首条记录。")
            return 1
    if args.sync:
        tmp = OUTPUT.with_suffix(".html.tmp")
        tmp.write_text(page, encoding="utf-8")
        tmp.replace(OUTPUT)
        print("已生成 docs/architecture.html")
    elif not old or OUTPUT.read_text(encoding="utf-8") != page:
        print("离线架构图需要更新，请执行 ./tools/nav architecture --sync")
        return 1
    else:
        print(f"架构图与源码一致 · {latest[0]} · {len(old['views'])} 张图 · {len(old['nodes'])} 个模块")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, KeyError, ValueError, IndexError) as exc:
        sys.exit(f"架构图核对失败\n{exc}")
