"""
零依赖 Web 服务器
=================
用 Python 标准库实现，不需要安装 Flask 等任何第三方库。

两个功能:
    GET  /xxx        -> 返回 static 目录下的静态文件(前端页面)
    POST /solve      -> 接收 {grid, start, goal, algorithm}, 调用寻路算法并返回结果

启动方式:  python3 server.py
然后浏览器打开 http://localhost:8000
"""
import json
import mimetypes
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from urllib.parse import urlparse

import algorithms

PORT = 8000
STATIC_DIR = Path(__file__).parent / "static"

ALGORITHMS = {
    "astar": algorithms.astar,
    "dijkstra": algorithms.dijkstra,
    "greedy": algorithms.greedy,
    "bfs": algorithms.bfs,
    "dfs": algorithms.dfs,
    "rrt": algorithms.rrt,
    "rrt_star": algorithms.rrt_star,
}


class Handler(BaseHTTPRequestHandler):
    # ---------- 处理静态文件(前端页面) ----------
    def do_GET(self):
        path = urlparse(self.path).path
        if path == "/":
            path = "/index.html"

        # 防止路径穿越攻击: 必须位于 static 目录内
        file = (STATIC_DIR / path.lstrip("/")).resolve()
        if not str(file).startswith(str(STATIC_DIR.resolve())) or not file.is_file():
            self.send_error(404, "Not Found")
            return

        content_type, _ = mimetypes.guess_type(str(file))
        body = file.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", content_type or "application/octet-stream")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    # ---------- 处理寻路请求 ----------
    def do_POST(self):
        if urlparse(self.path).path != "/solve":
            self.send_error(404)
            return

        length = int(self.headers.get("Content-Length", 0))
        body = json.loads(self.rfile.read(length).decode())

        grid = body["grid"]
        start = tuple(body["start"])
        goal = tuple(body["goal"])
        algo_name = body.get("algorithm", "astar")

        fn = ALGORITHMS.get(algo_name)
        if fn is None:
            self._json({"error": f"unknown algorithm: {algo_name}"}, 400)
            return

        try:
            result = fn(grid, start, goal)
            self._json(result, 200)
        except Exception as e:  # 算法内部出错时给出友好提示
            self._json({"error": str(e)}, 500)

    def _json(self, data, status):
        body = json.dumps(data).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args):
        pass  # 关闭默认的请求日志, 保持终端干净


if __name__ == "__main__":
    print(f"寻路算法可视化已启动: http://localhost:{PORT}")
    print("按 Ctrl+C 停止服务器")
    HTTPServer(("0.0.0.0", PORT), Handler).serve_forever()
