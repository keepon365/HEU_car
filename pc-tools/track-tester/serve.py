# -*- coding: utf-8 -*-
"""
寻迹+机械臂综合控制台 v5.0 本地服务：起一个只监听 127.0.0.1 的 HTTP 服务并打开浏览器。

特性：
  1. 彻底防 Windows 下 SO_REUSEADDR 抢端口：
     - connect_ex 主动探测端口是否已有监听进程（兼容历史旧版进程）；
     - 关闭 allow_reuse_address 并启用 SO_EXCLUSIVEADDRUSE；
     - ThreadingTCPServer 直接试绑，消除竞态窗口；扫描范围 8771~8810。
  2. 响应头强制禁止缓存（Cache-Control: no-store 等），打开链接自动附带 ?v=5.0。
"""
import http.server
import os
import socket
import socketserver
import threading
import time
import webbrowser

BASE_PORT = 8771
TRIES = 40
HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(HERE)


def port_in_use(p):
    """主动连接探测，即使旧版进程开启了 SO_REUSEADDR 也能准确识别占用。"""
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(0.15)
    try:
        return s.connect_ex(('127.0.0.1', p)) == 0
    except OSError:
        return True
    finally:
        s.close()


class ExclusiveTCPServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = False
    daemon_threads = True

    def server_bind(self):
        if hasattr(socket, 'SO_EXCLUSIVEADDRUSE'):
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


class Handler(http.server.SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate, max-age=0')
        self.send_header('Pragma', 'no-cache')
        self.send_header('Expires', '0')
        super().end_headers()

    def log_message(self, fmt, *args):
        pass


httpd = None
port = None
for p in range(BASE_PORT, BASE_PORT + TRIES):
    if port_in_use(p):
        continue
    try:
        httpd = ExclusiveTCPServer(('127.0.0.1', p), Handler)
        port = p
        break
    except OSError:
        continue

if httpd is None or port is None:
    print('%d~%d 全被占用了，请先关掉其他工作台窗口再试。' % (BASE_PORT, BASE_PORT + TRIES - 1))
    input('按回车退出...')
    raise SystemExit(1)

threading.Thread(target=httpd.serve_forever, daemon=True).start()

url = 'http://127.0.0.1:%d/track.html?v=5.0' % port
print('HEU_car 寻迹+机械臂综合控制台 (v5.0) 已启动: ' + url)
print('浏览器已自动打开（兼容 USB 串口与 HC-05 蓝牙虚拟串口，9600 波特率）。')
print('请勿关闭此窗口（关闭即停止服务）。')
if port != BASE_PORT:
    print('（端口 %d 已被其他工作台占用，已自动切换至独占端口 %d，互不冲突）' % (BASE_PORT, port))

webbrowser.open(url)

try:
    while True:
        time.sleep(1)
except KeyboardInterrupt:
    print('\n已停止')
