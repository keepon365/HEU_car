# -*- coding: utf-8 -*-
"""
寻迹测试工作台 v4.2 本地服务：起一个只监听 127.0.0.1 的 HTTP 服务并打开浏览器。

为什么需要它：
  Web Serial（浏览器直连 USB 串口或 HC-05 蓝牙虚拟串口）要求页面运行在
  localhost 或 https 下，直接双击 HTML（file://）会被浏览器禁止访问串口。
"""
import http.server
import os
import socket
import socketserver
import threading
import time
import webbrowser

BASE_PORT = 8771
TRIES = 20
HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(HERE)


def port_free(p):
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        s.bind(('127.0.0.1', p))
        return True
    except OSError:
        return False
    finally:
        s.close()


class Handler(http.server.SimpleHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass


port = None
for p in range(BASE_PORT, BASE_PORT + TRIES):
    if port_free(p):
        port = p
        break

if port is None:
    print('8771~%d 全被占用了，请先关掉其他工作台窗口再试。' % (BASE_PORT + TRIES - 1))
    input('按回车退出...')
    raise SystemExit(1)

socketserver.TCPServer.allow_reuse_address = True
httpd = socketserver.TCPServer(('127.0.0.1', port), Handler)
threading.Thread(target=httpd.serve_forever, daemon=True).start()

url = 'http://127.0.0.1:%d/track.html' % port
print('寻迹测试工作台 (v4.2 X4-X1对齐 + 日志导出) 已启动: ' + url)
print('浏览器已自动打开（兼容 USB 串口与 HC-05 蓝牙虚拟串口，9600 波特率）。')
print('请勿关闭此窗口（关闭即停止服务）。')
if port != BASE_PORT:
    print('（8771 被占用，已自动改用 %d）' % port)

webbrowser.open(url)

try:
    while True:
        time.sleep(1)
except KeyboardInterrupt:
    print('\n已停止')
