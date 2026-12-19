# -*- coding: utf-8 -*-
"""
寻迹与左右轮平衡专调工作台 v4.4 本地服务：
  - 监听 127.0.0.1，强制加 Cache-Control: no-store 彻底杜绝浏览器缓存旧版页面；
  - 打开 URL 自动携带 ?v=4.4 版本后缀。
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
VERSION_TAG = '4.4'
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


class NoCacheHandler(http.server.SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate, max-age=0')
        self.send_header('Pragma', 'no-cache')
        self.send_header('Expires', '0')
        super().end_headers()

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
httpd = socketserver.TCPServer(('127.0.0.1', port), NoCacheHandler)
threading.Thread(target=httpd.serve_forever, daemon=True).start()

url = 'http://127.0.0.1:%d/track.html?v=%s' % (port, VERSION_TAG)
print('HEU_car 左右轮平衡专调 + 寻迹工作台 (v4.4 防缓存版) 已启动: ' + url)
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
