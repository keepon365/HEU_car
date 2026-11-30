# -*- coding: utf-8 -*-
"""
机械臂控制台本地服务：只监听 127.0.0.1，打开 arm.html。

Web Serial 要求页面在 localhost 下，直接双击 arm.html（file://）会被浏览器挡掉。
端口用 8766，避免和小车调参台 serve.py 的 8765 冲突，两个可以同时开。

关掉这个窗口 = 服务停止。页面不联网、不上传任何数据。
"""
import http.server
import os
import socket
import socketserver
import threading
import time
import webbrowser

BASE_PORT = 8766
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
    print('8766~%d 全被占用了，先关掉别的控制台窗口再试。' % (BASE_PORT + TRIES - 1))
    input('按回车退出…')
    raise SystemExit(1)

socketserver.TCPServer.allow_reuse_address = True
httpd = socketserver.TCPServer(('127.0.0.1', port), Handler)
threading.Thread(target=httpd.serve_forever, daemon=True).start()

url = 'http://127.0.0.1:%d/arm.html' % port
print('服务已启动: ' + url)
print('浏览器已自动打开。这个窗口不要关，关掉就停止服务了。')
if port != BASE_PORT:
    print('（8766 被占用，自动改用 %d，不影响使用）' % port)

webbrowser.open(url)

try:
    while True:
        time.sleep(1)
except KeyboardInterrupt:
    print('\n已停止')
