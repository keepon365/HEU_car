# -*- coding: utf-8 -*-
"""
调参台本地服务：起一个只监听 127.0.0.1 的小 HTTP 服务，然后打开浏览器。

为什么需要它：
  Web Serial（浏览器直接开串口）要求页面在 localhost 或 https 下才可用，
  直接双击 tune.html（file:// 协议）会被浏览器挡掉。

关掉这个窗口 = 服务停止。页面本身不联网，也不上传任何数据。
"""
import http.server
import os
import socket
import socketserver
import threading
import time
import webbrowser

BASE_PORT = 8765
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
        pass          # 不刷屏


# 8765 被别的程序（或上一次没关的窗口）占着就往后找，不要傻等
port = None
for p in range(BASE_PORT, BASE_PORT + TRIES):
    if port_free(p):
        port = p
        break

if port is None:
    print('8765~%d 全被占用了，先关掉别的调参窗口再试。' % (BASE_PORT + TRIES - 1))
    input('按回车退出…')
    raise SystemExit(1)

socketserver.TCPServer.allow_reuse_address = True
httpd = socketserver.TCPServer(('127.0.0.1', port), Handler)
threading.Thread(target=httpd.serve_forever, daemon=True).start()

url = 'http://127.0.0.1:%d/tune.html' % port
print('服务已启动: ' + url)
print('浏览器已自动打开。这个窗口不要关，关掉就停止服务了。')
if port != BASE_PORT:
    print('（8765 被占用，自动改用 %d，不影响使用）' % port)

webbrowser.open(url)

try:
    while True:
        time.sleep(1)
except KeyboardInterrupt:
    print('\n已停止')
