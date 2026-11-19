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

PORT = 8765
HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(HERE)


def port_free(p):
    s = socket.socket()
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


if port_free(PORT):
    socketserver.TCPServer.allow_reuse_address = True
    httpd = socketserver.TCPServer(('127.0.0.1', PORT), Handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    print('服务已启动: http://127.0.0.1:%d/tune.html' % PORT)

webbrowser.open('http://127.0.0.1:%d/tune.html' % PORT)
print('浏览器已打开。这个窗口不要关，关掉就停止服务了。')
print('关闭方式：直接关掉这个黑窗口，或按 Ctrl+C。')

try:
    while True:
        time.sleep(1)
except KeyboardInterrupt:
    print('\n已停止')
