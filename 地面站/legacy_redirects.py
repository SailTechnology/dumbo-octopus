"""Loopback bookmark compatibility; these listeners never collect device data."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import threading
from urllib.parse import urlsplit


def start_redirects(port):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            path=urlsplit(self.path).path
            page={'/station':'calibrate','/station.html':'calibrate','/fusion':'fusion',
                  '/fusion.html':'fusion','/diagnostics':'diagnostics'}.get(path,'monitor')
            self.send_response(302)
            self.send_header('Location',f'http://127.0.0.1:{port}/#{page}')
            self.send_header('Cache-Control','no-store')
            self.send_header('Content-Length','0')
            self.end_headers()
        do_HEAD=do_GET
        def do_POST(self):
            self.send_error(409,'Use the unified ground station')
        def log_message(self,*args):
            pass
    servers=[]
    for old_port in (8765,8766):
        try:
            server=ThreadingHTTPServer(('127.0.0.1',old_port),Handler)
        except OSError:
            continue
        threading.Thread(target=server.serve_forever,daemon=True).start()
        servers.append(server)
    return servers
