"""Local server for the built page: python3.12 tools/serve.py [port]  (loopback only; takes many connections at once, never caches)"""
from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler
from functools import partial
from pathlib import Path
import sys
class Handler(SimpleHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    def end_headers(self): self.send_header('Cache-Control', 'no-cache'); super().end_headers()
    def log_message(self, *a): pass
class Server(ThreadingHTTPServer): request_queue_size = 256; daemon_threads = True
root = Path(__file__).resolve().parents[2] / 'loaded_release'
Server(('127.0.0.1', int(sys.argv[1]) if len(sys.argv) > 1 else 8768), partial(Handler, directory=str(root))).serve_forever()
