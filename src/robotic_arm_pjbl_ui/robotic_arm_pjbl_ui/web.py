"""
Server HTTP panel operator (hanya pustaka standar Python, tanpa instalasi tambahan).

    GET  /                      halaman panel (web/index.html)
    GET  /static/<file>         file web (css, js)
    GET  /pkg/<paket>/<file>    mesh STL dari paket robotic_arm_pjbl_description
    GET  /api/events            aliran keadaan robot + log (Server-Sent Events)
    *    /api/...               perintah dan data (JSON), lihat App.routes() di main.py

Keamanan: perintah (POST/PUT/DELETE) wajib JSON dan Origin-nya harus sama dengan
alamat panel, sehingga halaman web lain yang terbuka di browser tidak bisa
menggerakkan robot. Nama host selain localhost / alamat IP / nama komputer ini ditolak.
"""

import collections
import http.server
import ipaddress
import json
import os
import re
import socket
import threading
import traceback
import urllib.parse

MAX_BODY = 2 * 1024 * 1024
CONTENT_TYPES = {
    '.html': 'text/html; charset=utf-8',
    '.js': 'text/javascript; charset=utf-8',
    '.css': 'text/css; charset=utf-8',
    '.json': 'application/json; charset=utf-8',
    '.svg': 'image/svg+xml',
    '.png': 'image/png',
    '.ico': 'image/x-icon',
    '.stl': 'model/stl',
}
PACKAGE_FILES = re.compile(r'meshes/[A-Za-z0-9_.\-]+\.(stl|STL)')


class ApiError(Exception):
    """Kesalahan yang dikirim ke panel sebagai JSON {ok: false, error: ...}."""

    def __init__(self, status, message):
        super().__init__(message)
        self.status = status
        self.message = message


def dumps(payload):
    return json.dumps(payload, separators=(',', ':'), ensure_ascii=False, allow_nan=False)


class EventClient:
    """Antrian event untuk satu browser yang terhubung ke /api/events."""

    def __init__(self):
        self._cond = threading.Condition()
        self._queue = collections.deque(maxlen=500)
        self._state = None
        self.closed = False

    def push(self, event, data):
        with self._cond:
            self._queue.append((event, data))
            self._cond.notify()

    def push_state(self, data):
        with self._cond:
            self._state = data   # hanya keadaan terbaru yang dikirim
            self._cond.notify()

    def close(self):
        with self._cond:
            self.closed = True
            self._cond.notify()

    def take(self, timeout):
        with self._cond:
            if not self._queue and self._state is None and not self.closed:
                self._cond.wait(timeout)
            items = list(self._queue)
            self._queue.clear()
            state, self._state = self._state, None
            return items, state


class EventHub:
    """Pembagi event ke semua browser yang terhubung."""

    def __init__(self):
        self._lock = threading.Lock()
        self._clients = set()
        self.closed = False

    def add(self):
        client = EventClient()
        with self._lock:
            self._clients.add(client)
        return client

    def remove(self, client):
        with self._lock:
            self._clients.discard(client)

    @property
    def count(self):
        with self._lock:
            return len(self._clients)

    def broadcast(self, event, payload):
        data = dumps(payload)
        with self._lock:
            clients = list(self._clients)
        for client in clients:
            client.push(event, data)

    def broadcast_state(self, payload):
        data = dumps(payload)
        with self._lock:
            clients = list(self._clients)
        for client in clients:
            client.push_state(data)

    def close(self):
        self.closed = True
        with self._lock:
            clients = list(self._clients)
        for client in clients:
            client.close()


def local_names():
    """Nama host yang diterima selain localhost dan alamat IP."""
    names = {'localhost'}
    try:
        host = socket.gethostname().lower()
        names.update({host, f'{host}.local'})
    except OSError:
        pass
    return names


def make_handler(app, web_root, package_roots):
    """Buat kelas handler HTTP yang terikat ke objek App."""
    # abspath (bukan realpath): dengan colcon --symlink-install file di folder install adalah
    # symlink ke src/, jadi batas folder dicek pada path sebelum symlink diikuti
    web_root = os.path.abspath(web_root)
    package_roots = {name: os.path.abspath(path) for name, path in package_roots.items()}
    allowed_names = local_names()
    routes = [(method, re.compile(pattern), fn) for method, pattern, fn in app.routes()]

    class Handler(http.server.BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        server_version = 'PanelOperatorPjBL/1.0'

        def log_message(self, fmt, *args):
            pass  # akses log tidak dicetak supaya terminal tetap rapi

        def do_GET(self):  # noqa: N802 - nama metode dari BaseHTTPRequestHandler
            self._dispatch('GET')

        def do_POST(self):  # noqa: N802
            self._dispatch('POST')

        def do_PUT(self):  # noqa: N802
            self._dispatch('PUT')

        def do_DELETE(self):  # noqa: N802
            self._dispatch('DELETE')

        # ------------------------------------------------------------ umum
        def _dispatch(self, method):
            try:
                self._check_host()
                path = urllib.parse.urlsplit(self.path).path
                if path.startswith('/api/'):
                    if method == 'GET' and path == '/api/events':
                        self._serve_events()
                        return
                    body = None
                    if method != 'GET':
                        self._check_origin()
                    if method in ('POST', 'PUT'):
                        body = self._read_json()
                    for route_method, pattern, fn in routes:
                        match = pattern.fullmatch(path)
                        if match and route_method == method:
                            result = fn(body, *match.groups()) or {}
                            self._send_json(200, {'ok': True, **result})
                            return
                    raise ApiError(404, f'Endpoint tidak ada: {method} {path}')
                if method != 'GET':
                    raise ApiError(405, 'Metode tidak diizinkan')
                self._serve_file(path)
            except ApiError as error:
                self._send_json(error.status, {'ok': False, 'error': error.message})
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception as error:  # laporkan ke panel, jangan matikan server
                traceback.print_exc()
                try:
                    app.log('error', f'Kesalahan server: {error}')
                except Exception:
                    pass
                try:
                    self._send_json(500, {'ok': False, 'error': f'Kesalahan server: {error}'})
                except OSError:
                    pass

        def _check_host(self):
            host = (self.headers.get('Host') or '').strip().lower()
            if host.startswith('['):
                name = host[1:].split(']', 1)[0]
            else:
                name = host.rsplit(':', 1)[0] if ':' in host else host
            if name in allowed_names or name.endswith('.localhost'):
                return
            try:
                ipaddress.ip_address(name)
                return
            except ValueError:
                raise ApiError(403, f'Host {host!r} tidak diizinkan') from None

        def _check_origin(self):
            origin = self.headers.get('Origin')
            if origin and urllib.parse.urlsplit(origin).netloc != self.headers.get('Host'):
                raise ApiError(403, 'Perintah dari halaman lain ditolak')

        def _read_json(self):
            ctype = self.headers.get('Content-Type', '')
            if not ctype.startswith('application/json'):
                raise ApiError(415, 'Content-Type harus application/json')
            try:
                length = int(self.headers.get('Content-Length', '0'))
            except ValueError:
                raise ApiError(400, 'Content-Length tidak valid') from None
            if length > MAX_BODY:
                raise ApiError(413, 'Data terlalu besar')
            raw = self.rfile.read(length) if length > 0 else b'{}'
            try:
                body = json.loads(raw.decode('utf-8'))
            except (UnicodeDecodeError, ValueError):
                raise ApiError(400, 'JSON tidak valid') from None
            if not isinstance(body, dict):
                raise ApiError(400, 'JSON harus berupa objek')
            return body

        def _send_json(self, status, payload):
            data = dumps(payload).encode('utf-8')
            self.send_response(status)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        # ----------------------------------------------------------- file
        def _serve_file(self, path):
            if path in ('/', '/index.html'):
                root, rel = web_root, 'index.html'
            elif path.startswith('/static/'):
                root, rel = web_root, path[len('/static/'):]
            elif path.startswith('/pkg/'):
                parts = path[len('/pkg/'):].split('/', 1)
                if len(parts) != 2 or parts[0] not in package_roots:
                    raise ApiError(404, 'File tidak ada')
                rel = urllib.parse.unquote(parts[1])
                if not PACKAGE_FILES.fullmatch(rel):
                    raise ApiError(404, 'File tidak ada')
                root = package_roots[parts[0]]
            elif path == '/favicon.ico':
                root, rel = web_root, 'favicon.svg'
            else:
                raise ApiError(404, 'Halaman tidak ada')
            rel = urllib.parse.unquote(rel)
            if '\x00' in rel:
                raise ApiError(404, 'File tidak ada')
            # normpath membuang '..' sehingga path tidak bisa keluar dari folder root
            full = os.path.normpath(os.path.join(root, rel))
            if not full.startswith(root + os.sep) or not os.path.isfile(full):
                raise ApiError(404, 'File tidak ada')
            stat = os.stat(full)
            etag = f'"{int(stat.st_mtime)}-{stat.st_size}"'
            is_mesh = full.lower().endswith('.stl')
            if self.headers.get('If-None-Match') == etag:
                self.send_response(304)
                self.send_header('ETag', etag)
                self.send_header('Content-Length', '0')
                self.end_headers()
                return
            with open(full, 'rb') as f:
                data = f.read()
            ext = os.path.splitext(full)[1].lower()
            self.send_response(200)
            self.send_header('Content-Type', CONTENT_TYPES.get(ext, 'application/octet-stream'))
            self.send_header('Content-Length', str(len(data)))
            self.send_header('ETag', etag)
            self.send_header('Cache-Control', 'max-age=3600' if is_mesh else 'no-cache')
            self.end_headers()
            self.wfile.write(data)

        # --------------------------------------------------------- events
        def _serve_events(self):
            client = app.hub.add()
            self.close_connection = True
            try:
                self.send_response(200)
                self.send_header('Content-Type', 'text/event-stream; charset=utf-8')
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Connection', 'close')
                self.send_header('X-Accel-Buffering', 'no')
                self.end_headers()
                hello = dumps(app.hello())
                self.wfile.write(f'retry: 2000\nevent: hello\ndata: {hello}\n\n'.encode())
                self.wfile.flush()
                while not app.hub.closed and not client.closed:
                    items, state = client.take(timeout=10.0)
                    chunks = [f'event: {event}\ndata: {data}\n\n' for event, data in items]
                    if state is not None:
                        chunks.append(f'event: state\ndata: {state}\n\n')
                    if not chunks:
                        chunks.append(': ping\n\n')
                    self.wfile.write(''.join(chunks).encode('utf-8'))
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                app.hub.remove(client)

    return Handler


class PanelServer(http.server.ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def start_server(handler, host, port, tries=10):
    """Buka server di port pertama yang kosong mulai dari port; kembalikan (server, port)."""
    last_error = None
    for candidate in range(port, port + tries):
        try:
            return PanelServer((host, candidate), handler), candidate
        except OSError as error:
            last_error = error
    raise OSError(f'tidak ada port kosong di {port}..{port + tries - 1}: {last_error}')
