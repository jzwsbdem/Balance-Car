import argparse
from collections import deque
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import secrets
import threading
import time
import uuid

root = Path(__file__).resolve().parent

class Bridge:
    def __init__(self):
        self.token = secrets.token_urlsafe(32)
        self.lock = threading.Lock()
        self.state = {}
        self.updated = 0
        self.samples = deque(maxlen=3000)
        self.commands = deque(maxlen=200)

    def active(self):
        return time.time() - self.updated < 2 and all(self.state.get(key) for key in ('enabled', 'connected', 'fresh', 'pidReady'))

    def expire(self):
        for command in self.commands:
            if command['status'] in ('Queued', 'Dispatched') and command['expiresAt'] < time.time() * 1000:
                command['status'] = 'Expired' if command['status'] == 'Queued' else 'Unconfirmed'

class Handler(SimpleHTTPRequestHandler):
    def log_message(self, format, *args):
        if not self.path.startswith('/api/'):
            super().log_message(format, *args)

    def json_response(self, code, data):
        body = json.dumps(data, allow_nan=False).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def allowed(self, auth=True):
        hosts = {f'127.0.0.1:{self.server.server_port}', f'localhost:{self.server.server_port}'}
        if self.headers.get('Host') not in hosts:
            self.json_response(403, {'error': 'Invalid host'})
            return False
        origin = self.headers.get('Origin')
        if origin and origin not in {f'http://{host}' for host in hosts}:
            self.json_response(403, {'error': 'Invalid origin'})
            return False
        if auth and not secrets.compare_digest(self.headers.get('Authorization', ''), f'Bearer {self.server.bridge.token}'):
            self.json_response(401, {'error': 'Authentication required'})
            return False
        return True

    def do_GET(self):
        if not self.allowed(auth=self.path == '/api/pid/state'):
            return
        bridge = self.server.bridge
        if self.path == '/api/pid/bootstrap':
            self.json_response(200, {'token': bridge.token})
        elif self.path == '/api/pid/state':
            with bridge.lock:
                bridge.expire()
                self.json_response(200, {'active': bridge.active(), 'updatedAt': bridge.updated * 1000, 'state': bridge.state, 'samples': list(bridge.samples), 'commands': list(bridge.commands)})
        elif self.path.startswith('/api/'):
            self.json_response(404, {'error': 'Unknown endpoint'})
        elif self.path.split('?', 1)[0] == '/.pid-bridge-token':
            self.json_response(404, {'error': 'Not found'})
        else:
            super().do_GET()

    def do_POST(self):
        if not self.allowed():
            return
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if not 0 < length <= 2000000:
                raise ValueError('Invalid body size')
            data = json.loads(self.rfile.read(length), parse_constant=lambda value: (_ for _ in ()).throw(ValueError('Invalid number')))
            if not isinstance(data, dict):
                raise ValueError('Object required')
            with self.server.bridge.lock:
                self.post_locked(data)
        except (ValueError, TypeError, KeyError) as error:
            self.json_response(400, {'error': str(error)})

    def post_locked(self, data):
        bridge = self.server.bridge
        bridge.expire()
        if self.path == '/api/pid/tick':
            session = data.get('sessionId')
            if not isinstance(session, str) or not session:
                raise ValueError('Session required')
            if bridge.active() and bridge.state.get('sessionId') != session:
                self.json_response(409, {'error': 'Another analysis window is active'})
                return
            if session != bridge.state.get('sessionId'):
                bridge.samples.clear()
            for command in bridge.commands:
                if command['sessionId'] != session or not data.get('enabled'):
                    if command['status'] == 'Queued':
                        command['status'] = 'Cancelled'
                for result in data.get('results', []):
                    if command['sessionId'] == session and result.get('id') == command['id']:
                        command['result'] = result
                        command['status'] = result.get('status', 'Unconfirmed')
            bridge.state = {key: value for key, value in data.items() if key not in ('samples', 'results')}
            bridge.updated = time.time()
            if data.get('enabled'):
                bridge.samples.extend(data.get('samples', [])[-500:])
            command = None
            if bridge.active():
                for candidate in bridge.commands:
                    if candidate['status'] == 'Queued' and candidate['sessionId'] == session:
                        candidate['status'] = 'Dispatched'
                        command = candidate
                        break
            self.json_response(200, {'command': command})
        elif self.path == '/api/pid/commands':
            if not bridge.active() or bridge.state.get('busy'):
                self.json_response(409, {'error': 'Analysis paused, device stale, or editor busy'})
                return
            if any(command['status'] in ('Queued', 'Dispatched') for command in bridge.commands):
                self.json_response(409, {'error': 'Wait for the pending command result'})
                return
            group, index, value = data.get('group'), data.get('index'), data.get('value')
            if type(group) is not int or type(index) is not int or group not in (0, 2, 3, 5, 6, 7):
                raise ValueError('Only PID groups are writable')
            parameter = next((p for p in bridge.state.get('parameters', []) if p['group'] == group and p['index'] == index), None)
            if not parameter or type(value) not in (float, int) or not math.isfinite(value):
                raise ValueError('Invalid parameter')
            before = parameter.get('value')
            if before is None or not parameter['min'] <= value <= parameter['max']:
                raise ValueError('Parameter out of range')
            limit = max(abs(before) * 0.1, min(parameter['step'], 0.01))
            if abs(value - before) > limit + 0.000001:
                raise ValueError('Adjustment exceeds the 10% step limit')
            reason = data.get('reason', '')
            if not isinstance(reason, str) or not reason.strip() or len(reason) > 500:
                raise ValueError('Adjustment reason required (1-500 characters)')
            command = {'id': str(uuid.uuid4()), 'sessionId': bridge.state['sessionId'], 'group': group, 'index': index, 'value': value, 'expected': before, 'reason': reason, 'expiresAt': time.time() * 1000 + 5000, 'status': 'Queued'}
            bridge.commands.append(command)
            self.json_response(202, command)
        else:
            self.json_response(404, {'error': 'Unknown endpoint'})


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=8000)
    args = parser.parse_args()
    server = ThreadingHTTPServer(('127.0.0.1', args.port), partial(Handler, directory=str(root)))
    server.bridge = Bridge()
    root.joinpath('.pid-bridge-token').write_text(server.bridge.token, encoding='utf-8')
    print(f'Console: http://127.0.0.1:{args.port}', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
