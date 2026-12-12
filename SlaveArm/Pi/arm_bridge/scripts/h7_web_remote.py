#!/usr/bin/env python3
"""One Pi-owned remote, shared by every connected page; the bridge alone owns USB.

Pages send changed controls, never periodic copies of stale page state. Persistent
WebSocket state messages are acknowledged by browser message events, independently
of background timer throttling. H7 still validates DBUS and chooses the source.
"""
import base64
import copy
import hashlib
import json
import secrets
import select
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from h7_protocol import encode_dbus


PAGE_INPUT_TIMEOUT_S = .20
PAGE_BACKOFF_S = .50
PAGE_RELEASE_S = 1.00


class WebRemoteState:
    """Shared raw controls; each live page owns only its last momentary changes."""
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.RLock()
        self.pages = {}
        self.controls = self._neutral_controls()
        self.owners = {}
        self.controller = 0
        self.last_ack_at = None
        self.release_at = 0.
        self.sequence = 0
        self.pending = None
        self.revision = 0
        self.status = {'usb_feedback_live': False, 'remote': None}

    @staticmethod
    def _neutral_controls():
        return dict(channels=[0, 0, 0, 0], switches=[3, 2], wheel=0,
                    mouse=[0, 0, 0], buttons=[False, False], keys=0)

    def _neutral_page(self, page):
        """Cancel only this page's momentary controls, preserving all switch positions."""
        for control, owner in list(self.owners.items()):
            if owner != page:
                continue
            if control in ('stick01', 'stick23'):
                start = 0 if control == 'stick01' else 2
                self.controls['channels'][start:start+2] = [0, 0]
            elif control == 'wheel':
                self.controls['wheel'] = 0
            elif control == 'mouse':
                self.controls['mouse'] = [0, 0, 0]
            elif control in ('left', 'right'):
                self.controls['buttons'][control == 'right'] = False
            elif control.startswith('key:'):
                self.controls['keys'] &= ~(1 << int(control[4:]))
            del self.owners[control]
        self.revision += 1

    def _stop(self):
        """Last page/loss ends the shared instance; a later visit starts neutral."""
        if self.controller:
            self.sequence = self.sequence % 0xffffffff + 1
            self.pending = dict(controller=self.controller, sequence=self.sequence,
                                active=False, dbus=bytes(18))
        self.controller = 0
        self.last_ack_at = None
        self.release_at = 0.
        self.controls = self._neutral_controls()
        self.owners.clear()
        self.revision += 1

    def _refresh(self):
        """Neutralize stale input before expiring the underlying remote session."""
        now = self.clock()
        for page, record in list(self.pages.items()):
            if now >= record['expires']:
                print(f"web remote page expired; ack={record['ack']}/{record['event']}, "
                      f"late_ms={1000*(now-record['expires']):.0f}", flush=True)
                self._neutral_page(page)
                del self.pages[page]
            else:
                if not record['neutralized'] and now >= record['neutral_at']:
                    self._neutral_page(page)
                    record['neutralized'] = True
                if now >= record['deadline']:
                    record['fresh'] = False
        remote = self.status.get('remote') or {}
        available = bool(self.status.get('usb_feedback_live') and remote and not remote.get('physical_live'))
        eligible = available and any(record['fresh'] for record in self.pages.values())
        # A newly opened view may still be acknowledging its first event when
        # another closes. Keep the shared switches/identity during that handoff,
        # but send no input without fresh evidence from at least one view.
        if self.controller and (not available or now >= self.release_at):
            self._stop()
        elif eligible and not self.controller:
            self.last_ack_at = max(r['deadline'] - PAGE_BACKOFF_S for r in self.pages.values() if r['fresh'])
            self.release_at = self.last_ack_at + PAGE_RELEASE_S
            self.controller = secrets.randbelow(0xffffffff) + 1
            self.sequence = 0
        return eligible

    def attach(self):
        with self.lock:
            self._refresh()
            page = secrets.token_urlsafe(24)
            deadline = self.clock() + PAGE_RELEASE_S
            self.pages[page] = dict(deadline=deadline, expires=deadline, event=0, ack=0, fresh=False, neutralized=True, neutral_at=deadline, issued={})
            return page

    def detach(self, page):
        with self.lock:
            if page in self.pages:
                self._neutral_page(page)
                del self.pages[page]
            self._refresh()

    def acknowledge(self, page, event):
        """A timely reply enables input. A late reply proves liveness only up to issue time + 1 s."""
        with self.lock:
            self._refresh()
            record = self.pages.get(page)
            if record is None or type(event) is not int or not 1 <= event <= record['event']:
                raise ValueError('Invalid or expired page acknowledgement')
            if event <= record['ack']:
                return
            issued = record['issued'].get(event)
            now = self.clock()
            if issued is None or now - issued >= PAGE_RELEASE_S:
                return
            record['ack'] = event
            if now - issued >= PAGE_BACKOFF_S:
                # Queued replies cannot extend the lease past one second from their challenge,
                # reactivate controls, or transfer an old page's authority to a new controller.
                record['expires'] = max(record['expires'], issued + PAGE_RELEASE_S)
                if self.controller and record.get('controller') == self.controller:
                    self.release_at = max(self.release_at, issued + PAGE_RELEASE_S)
                return
            self.last_ack_at = now
            record['deadline'] = self.last_ack_at + PAGE_BACKOFF_S
            record['neutral_at'] = self.last_ack_at + PAGE_INPUT_TIMEOUT_S
            record['neutralized'] = False
            record['expires'] = self.last_ack_at + PAGE_RELEASE_S
            record['fresh'] = True
            self.release_at = record['expires']
            self._refresh()
            record['controller'] = self.controller

    def update(self, page, control, value):
        """Commit one actual operation atomically; last arrival wins that control only."""
        with self.lock:
            self._refresh()
            record = self.pages.get(page)
            if record is None:
                raise ValueError('Page disconnected')
            if not self.controller:
                # A state update and an input may cross on the wire when authority changes.
                # Drop that input; the connected observer can still receive and acknowledge state.
                return
            # A delayed momentary input cannot restore neutralized controls.
            # An explicit SW2 down remains effective during the neutral grace period.
            if not record['fresh'] and (not record['ack'] or control != 'sw2' or value != 2):
                return
            candidate = copy.deepcopy(self.controls)
            if control in ('stick01', 'stick23'):
                if not isinstance(value, list) or len(value) != 2:
                    raise ValueError('A stick has two channels')
                start = 0 if control == 'stick01' else 2
                candidate['channels'][start:start+2] = value
            elif control in ('sw1', 'sw2'):
                candidate['switches'][control == 'sw2'] = value
            elif control == 'wheel':
                candidate['wheel'] = value
            elif control in ('left', 'right'):
                candidate['buttons'][control == 'right'] = value
            elif control == 'mouse':
                if not isinstance(value, list) or len(value) != 3 or any(type(v) is not int for v in value):
                    raise ValueError('Three integer mouse deltas required')
                candidate['mouse'] = [max(-32768, min(32767, old+delta))
                                      for old, delta in zip(candidate['mouse'], value)]
            elif isinstance(control, str) and control.startswith('key:'):
                bit = int(control[4:])
                if not 0 <= bit < 16 or type(value) is not bool:
                    raise ValueError('Invalid keyboard change')
                if value:
                    candidate['keys'] |= 1 << bit
                else:
                    candidate['keys'] &= ~(1 << bit)
            else:
                raise ValueError('Unknown control')
            encode_dbus(**candidate)
            self.controls = candidate
            if control not in ('sw1', 'sw2'):
                self.owners[control] = page
            self.revision += 1

    def neutral(self, page):
        with self.lock:
            self._refresh()
            if page not in self.pages:
                raise ValueError('Page disconnected')
            self._neutral_page(page)

    def observe(self, status):
        with self.lock:
            self.status = copy.deepcopy(status)
            self._refresh()

    def take_packet(self):
        """Keep the same identity through a bounded grace period using neutral inputs."""
        with self.lock:
            eligible = self._refresh()
            if self.pending is not None:
                packet, self.pending = self.pending, None
                return packet
            if not self.controller:
                return None
            self.sequence = self.sequence % 0xffffffff + 1
            packet = dict(controller=self.controller, sequence=self.sequence, active=True,
                          dbus=encode_dbus(**self.controls))
            if any(self.controls['mouse']):
                self.controls['mouse'] = [0, 0, 0]
                self.revision += 1
            return packet

    def clear(self, reason):
        """USB reset clears raw output, without closing still-connected page views."""
        with self.lock:
            self._stop()
            self.pending = None
            self.status = {'usb_feedback_live': False, 'remote': None}

    def input_backoff(self):
        """Read the permission bit without copying the web display into a USB frame."""
        with self.lock:
            return self.last_ack_at is not None and self.clock()-self.last_ack_at >= PAGE_BACKOFF_S

    def read(self, page=None):
        with self.lock:
            eligible = self._refresh()
            ack_age = None if self.last_ack_at is None else max(0., self.clock()-self.last_ack_at)
            result = dict(self.status, input_backoff=ack_age is not None and ack_age >= PAGE_BACKOFF_S, owner_active=bool(self.controller), pages=len(self.pages),
                          revision=self.revision, controls=copy.deepcopy(self.controls))
            if page is not None:
                record = self.pages.get(page)
                if record is None:
                    raise ValueError('Page disconnected')
                record['event'] += 1
                now = self.clock()
                record['issued'] = {seq:t for seq,t in record['issued'].items() if now-t < PAGE_RELEASE_S}
                record['issued'][record['event']] = now
                result.update(event=record['event'], can_input=eligible and record['fresh'])
            return result


def _server_frame(opcode, payload):
    """RFC6455 unmasked server frame; application messages are bounded below 64KiB."""
    if len(payload) < 126:
        return bytes([0x80 | opcode, len(payload)]) + payload
    return bytes([0x80 | opcode, 126]) + struct.pack('!H', len(payload)) + payload


def _client_frame(buffer):
    """Consume one complete masked frame; leave partial TCP data untouched."""
    if len(buffer) < 2:
        return None
    first, second = buffer[:2]
    opcode, final = first & 15, bool(first & 128)
    if first & 0x70 or not second & 128 or opcode not in (0, 1, 8, 9, 10):
        raise ValueError('Invalid WebSocket frame')
    length, offset = second & 127, 2
    if length == 126:
        if len(buffer) < 4:
            return None
        length, offset = struct.unpack('!H', buffer[2:4])[0], 4
        if length < 126:
            raise ValueError('Non-minimal frame length')
    elif length == 127:
        raise ValueError('Frame exceeds application limit')
    if length > 4096 or (opcode >= 8 and (not final or length > 125)):
        raise ValueError('Frame exceeds application limit')
    if len(buffer) < offset + 4 + length:
        return None
    mask = buffer[offset:offset+4]
    payload = bytes(value ^ mask[index % 4]
                    for index, value in enumerate(buffer[offset+4:offset+4+length]))
    del buffer[:offset+4+length]
    return opcode, final, payload


class RemoteWebHandler(BaseHTTPRequestHandler):
    """Serve the page and one acknowledged WebSocket view of the shared remote."""
    protocol_version = 'HTTP/1.1'

    def log_message(self, *_):
        pass  # Never log connection identifiers or input values.

    def reply_json(self, code, value):
        data = json.dumps(value, ensure_ascii=False, allow_nan=False).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.end_headers()
        self.wfile.write(data)

    def valid_host(self):
        name = urlsplit('http://' + self.headers.get('Host', '')).hostname
        host = self.server.listen_host
        return name in ('10.42.0.1', '127.0.0.1', 'localhost', host if host != '0.0.0.0' else '')

    def do_GET(self):
        page = self.server.page
        state = self.server.remote_state
        observe_arm = self.server.observe_arm
        if not self.valid_host():
            self.reply_json(403, {'error': '请使用遥控器地址访问'}); return
        if self.path == '/':
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(page)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Security-Policy', "default-src 'self'; script-src 'self' 'unsafe-inline'; style-src 'self' 'unsafe-inline'; connect-src 'self'; frame-ancestors 'none'")
            self.end_headers(); self.wfile.write(page)
        elif self.path == '/api/state':
            self.reply_json(200, state.read())
        elif self.path == '/api/arm' and observe_arm is not None:
            self.reply_json(200, observe_arm())
        elif urlsplit(self.path).path == '/api/weighing' and self.server.observe_weighing:
            try:
                query = parse_qs(urlsplit(self.path).query, strict_parsing=True, max_num_fields=2)
                if set(query) not in (set(), {'session', 'after'}):
                    raise ValueError
                cursor = []
                for key in ('session', 'after'):
                    if key in query:
                        (value,) = query[key]
                        if not value.isascii() or not value.isdecimal() or len(value) > 16:
                            raise ValueError
                        cursor.append(int(value))
            except ValueError:
                self.reply_json(400, {'error': '无效的采样游标'})
                return
            self.reply_json(200, self.server.observe_weighing(*(cursor or (None, None))))
        elif self.path == '/api/socket':
            self.socket_session()
        else:
            self.reply_json(404, {'error': '不存在的页面'})

    def socket_session(self):
        """One view connection; text messages acknowledge state or change one control."""
        try:
            key = self.headers.get('Sec-WebSocket-Key', '')
            if (self.headers.get('Origin') != 'http://' + self.headers.get('Host', '') or
                    self.headers.get('Upgrade', '').lower() != 'websocket' or
                    'upgrade' not in [v.strip().lower() for v in self.headers.get('Connection', '').split(',')] or
                    self.headers.get('Sec-WebSocket-Version') != '13' or
                    len(base64.b64decode(key, validate=True)) != 16):
                raise ValueError('Invalid WebSocket handshake')
        except (ValueError, TypeError):
            self.reply_json(403, {'error': '仅接受当前页面的连接'}); return
        accept = base64.b64encode(hashlib.sha1((key+'258EAFA5-E914-47DA-95CA-C5AB0DC85B11').encode()).digest()).decode()
        self.send_response(101)
        self.send_header('Upgrade', 'websocket')
        self.send_header('Connection', 'Upgrade')
        self.send_header('Sec-WebSocket-Accept', accept)
        self.end_headers(); self.wfile.flush()
        self.close_connection = True
        self.connection.settimeout(0.1)
        state = self.server.remote_state
        stopping = self.server.stopping
        connection = state.attach()
        buffer, message = bytearray(), bytearray()
        fragmented = False
        next_state = 0.0
        try:
            while not stopping.is_set():
                now = time.monotonic()
                if now >= next_state:
                    data = json.dumps(state.read(connection), ensure_ascii=False, allow_nan=False,
                                      separators=(',', ':')).encode()
                    self.connection.sendall(_server_frame(1, data))
                    next_state = now + 0.05
                ready, _, _ = select.select([self.connection], [], [], max(0.0, min(0.05, next_state-time.monotonic())))
                if not ready:
                    continue
                data = self.connection.recv(4096)
                if not data:
                    break
                buffer.extend(data)
                if len(buffer) > 16384:
                    raise ValueError('Input buffer exceeded')
                while True:
                    frame = _client_frame(buffer)
                    if frame is None:
                        break
                    opcode, final, payload = frame
                    if opcode == 8:
                        if len(payload) == 1:
                            raise ValueError('Invalid close frame')
                        if len(payload) >= 2:
                            code = struct.unpack('!H', payload[:2])[0]
                            if code < 1000 or code >= 5000 or code in (1004, 1005, 1006, 1015):
                                raise ValueError('Invalid close code')
                            payload[2:].decode('utf8')
                        self.connection.sendall(_server_frame(8, payload)); return
                    if opcode == 9:
                        self.connection.sendall(_server_frame(10, payload)); continue
                    if opcode == 10:
                        continue
                    if (opcode == 0 and not fragmented) or (opcode == 1 and fragmented):
                        raise ValueError('Invalid fragment order')
                    message.extend(payload)
                    if len(message) > 4096:
                        raise ValueError('Message exceeded limit')
                    fragmented = not final
                    if not final:
                        continue
                    request = json.loads(message.decode('utf8')); message.clear()
                    if not isinstance(request, dict):
                        raise ValueError('Object message required')
                    if request.get('type') == 'ack':
                        state.acknowledge(connection, request.get('event'))
                    elif request.get('type') == 'input':
                        state.update(connection, request.get('control'), request.get('value'))
                    elif request.get('type') == 'neutral':
                        state.neutral(connection)
                    else:
                        raise ValueError('Unknown message')
        except (OSError, ValueError, TypeError, KeyError, UnicodeError) as error:
            print(f'web remote socket ended: {type(error).__name__}: {error}', flush=True)
            try:
                self.connection.sendall(_server_frame(8, struct.pack('!H', 1002)))
            except OSError:
                pass
        finally:
            state.detach(connection)



class RemoteWebServer:
    """Fixed page + same-origin WebSocket views of one shared remote; standard library only."""
    def __init__(self, state, page, host='0.0.0.0', port=8080, *, observe_arm=None, observe_weighing=None):
        page = Path(page).read_bytes()
        stopping = threading.Event()
        self.http = ThreadingHTTPServer((host, port), RemoteWebHandler)
        self.http.listen_host = host
        self.http.page = page
        self.http.remote_state = state
        self.http.observe_arm = observe_arm
        self.http.observe_weighing = observe_weighing
        self.http.stopping = stopping
        self.http.daemon_threads = True
        self.thread = threading.Thread(target=self.http.serve_forever, name='remote-http', daemon=True)
        self.stopping = stopping

    def start(self):
        self.thread.start()

    def close(self):
        self.stopping.set()
        self.http.shutdown()
        self.http.server_close()
        self.thread.join(timeout=2)
