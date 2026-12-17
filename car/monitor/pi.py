"""Optional Pi hardware inputs for the USB viewer. Python standard library only."""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


ROOT = Path(__file__).resolve().parents[1]
I2C_BUS = '/dev/i2c-1'
ENCODER_DIRECTION = 1       # Set to -1 if pushing forward decreases ticks.
TURNS_PER_WHEEL = 1.0       # Magnet turns per left rear wheel revolution.
GYRO_DIRECTION = 1          # Positive for a left turn, with Z pointing up.
GYRO_BIAS = 0.0             # Stationary Z rate in rad/s, before sign change.


class AS5600:
    """Unwrap a single absolute angle sensor into signed 1024-count wheel turns."""

    def __init__(self):
        self.fd = self.angle = None
        self.total = 0
        self.last = self.retry = 0
        self.status = 'Searching'

    def read(self):
        import fcntl
        if self.fd is None:
            self.fd = os.open(I2C_BUS, os.O_RDWR)
            fcntl.ioctl(self.fd, 0x0703, 0x36)  # I2C_SLAVE, AS5600 address
        # Set the register pointer only. Never program zero, range or OTP.
        os.write(self.fd, b'\x0b')
        return os.read(self.fd, 3)  # STATUS, RAW ANGLE high, low

    def sample(self, now):
        if now < self.retry:
            return None
        try:
            status, high, low = self.read()
            if status & 0x38 != 0x20 or high > 15:
                self.angle = None
                self.status = ('Magnet too weak' if status & 0x10 else
                               'Magnet too strong' if status & 8 else 'Check magnet')
                self.retry = now + .3
                return None
        except (OSError, ValueError, ImportError) as error:
            if self.fd is not None:
                os.close(self.fd)
            self.fd = self.angle = None
            self.retry = now + 1
            self.status = ('Enable I²C' if isinstance(error, FileNotFoundError) else
                           'Check I²C access' if isinstance(error, PermissionError) else
                           'Not detected')
            return None
        angle = high * 256 + low
        if self.angle is not None and now - self.last < .05:
            self.total += (angle - self.angle + 2048) % 4096 - 2048
        self.angle, self.last = angle, now
        self.status = 'Ready'
        return round(ENCODER_DIRECTION * self.total / (4 * TURNS_PER_WHEEL))


class Gyro:
    """Use an already configured Linux IIO Z angular velocity channel."""

    def __init__(self, root=Path('/sys/bus/iio/devices')):
        self.root, self.channel, self.retry = root, None, 0
        self.status = 'Searching'

    def sample(self, now):
        if now < self.retry:
            return None
        try:
            if not self.channel:
                self.channel = next(iter(sorted(self.root.glob('iio:device*/in_anglvel_z_raw'))))
                def parameter(name, default):
                    for prefix in ['in_anglvel_z_', 'in_anglvel_']:
                        path = self.channel.with_name(prefix + name)
                        if path.exists():
                            return float(path.read_text())
                    return default
                self.scale = parameter('scale', 0)
                self.offset = parameter('offset', 0)
            value = (float(self.channel.read_text()) + self.offset) * self.scale
            if self.scale <= 0 or not math.isfinite(value):
                raise ValueError()
            self.status = self.channel.parent.name
            return GYRO_DIRECTION * (value - GYRO_BIAS)
        except (StopIteration, OSError, ValueError):
            self.channel, self.retry = None, now + 1
            self.status = 'No usable IIO gyro'
            return None


class Inputs:
    def __init__(self):
        self.latest = (0, {})

    def run(self):
        encoder, gyro = AS5600(), Gyro()
        while True:
            now = time.monotonic()
            ticks, rate = encoder.sample(now), gyro.sample(now)
            self.latest = (now, dict(ticks=ticks, gyroZ=rate,
                                     encoder=encoder.status, gyro=gyro.status))
            time.sleep(.01)

    def snapshot(self):
        when, data = self.latest
        if time.monotonic() - when > .15:
            return dict(ticks=None, gyroZ=None, encoder='Sensor timeout')
        return data


class Viewer(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    files = {'/usb': ('Car Monitor.html', 'text/html'),
             '/motion.js': ('motion.js', 'text/javascript')}
    for name in ['map.js', 'scan-memory.js', 'serial.js', 'screen.css', 'display.js']:
        files['/monitor/' + name] = ('monitor/' + name,
                                     'text/css' if name.endswith('.css') else 'text/javascript')

    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.headers.get('Host') != '127.0.0.1:' + str(self.server.server_port):
            return self.send_error(403)
        if self.path == '/favicon.ico':
            self.send_response(204)
            self.end_headers()
            return
        if self.path == '/motion':
            payload = json.dumps(self.server.inputs.snapshot()).encode()
            mime = 'application/json'
        elif self.path in self.files:
            path, mime = self.files[self.path]
            payload = (ROOT / path).read_bytes()
        else:
            return self.send_error(404)
        self.send_response(200)
        self.send_header('Content-Type', mime + '; charset=utf-8')
        self.send_header('Content-Length', str(len(payload)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Cross-Origin-Resource-Policy', 'same-origin')
        self.send_header('Content-Security-Policy', "default-src 'self'; frame-ancestors 'none'")
        self.end_headers()
        try:
            self.wfile.write(payload)
        except (ConnectionResetError, BrokenPipeError):
            pass


def launch(browser):
    with ThreadingHTTPServer(('127.0.0.1', 0), Viewer) as server:
        server.inputs = Inputs()
        threading.Thread(target=server.inputs.run, daemon=True).start()
        threading.Thread(target=server.serve_forever, daemon=True).start()
        url = 'http://127.0.0.1:' + str(server.server_port) + '/usb'
        try:
            return subprocess.call([*browser, url])
        finally:
            server.shutdown()


if __name__ == '__main__':
    sys.exit(launch(sys.argv[1:]))
