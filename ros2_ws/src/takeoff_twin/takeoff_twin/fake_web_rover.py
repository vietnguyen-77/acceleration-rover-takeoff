"""A pretend rover web server for testing on the laptop, no ESP32 needed. Plain Python, no ROS.

It answers /status and /cmd like the firmware does (TUNING_MODE 1), with made-up values.
  python3 fake_web_rover.py           -> serves http://localhost:8080
Then, in another terminal:
  python3 web_link.py http://localhost:8080
"""
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import parse_qs, urlparse

# a few settings so "name", "name=value" and "dump" have something to show
settings = {'max_speed': 0.8, 'turn_rate': 0.6, 'deadzone': 55.0}

# lowest value, highest value and description, same as params_table.h
details = {
    'max_speed': (0.10, 1.00, 'Top speed, normal mode'),
    'turn_rate': (0.05, 1.00, 'Turn strength, normal mode'),
    'deadzone': (0.0, 200.0, 'Stick deadzone (raw units out of 512)'),
}


def status_line():
    # same keys and order as formatStatus() in firmware/takeoff_ps5/telemetry.cpp
    left = settings['max_speed']   # stick held fully forward
    right = left * 0.9             # a bit slower, so it curves
    return ('link=wifi:192.168.4.1 pad=1 armed=1 acc=0 L=%.2f R=%.2f '
            'base=90.0 elbow=120.0 claw=150.0 preset=none heap=171234 reset=power-on' % (left, right))


def run_command(text):
    """Very small copy of handleCommand(): returns a list of reply lines."""
    if text == 'dump':
        lines = []
        for name in settings:
            low, high, info = details[name]
            lines.append('%s=%.3f  [%.2f..%.2f]  %s' % (name, settings[name], low, high, info))
        return lines
    if '=' in text:
        name, value = text.split('=', 1)
        if name not in settings:
            return ['unknown setting: %s (send dump for list)' % name]
        settings[name] = float(value)
        return ['%s=%.3f' % (name, settings[name])]
    if text in settings:
        return ['%s=%.3f' % (text, settings[text])]
    return ['unknown command: %s (send help)' % text]


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):   # called by HTTPServer for every GET request
        url = urlparse(self.path)
        if url.path == '/status':
            body = status_line()
        elif url.path == '/cmd':
            text = parse_qs(url.query).get('c', [''])[0]
            body = '\n'.join(run_command(text)) + '\n'
        else:
            self.send_response(404)
            self.end_headers()
            return
        self.send_response(200)
        self.send_header('Content-Type', 'text/plain')
        self.end_headers()
        self.wfile.write(body.encode('utf-8'))

    def log_message(self, *args):   # keep the terminal quiet
        pass


if __name__ == '__main__':
    print('Fake rover on http://localhost:8080  (Ctrl+C to stop)')
    HTTPServer(('', 8080), Handler).serve_forever()