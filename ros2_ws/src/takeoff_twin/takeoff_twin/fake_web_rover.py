"""A pretend rover web server for testing on the laptop

It answers /status and /cmd like the firmware does (TUNING_MODE 1), with made-up values.
  python3 fake_web_rover.py > serves http://localhost:8080
Then, in another terminal:
  python3 web_link.py http://localhost:8080
"""
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import parse_qs, urlparse

# a few settings so "name", "name=value" and "dump" have something to show
settings = {'max_speed': 0.8, 'turn_rate': 0.6, 'deadzone': 55.0}


def status_line():
    # same keys and order as formatStatus() in firmware/takeoff_ps5/telemetry.cpp
    return ('link=wifi:192.168.4.1 pad=1 armed=1 acc=0 L=0.50 R=0.45 '
            'base=90.0 elbow=120.0 claw=150.0 preset=none heap=171234 reset=power-on')


def run_command(text):
    """Very small copy of handleCommand(): returns a list of reply lines."""
    if text == 'dump':
        lines = []
        for name in settings:
            lines.append('%s=%.3f' % (name, settings[name]))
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