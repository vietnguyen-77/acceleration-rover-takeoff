"""Talks to the rover over Wi-Fi (firmware TUNING_MODE 1). Plain Python, no ROS.

The rover serves:
  GET /status  -> one status line, like "link=wifi:192.168.4.1 pad=1 armed=1 ..."
  GET /cmd?c=<text> -> runs <text> like a typed Serial command, returns the reply lines
"""
import urllib.parse
import urllib.request


class WebLink:
    def __init__(self, base_url='http://192.168.4.1', timeout=0.5):
        self.base_url = base_url.rstrip('/')   # drop a trailing "/" so paths join cleanly
        self.timeout = timeout                 # seconds to wait before giving up

    def _get(self, path, timeout):
        """GET base_url + path and return the body as text."""
        with urllib.request.urlopen(self.base_url + path, timeout=timeout) as response:
            return response.read().decode('utf-8', errors='replace')

    def status(self):
        """The current status line. Raises OSError if the rover can't be reached."""
        return self._get('/status', self.timeout).strip()

    def command(self, text):
        """Send one command (e.g. "max_speed=0.8"); return its reply lines as a list.
        Raises OSError if the rover can't be reached."""
        query = urllib.parse.quote(text.strip())       # "max_speed=0.8" -> "max_speed%3D0.8"
        body = self._get('/cmd?c=' + query, max(self.timeout, 2.0))   # "dump" can be long
        lines = []
        for line in body.splitlines():
            if line.strip():          # skip blank lines
                lines.append(line)
        return lines


# Quick test without ROS: python3 web_link.py [url]
if __name__ == '__main__':
    import sys
    url = 'http://192.168.4.1'
    if len(sys.argv) > 1:
        url = sys.argv[1]
    link = WebLink(url)
    try:
        print('status:', link.status())
        for reply in link.command('max_speed'):
            print('reply: ', reply)
    except OSError as e:
        print('rover not reachable at %s (%s)' % (url, e))