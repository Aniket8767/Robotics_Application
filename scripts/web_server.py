#!/usr/bin/env python3
"""Static file server for the dashboard (replaces `python3 -m http.server`).

Same as the standard library server, plus `Cache-Control: no-store`, so a browser
always loads the current page and scripts after the image is updated.

    python3 web_server.py <port> <directory>
"""

from __future__ import annotations

import functools
import sys
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer


class NoStoreHandler(SimpleHTTPRequestHandler):
    def end_headers(self) -> None:
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def log_message(self, format: str, *args) -> None:  # keep the container log for the robot
        pass


def make_server(host: str, port: int, directory: str) -> ThreadingHTTPServer:
    return ThreadingHTTPServer((host, port), functools.partial(NoStoreHandler, directory=directory))


def main() -> None:
    port, directory = int(sys.argv[1]), sys.argv[2]
    make_server("0.0.0.0", port, directory).serve_forever()


if __name__ == "__main__":
    main()
