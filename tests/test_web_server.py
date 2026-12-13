"""The dashboard web server must tell browsers not to cache, so an updated page is always loaded."""

import importlib.util
import threading
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("web_server", ROOT / "scripts" / "web_server.py")
web_server = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(web_server)


def test_dashboard_files_are_served_with_no_store(tmp_path):
    (tmp_path / "index.html").write_text("<p>hi</p>", encoding="utf-8")
    server = web_server.make_server("127.0.0.1", 0, str(tmp_path))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{server.server_address[1]}/", timeout=5) as resp:
            assert resp.status == 200
            assert resp.read() == b"<p>hi</p>"
            assert resp.headers["Cache-Control"] == "no-store"
    finally:
        server.shutdown()
        server.server_close()
