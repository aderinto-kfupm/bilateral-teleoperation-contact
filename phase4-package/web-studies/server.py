"""Web server of the user studies (standard library only): the static page, with the isolation headers the browser
needs for shared memory, and the results store. The simulation runs in the visitor's browser, never here.

  EXPERIMENTER_CODE   needed to save or resume a session (without it a visitor can only practise)
  ADMIN_PASSWORD      for GET /admin/results.zip (user name "admin")
  SITE_DIR, DATA_DIR  default ./site and ./data; PORT default 8000
"""
import base64
import hmac
import json
import os
import re
import shutil
import tempfile
import time
import zipfile
import zlib
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

KINDS = ("results", "results_test")                   # real data (DualSense) and everything else
PID = re.compile(r"[A-Za-z0-9_-]{1,32}")
REL = re.compile(r"participant\.json|s[1-4]/[A-Za-z0-9_-][A-Za-z0-9_.-]{0,80}\.(json|csv)")
RESUME = ("participant.json", "session.json", "trials.csv", "questionnaire.csv", "timing.csv")
MAX_BODY = 40_000_000
HEADERS = {
    "Cross-Origin-Opener-Policy": "same-origin",
    "Cross-Origin-Embedder-Policy": "require-corp",
    "Cross-Origin-Resource-Policy": "same-origin",
    "Content-Security-Policy": "default-src 'self'; script-src 'self' https://cdn.jsdelivr.net 'wasm-unsafe-eval' 'unsafe-eval'; "
                               "connect-src 'self' https://cdn.jsdelivr.net blob:; img-src 'self' data: blob:; "
                               "style-src 'self'; worker-src 'self' https://cdn.jsdelivr.net; object-src 'none'; frame-ancestors 'none'; base-uri 'none'",
    "X-Content-Type-Options": "nosniff",
    "Referrer-Policy": "no-referrer",
    "Strict-Transport-Security": "max-age=31536000",
    "Cache-Control": "no-cache",                       # revalidate (304) so that a new deployment is picked up at once
}


def save(data, kind, pid, files):
    """Write the files of one participant. Nothing is ever lost: a file that is not simply extended is backed up first."""
    if kind not in KINDS or not PID.fullmatch(pid) or not isinstance(files, dict) or not files:
        raise ValueError("bad request")
    for rel, text in files.items():                    # check everything before writing anything
        if not REL.fullmatch(rel) or ".." in rel or not isinstance(text, str):
            raise ValueError(f"bad file {rel!r}")
    for rel, text in files.items():
        path = data / kind / pid / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        new = text.encode()
        if path.exists():
            old = path.read_bytes()
            if old == new:
                continue
            if not new.startswith(old):
                backup = data / "backup" / time.strftime("%Y%m%d-%H%M%S") / kind / pid / rel
                backup.parent.mkdir(parents=True, exist_ok=True)
                backup.write_bytes(old)
        tmp = path.with_name(f"{path.name}.{os.getpid()}.{time.monotonic_ns()}.tmp")
        tmp.write_bytes(new)
        os.replace(tmp, path)


class Handler(SimpleHTTPRequestHandler):
    extensions_map = {**SimpleHTTPRequestHandler.extensions_map, ".js": "text/javascript", ".whl": "application/zip",
                      ".wasm": "application/wasm"}
    timeout = 120

    def end_headers(self):
        for k, v in HEADERS.items():
            self.send_header(k, v)
        super().end_headers()

    def list_directory(self, path):
        self.send_error(404)

    def reply(self, status, body, kind="application/json", extra=()):
        data = body.encode() if isinstance(body, str) else json.dumps(body).encode()
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(data)))
        for k, v in extra:
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(data)

    def has_code(self):
        code = self.server.code
        return bool(code) and hmac.compare_digest(self.headers.get("X-Code", "").encode("utf-8", "replace"), code.encode())

    def is_admin(self):
        want = "Basic " + base64.b64encode(f"admin:{self.server.admin}".encode()).decode()
        return bool(self.server.admin) and hmac.compare_digest(self.headers.get("Authorization", "").encode("utf-8", "replace"),
                                                               want.encode())

    def do_GET(self):
        url = urlsplit(self.path)
        q = {k: v[0] for k, v in parse_qs(url.query).items()}
        data = self.server.data
        if url.path == "/healthz":
            return self.reply(200, "ok", "text/plain")
        if url.path in ("/api/session", "/api/ids"):
            if not self.has_code():
                return self.reply(401, {"error": "wrong experimenter code"})
            kind, study, pid = q.get("kind", ""), q.get("study", ""), q.get("pid", "")
            if kind not in KINDS or study not in ("s1", "s2", "s3", "s4"):
                return self.reply(400, {"error": "bad request"})
            if url.path == "/api/ids":
                return self.reply(200, {"ids": sorted(d.parent.name for d in (data / kind).glob(f"*/{study}"))})
            if not PID.fullmatch(pid):
                return self.reply(400, {"error": "bad request"})
            names = ["participant.json"] + [f"{study}/{n}" for n in RESUME[1:]]
            files = {n: (data / kind / pid / n).read_text() for n in names if (data / kind / pid / n).is_file()}
            return self.reply(200, {"files": files})
        if url.path == "/admin/results.zip":
            if not self.is_admin():
                return self.reply(401, "login required", "text/plain", [("WWW-Authenticate", 'Basic realm="results"')])
            return self.send_zip()
        return super().do_GET()

    def send_zip(self):
        data = self.server.data
        data.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryFile(dir=data) as tmp:      # on the data disk: the traces are large
            with zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as z:
                for f in sorted(data.rglob("*")):
                    if f.is_file() and f.suffix in (".json", ".csv"):
                        z.write(f, f.relative_to(data).as_posix())
            size = tmp.tell()
            tmp.seek(0)
            self.send_response(200)
            self.send_header("Content-Type", "application/zip")
            self.send_header("Content-Length", str(size))
            self.send_header("Content-Disposition", f'attachment; filename="results-{time.strftime("%Y%m%d-%H%M")}.zip"')
            self.end_headers()
            shutil.copyfileobj(tmp, self.wfile)

    def do_POST(self):
        if urlsplit(self.path).path != "/api/save":
            return self.reply(404, {"error": "not found"})
        if not self.has_code():
            self.close_connection = True
            return self.reply(401, {"error": "wrong experimenter code"})
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= MAX_BODY:
                raise ValueError("too large")
            body = self.rfile.read(length)
            if self.headers.get("Content-Encoding") == "gzip":
                d = zlib.decompressobj(16 + zlib.MAX_WBITS)
                body = d.decompress(body, MAX_BODY)
                if d.unconsumed_tail:
                    raise ValueError("too large")
            req = json.loads(body)
            save(self.server.data, req["kind"], req["pid"], req["files"])
        except (ValueError, KeyError, TypeError, zlib.error) as e:
            self.close_connection = True
            return self.reply(400, {"error": str(e)})
        return self.reply(200, {"ok": True})


def make_server(site, data, port, code, admin):
    server = ThreadingHTTPServer(("0.0.0.0", port), lambda *a: Handler(*a, directory=str(site)))
    server.data, server.code, server.admin = Path(data), code, admin
    return server


if __name__ == "__main__":
    env = os.environ.get
    srv = make_server(env("SITE_DIR", "site"), env("DATA_DIR", "data"), int(env("PORT", "8000")),
                      env("EXPERIMENTER_CODE", ""), env("ADMIN_PASSWORD", ""))
    print(f"[server] listening on :{srv.server_port}; saving {'enabled' if srv.code else 'DISABLED (no EXPERIMENTER_CODE)'}",
          flush=True)
    srv.serve_forever()
