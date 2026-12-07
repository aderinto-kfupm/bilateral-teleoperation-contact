"""The results store: access control, path checks, no silent data loss.   python test_server.py"""
import base64
import gzip
import io
import json
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
import zipfile
from pathlib import Path

import server


class ServerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root = Path(tempfile.mkdtemp())
        (root / "site").mkdir()
        (root / "site" / "index.html").write_text("hello")
        cls.data = root / "data"
        cls.srv = server.make_server(root / "site", cls.data, 0, "code123", "adminpw")
        threading.Thread(target=cls.srv.serve_forever, daemon=True).start()
        cls.url = f"http://127.0.0.1:{cls.srv.server_port}"

    @classmethod
    def tearDownClass(cls):
        cls.srv.shutdown()

    def call(self, path, body=None, headers=None):
        req = urllib.request.Request(self.url + path, data=body, headers=headers or {})
        try:
            with urllib.request.urlopen(req, timeout=10) as r:
                return r.status, r.read(), r.headers
        except urllib.error.HTTPError as e:
            return e.code, e.read(), e.headers

    def save(self, files, pid="P01", code="code123", zipped=False):
        body = json.dumps(dict(kind="results", pid=pid, files=files)).encode()
        headers = {"X-Code": code}
        if zipped:
            body, headers["Content-Encoding"] = gzip.compress(body), "gzip"
        return self.call("/api/save", body, headers)[0]

    def test_static_has_isolation_headers(self):
        status, body, headers = self.call("/")
        self.assertEqual((status, body), (200, b"hello"))
        self.assertEqual(headers["Cross-Origin-Embedder-Policy"], "require-corp")

    def test_code_is_required(self):
        self.assertEqual(self.save({"participant.json": "{}"}, code="wrong"), 401)
        self.assertEqual(self.call("/api/session?kind=results&study=s1&pid=P01")[0], 401)
        self.assertEqual(self.call("/api/ids?kind=results&study=s1")[0], 401)

    def test_bad_paths_are_refused(self):
        for files, pid in (({"../x.json": "1"}, "P01"), ({"s1/../../x.csv": "1"}, "P01"), ({"s1/x.py": "1"}, "P01"),
                           ({"participant.json": "1"}, "../P01")):
            self.assertEqual(self.save(files, pid=pid), 400, (files, pid))
        self.assertFalse((self.data.parent / "x.json").exists())

    def test_roundtrip_backup_and_download(self):
        self.assertEqual(self.save({"s1/trials.csv": "a\n1\n", "participant.json": "{}"}, pid="P07", zipped=True), 200)
        self.assertEqual(self.save({"s1/trials.csv": "a\n1\n2\n"}, pid="P07"), 200)          # extended: no backup
        self.assertEqual(list(self.data.glob("backup/*/results/P07/s1/*")), [])
        self.assertEqual(self.save({"s1/trials.csv": "a\n9\n"}, pid="P07"), 200)             # replaced: old one kept
        kept = list(self.data.glob("backup/*/results/P07/s1/trials.csv"))
        self.assertEqual(kept[0].read_text(), "a\n1\n2\n")
        _, body, _ = self.call("/api/session?kind=results&study=s1&pid=P07", headers={"X-Code": "code123"})
        self.assertEqual(json.loads(body)["files"]["s1/trials.csv"], "a\n9\n")
        _, body, _ = self.call("/api/ids?kind=results&study=s1", headers={"X-Code": "code123"})
        self.assertIn("P07", json.loads(body)["ids"])
        self.assertEqual(self.call("/admin/results.zip")[0], 401)
        auth = {"Authorization": "Basic " + base64.b64encode(b"admin:adminpw").decode()}
        status, body, _ = self.call("/admin/results.zip", headers=auth)
        self.assertEqual(status, 200)
        self.assertIn("results/P07/s1/trials.csv", zipfile.ZipFile(io.BytesIO(body)).namelist())


if __name__ == "__main__":
    unittest.main()
