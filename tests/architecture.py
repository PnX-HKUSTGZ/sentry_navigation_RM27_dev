"""Run the guide in an isolated tree. No ROS, Gazebo, Git or network required."""

from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/architecture"))
import build


class ArchitectureTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.output = Path(temp.name) / "guide.html"
        self.files = build.sources()
        for stub in (patch.object(build, "OUTPUT", self.output),
                     patch.object(build, "sources", return_value=self.files)):
            stub.start()
            self.addCleanup(stub.stop)
        self.assertEqual(self.command("--sync"), 0)

    def command(self, mode):
        with patch.object(sys, "argv", ["build.py", mode]), redirect_stdout(io.StringIO()):
            return build.main()

    def test_reproducible_page(self):
        self.assertEqual(self.command("--check"), 0)
        old = self.output.read_bytes()
        self.assertEqual(self.command("--sync"), 0)
        self.assertEqual(self.output.read_bytes(), old)
        self.assertNotIn(b"{{data}}", old)
        self.assertNotIn(b'<script src=', old)
        self.assertFalse(build.snapshot()["pending"])
        self.output.write_bytes(old + b" ")
        self.assertEqual(self.command("--check"), 1)

    def test_embedded_training_field(self):
        field = build.snapshot()["terrain"]
        w, h = field["width"], field["height"]
        self.assertEqual(len(field["cells"]), w * h)
        samples = {int(c, 36) for c in field["cells"]}
        self.assertLess(min(samples), 16)
        self.assertGreaterEqual(max(samples), 16)
        self.assertLess(max(samples), 32)
        self.assertEqual(len(field["gates"]), 6)
        for gate in field["gates"]:
            self.assertTrue(0 <= gate["x"] < w and 0 <= gate["y"] < h)
        page = self.output.read_text(encoding="utf-8")
        for asset in ("style.css", "art.js", "field.js", "app.js"):
            self.assertNotIn("{{" + asset + "}}", page)

    def test_parameters_and_new_files_require_review(self):
        old = build.snapshot()
        speed = old["params"]["max_speed"][1].split()[0]
        self.files[build.SIM] = self.files[build.SIM].replace("max_speed: " + speed, "max_speed: 1.23")
        self.files["src/sentry_navigation/src/example.cpp"] = "// new module"
        page, changes, _ = build.assemble(old, preview=True)
        data = json.loads(page.split(build.START)[1].split("</script>")[0])
        self.assertEqual(len(changes), 2)
        self.assertEqual(data["pending"], changes)
        self.assertEqual(data["params"]["max_speed"][1], "1.23 m/s")
        self.assertEqual(self.command("--check"), 1)
        self.assertEqual(self.command("--sync"), 1)
        self.assertEqual(build.snapshot(), old)

    def test_missing_symbol_is_reported_even_before_sync(self):
        old = build.snapshot()
        path, anchor, line = old["nodes"]["plan"]["refs"][0]
        self.assertIn(anchor, self.files[path].splitlines()[line - 1])
        self.files[path] = self.files[path].replace(anchor, "renamed")
        with self.assertRaisesRegex(ValueError, "缺少源码依据"):
            self.command("--check")
        page, _, _ = build.assemble(old, preview=True)
        self.assertIn("缺少源码依据", page)

    def test_bad_edges_and_invalid_order_are_rejected(self):
        old = build.snapshot()

        def validate():
            build.validate(old["views"], old["nodes"], old["stack"], old["changes"], old["params"])

        diagram = old["views"]["overview"]
        diagram["links"].append("unknown>plan")
        with self.assertRaisesRegex(ValueError, "连线有误"):
            validate()
        diagram["links"].pop()
        diagram["order"].pop()
        with self.assertRaisesRegex(ValueError, "讲解顺序"):
            validate()


if __name__ == "__main__":
    unittest.main()
