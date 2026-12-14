"""The project authoring channel is a short-lived headless process, independent of policy rigs."""

import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

HARNESS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HARNESS.parent / "robot-env-protocol"))

from robot_env_protocol.adapters import resolve_armature_home
from robot_env_protocol.client import BackendError


def cli(*args, data="", code=0):
    reply = subprocess.run([sys.executable, HARNESS / "bin/rah", "author", *args],
                           input=data, text=True, capture_output=True, timeout=45)
    if reply.returncode != code:
        raise AssertionError((reply.returncode, reply.stderr[:500], reply.stdout[:500]))
    return json.loads(reply.stdout)


class AuthorCliTests(unittest.TestCase):
    def test_invalid_request(self):
        for data in ("[]", "{", "{}", '{"op":"run","seed":NaN}'):
            report = cli(code=2, data=data)
            self.assertEqual(report["errors"][0]["code"], "invalid_request")
        report = cli("patch", data='{"op":"inspect"}', code=2)
        self.assertEqual(report["errors"][0]["code"], "invalid_request")

    def test_missing_build(self):
        with tempfile.TemporaryDirectory() as temp:
            report = cli("catalog", "--armature", temp, code=2)
            self.assertEqual(report["errors"][0]["code"], "adapter_error")
            self.assertIn("npm run build", report["errors"][0]["message"])


@unittest.skipUnless(shutil.which("node"), "Requires Node.js")
class AuthorAdapterTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory(prefix="Studio test ")
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.entry = self.root / "dist/armature-experiment.mjs"
        self.entry.parent.mkdir()
        self.out = self.root / "output"
        self.options = ["--armature", self.root, "--out", self.out]

    def test_preserve_failed_run_and_source(self):
        self.entry.write_text("""
import fs from 'node:fs';
const {project,seed,maxSteps}=JSON.parse(fs.readFileSync(0,'utf8'));
console.log(JSON.stringify({ok:false,project,manifest:{seed,maxSteps},result:{status:'failed'}}));
process.exitCode=1;
""")
        project = self.root / "project.json"
        source = '{"name":"Test 💡"}'
        project.write_text(source)
        report = cli("run", "--seed", "7", "--max-steps", "60", "--project", project, *self.options, code=1)
        self.assertNotIn("project", report)
        self.assertEqual(report["manifest"], {"seed": 7, "maxSteps": 60})
        self.assertEqual(json.loads((self.out / "result.json").read_text())["status"], "failed")
        self.assertEqual(json.loads(Path(report["artifacts"]["project"]).read_text()), json.loads(source))
        self.assertEqual(project.read_text(), source)
        self.assertEqual(cli("inspect", *self.options, code=2)["errors"][0]["code"], "io_error")

    def test_summary_preserves_original_project_only_on_disk(self):
        self.entry.write_text("""
const project = {assets:{mesh:{id:"mesh",format:"obj",data:"huge-file"}},
                 entities:[{id:"box",collision:{kind:"mesh-boxes",parts:[{}]}}]};
console.log(JSON.stringify({ok:true,revision:"original",project}));
""")
        report = cli("inspect", "--summary", *self.options)
        self.assertEqual(report["revision"], "original")
        self.assertNotIn("huge-file", json.dumps(report))
        self.assertEqual(report["projectIndex"]["entities"][0]["collision"]["partCount"], 1)
        self.assertEqual(json.loads((self.out / "project.json").read_text())["assets"]["mesh"]["data"], "huge-file")

    def test_timeout_and_invalid_reply_publish_nothing(self):
        self.entry.write_text("setInterval(()=>{},1000)")
        report = cli("run", "--timeout", "0.1", *self.options, code=2)
        self.assertEqual(report["errors"][0]["code"], "timeout")
        self.entry.write_text("console.log('bad output')")
        self.assertEqual(cli("catalog", *self.options, code=2)["errors"][0]["code"], "adapter_error")
        self.entry.write_text("console.log(JSON.stringify({ok:false}))")
        self.assertEqual(cli("catalog", *self.options, code=2)["errors"][0]["code"], "adapter_error")
        self.assertFalse(self.out.exists())

    @unittest.skipUnless(os.name == "posix", "POSIX signals")
    def test_interrupt(self):
        self.entry.write_text("""
import fs from 'node:fs';
fs.writeFileSync(new URL('ready',import.meta.url),'ready');
setInterval(()=>{},1000);
""")
        with subprocess.Popen([sys.executable, HARNESS / "bin/rah", "author", "run", *self.options],
                              text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE) as proc:
            try:
                start = time.monotonic()
                while not (self.entry.parent / "ready").exists():
                    self.assertLess(time.monotonic() - start, 10)
                    time.sleep(0.05)
                proc.send_signal(signal.SIGINT)
                stdout, stderr = proc.communicate(timeout=5)
                self.assertEqual(proc.returncode, 130, stderr)
                self.assertEqual(json.loads(stdout)["errors"][0]["code"], "interrupted")
                self.assertFalse(self.out.exists())
            finally:
                if proc.poll() is None:
                    proc.kill()


class StudioIntegrationTests(unittest.TestCase):
    def test_build_check_repair_and_export(self):
        try:
            home = resolve_armature_home()
        except BackendError as error:
            self.skipTest(str(error))
        if not (home / "dist/armature-experiment.mjs").is_file() or not shutil.which("node"):
            self.skipTest("Build the ARMATURE experiment module to run this integration test.")
        catalog = cli("catalog")["catalog"]
        self.assertIn("pickPlace", catalog["operations"])
        if "library" in catalog["assets"]:
            tray = cli("library", "--query", "lib_tray_large", "--role", "fixture")["library"]
            self.assertEqual(tray["total"], 1)
            self.assertEqual(len(tray["items"][0]["parts"]), 5)
            parts = cli("library", "--role", "part", "--max-grip", "0.03")["library"]
            self.assertTrue(parts["items"])
            self.assertTrue(all(p["grip"] <= 0.03 for p in parts["items"]))
        empty = cli(data='{"op":"inspect"}')
        operations = [
            {"op": "configure", "changes": {"robotId": "panda", "name": "Bench"}},
            {"op": "add", "entity": {"id": "brick", "position": [0.02, 0.02, -0.09]}},
            {"op": "add", "entity": {"id": "goal", "role": "zone", "position": [0.19, 0, -0.09]}},
            {"op": "clone", "id": "brick", "newId": "duplicate"},
            {"op": "pickPlace", "id": "transfer", "object": "brick", "target": "goal"},
        ]

        def patch(report, edits):
            return cli("patch", data=json.dumps({"project": report["project"], "revision": report["revision"],
                                                 "operations": edits}))

        draft = patch(empty, operations)
        invalid = cli("preview", "--request", "-", data=json.dumps({"project": draft["project"]}), code=1)
        self.assertIn("spawn_overlap", {d["code"] for d in invalid["diagnostics"]})
        fixed = patch(draft, [{"op": "remove", "id": "duplicate"}])
        with tempfile.TemporaryDirectory() as temp:
            out = Path(temp) / "run"
            original = Path(temp) / "base.json"
            original.write_text(json.dumps(draft["project"]))
            request = Path(temp) / "request.json"
            request.write_text(json.dumps({"revision": draft["revision"],
                                           "operations": [{"op": "remove", "id": "duplicate"}]}))
            preview = cli("preview", "--project", original, "--request", request)
            self.assertEqual(preview["revision"], fixed["revision"])
            run = cli("run", "--project", original, "--request", request, "--out", out, "--seed", "4")
            self.assertEqual(json.loads(original.read_text()), draft["project"])
            self.assertEqual(run["baseRevision"], draft["revision"])
            self.assertEqual(run["revision"], fixed["revision"])
            self.assertEqual(run["result"]["status"], "succeeded")
            self.assertEqual(run["manifest"]["seed"], 4)
            for key in ("modelHash", "projectHash", "simulatorHash", "runHash"):
                self.assertRegex(run["manifest"][key], r"^[0-9a-f]{64}$")
            project = out / "project.json"
            stale = cli("run", "--project", project, "--request", request, code=1)
            self.assertEqual(stale["errors"][0]["code"], "stale_revision")
            self.assertNotIn("result", stale)
            self.assertTrue(cli("validate", "--project", project)["ok"])
            self.assertTrue(cli("preview", "--project", project)["ok"])
            exported = cli("export", "--project", project)
            self.assertEqual(exported["project"], fixed["project"])
            edited = patch(exported, [{"op": "configure", "changes": {"name": "Human edit"}}])
            again = cli(data=json.dumps({"op": "run", "project": edited["project"], "seed": 4}))
            self.assertEqual(run["result"]["results"], again["result"]["results"])
            self.assertNotEqual(run["manifest"]["projectHash"], again["manifest"]["projectHash"])
            unsupported = cli("run", "--project", project, "--backend", "mujoco", code=2)
            self.assertFalse(unsupported["ok"])
