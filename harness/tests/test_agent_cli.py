"""Exercise provider discovery without contacting any provider."""
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT.parent / "robot-env-protocol")]
from rah import improve


class AgentCliTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name)
        env = patch.dict(os.environ, {"HOME": tmp.name, "PATH": "", "ARMATURE_CODEX_BIN": ""})
        env.start()
        self.addCleanup(env.stop)

    def test_override_and_path(self):
        cli = self.home / "codex"
        cli.write_text("#!/bin/sh\ncat\n")
        cli.chmod(0o700)
        os.environ["PATH"] = str(self.home)
        self.assertEqual(improve._resolve_cli("codex"), str(cli))
        os.environ["ARMATURE_CODEX_BIN"] = "relative"
        with self.assertRaisesRegex(ValueError, "absolute"):
            improve._resolve_cli("codex")
        os.environ["ARMATURE_CODEX_BIN"] = sys.executable
        self.assertEqual(improve._resolve_cli("codex"), sys.executable)

    @patch.object(improve.platform, "machine", return_value="arm64")
    @patch.object(sys, "platform", "darwin")
    def test_only_active_extension(self, machine):
        folder = self.home / ".vscode/extensions"
        location = "openai.chatgpt-1.2.3-darwin-arm64"
        cli = folder / location / "bin/macos-aarch64/codex"
        cli.parent.mkdir(parents=True)
        cli.write_text("#!/bin/sh\n/bin/cat\n")
        cli.chmod(0o700)
        def installed(path):
            return str(cli) if path == str(cli) else None
        with patch.object(improve.shutil, "which", side_effect=installed):
            for name in ("openai.chatgpt-../" + location, "openai.chatgpt-missing", location):
                entries = [{"identifier": {"id": "openai.chatgpt"}, "relativeLocation": name}]
                (folder / "extensions.json").write_text(json.dumps(entries))
                if name != location:
                    with self.assertRaisesRegex(ValueError, "ARMATURE_CODEX_BIN"):
                        improve._resolve_cli("codex")
                else:
                    self.assertEqual(improve._ask(["codex"], "test", 5), "test")
