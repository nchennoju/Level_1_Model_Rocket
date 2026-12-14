"""Windows runtime layout checks without launching Java."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

from engine import installation


class InstallationTests(TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.home = Path(temp.name) / "Program Files" / "OpenRocket"
        env = patch.dict(os.environ, OPENROCKET_HOME=str(self.home), JAVA_HOME="")
        env.start()
        self.addCleanup(env.stop)

    def make(self, name):
        path = self.home / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.touch()
        return path

    def test_legacy(self):
        jar = self.make("OpenRocket.jar")
        dll = self.make("jre/bin/server/jvm.dll")
        self.assertEqual(installation(), (jar, dll))

    def test_versioned_jar(self):
        self.make("OpenRocket.jar")
        jar = self.make("jar/OpenRocket-24.12.jar")
        dll = self.make("runtime/bin/server/jvm.dll")
        self.assertEqual(installation(), (jar, dll))
        os.environ["OPENROCKET_HOME"] = str(jar.parent)
        self.assertEqual(installation(), (jar, dll))

    def test_java_home(self):
        with self.assertRaisesRegex(ValueError, "OPENROCKET_HOME"):
            installation()
        jar = self.make("jar/OpenRocket-24.12.jar")
        with self.assertRaisesRegex(ValueError, "JAVA_HOME"):
            installation()
        dll = self.make("external-java/bin/server/jvm.dll")
        os.environ["JAVA_HOME"] = str(self.home / "external-java")
        self.assertEqual(installation(), (jar, dll))