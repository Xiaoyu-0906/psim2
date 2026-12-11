"""Exercise the executable, the shared cache and SUMO-style option precedence."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import gzip
import os
import shutil
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
LAUNCHER = ROOT / "tools/psim2-sumo"
# One self-contained, straight road. No SUMO installation is needed.
NETWORK = """<net version="1.20"><edge id="ab" from="a" to="b"><lane id="ab_0" index="0"
speed="10" length="100" shape="0,0 100,0"/></edge>
<junction id="a" type="dead_end" x="0" y="0" incLanes="" intLanes="" shape="0,0"/>
<junction id="b" type="dead_end" x="100" y="0" incLanes="ab_0" intLanes="" shape="100,0"/></net>"""


class Launcher(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        # The launcher sees the physical working directory, as sumo does. Resolve a symlinked
        # temporary directory (macOS /var) so expected relative paths do not depend on TMPDIR.
        self.root = Path(self.tmp.name).resolve()
        self.input = self.root / "config"
        self.input.mkdir()
        self.net = self.input / "road.net.xml"
        self.net.write_text(NETWORK)
        self.cwd = self.root / "cwd"
        self.cwd.mkdir()
        self.cache = self.root / "cache"
        self.env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1", PSIM2_CACHE_DIR=str(self.cache))

    def launch(self, *args):
        return subprocess.run([LAUNCHER, *args], env=self.env, cwd=self.cwd,
                              capture_output=True, text=True, timeout=15)

    def test_configuration(self):
        cfg = self.input / "road.sumocfg"
        cfg.write_text('<configuration><input><net-file value="road.net.xml"/><route-files value="missing.xml"/>'
                       '</input><time><end value="20"/></time></configuration>')
        for index in range(2):
            (self.cwd / f"r{index}.xml").write_text("<routes/>")
        r = self.launch("-c", cfg, "--route-files=r0.xml,r1.xml", "-b 2", "-e3", "--start", "--no-warnings=yes")
        self.assertEqual((r.returncode, r.stderr), (0, ""))
        self.assertEqual(sorted(p.name for p in self.cwd.iterdir()), ["r0.xml", "r1.xml"])

    def test_xml_stream_destinations(self):
        for token in ("stdout", "stderr"):
            result = self.launch("-n", self.net, "-e", "1", "--fcd-output", token, "--no-warnings")
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("<fcd-export", getattr(result, token))
            self.assertFalse((self.cwd / token).exists())

    def test_append_files(self):
        (self.input / "first.xml").write_text("<routes/>")
        (self.cwd / "second.xml").write_text("<routes/>")
        cfg = self.input / "scenario.sumocfg"
        cfg.write_text('<configuration><input><net-file value="road.net.xml"/><route-files value="first.xml"/></input></configuration>')
        r = self.launch("-c", cfg, "+r", "second.xml", "+e", "2")
        self.assertEqual((r.returncode, r.stderr), (0, ""))
        r = self.launch("-c", cfg, "+r", "second.xml", "-r", "second.xml")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("already set", r.stderr)

    def test_explicit_template_defaults(self):
        r = self.launch("-n", self.net, "-e1", "--time-to-teleport.highways=00:00:00",
                        "--routing-algorithm=dijkstra", "--mesosim=off", "--save-state.prefix=state")
        self.assertEqual((r.returncode, r.stderr), (0, ""))
        r = self.launch("-n", self.net, "-e1", "--time-to-teleport.highways=-0.0", "--weights.tls-penalty=-0.0")
        self.assertEqual((r.returncode, r.stderr), (0, ""))
        for opt in ("--routing-algorithm=astar", "--time-to-teleport.highways=0.5", "--save-state.prefix=custom"):
            r = self.launch("-n", self.net, "-e1", opt)
            self.assertEqual(r.returncode, 1, r.stderr)
            self.assertIn("not implemented", r.stderr)

    def test_save_configuration_and_output_prefix(self):
        nested = self.cwd / "saved"
        nested.mkdir()
        (self.cwd / "001").mkdir()
        (self.input / "first.xml").write_text("<routes/>")
        (self.cwd / "two & more.xml").write_text("<routes/>")
        cfg = self.input / "base.sumocfg"
        cfg.write_text('<configuration><input><net-file value="road.net.xml"/><route-files value="first.xml"/>'
                       '</input></configuration>')
        saved = nested / "run.sumocfg"
        args = ["-c", cfg, "+r", "two & more.xml", "--output-prefix", "001/",
                "--tripinfo-output", "trip.xml.gz", "--end", "2", "--save-configuration"]
        r = self.launch(*args, saved)
        self.assertEqual((r.returncode, r.stderr), (0, ""))
        self.assertFalse(self.cache.exists())
        doc = ET.parse(saved)
        self.assertEqual(doc.find("input/route-files").get("value"), "../../config/first.xml,../two%20&%20more.xml")
        self.assertEqual(doc.find("output/tripinfo-output").get("value"), "../trip.xml.gz")
        self.assertIsNone(doc.find(".//save-configuration"))
        r = self.launch("-c", saved)
        self.assertEqual((r.returncode, r.stderr), (0, ""))
        with gzip.open(self.cwd / "001/trip.xml.gz") as f:
            self.assertEqual(ET.parse(f).getroot().tag, "tripinfos")
        for relative in (False, True):
            r = self.launch("-n", self.net, "--save-configuration", saved,
                            "--save-configuration.relative=" + str(relative))
            self.assertEqual(r.returncode, 0, r.stderr)
            value = ET.parse(saved).find("input/net-file").get("value")
            self.assertEqual(Path(value).is_absolute(), not relative)
            self.assertEqual((nested / value).resolve(), self.net)
        r = self.launch("-n", self.net, "--save-configuration", "-")
        self.assertEqual(ET.fromstring(r.stdout).tag, "sumoConfiguration")
        r = self.launch("-n", self.net, "-e1", "--output-prefix", "001/", "--tripinfo-output", "stdout")
        self.assertIn("<tripinfos", r.stdout)
        r = self.launch("-n", self.net, "-e1", "--output-prefix", "xTIME_", "--tripinfo-output", "dated.xml.gz")
        self.assertEqual(r.returncode, 0, r.stderr)
        dated, = self.cwd.glob("*dated.xml.gz")
        self.assertRegex(dated.name, r"^x\d{4}(-\d{2}){5}_dated\.xml\.gz$")

    def test_unavailable_additional_output(self):
        add = self.input / "requests.xml.gz"
        with gzip.open(add, "wt") as f:
            f.write('<additional><edgeData id="d" file="weights.xml"/><inductionLoop id="a" lane="ab_0" '
                    'pos="10" file="loops.xml"/><inductionLoop id="b" lane="ab_0" pos="20" file="loops.xml"/>'
                    '<e3Detector id="e" file="e3.xml"><detEntry lane="ab_0" pos="5"/><detExit lane="ab_0" '
                    'pos="90"/></e3Detector><timedEvent type="SaveTLSStates" source="t" dest="tls.xml"/>'
                    '<instantInductionLoop id="n" lane="ab_0" pos="30" file="NUL"/><WAUT refTime="0" id="w" '
                    'startProg="0"><wautSwitch time="10" to="off"/></WAUT><vaporizer id="ab" from="0" end="5"/>'
                    '</additional>')
        args = ["-n", self.net, "-a", add, "-e1"]
        strict = self.launch(*args, "--no-warnings")
        self.assertEqual(strict.returncode, 1)
        self.assertIn("requested additional outputs are not implemented: e3Detector (1), edgeData (1), "
                      "inductionLoop (2), timedEvent (1); additional elements are not implemented: "
                      "WAUT (1), vaporizer (1).", strict.stderr)
        discarded = self.input / "discarded.add.xml"
        discarded.write_text('<additional><inductionLoop id="q" lane="ab_0" pos="40" file="NUL"/></additional>')
        r = self.launch("-n", self.net, "-a", discarded, "-e1")
        self.assertEqual((r.returncode, r.stderr), (0, ""))
        allow = self.launch(*args, "--psim2.allow-unsupported")
        self.assertEqual(allow.returncode, 0, allow.stderr)
        self.assertEqual(allow.stderr.count("Warning:"), 1)
        quiet = self.launch(*args, "--psim2.allow-unsupported", "--no-warnings")
        self.assertEqual((quiet.returncode, quiet.stderr), (0, ""))

    def test_policy(self):
        for args,code,word in [
            (["--made-up"], 1, "No option"), (["--mesosim"], 1, "not implemented"),
            (["--mesosim", "--psim2.allow-unsupported"], 0, "Warning:"),
            (["--verbose", "--no-warnings", "off"], 0, "Warning:"),
            (["--no-step-log=invalid"], 1, "invalid"), (["-b0", "--begin=2"], 1, "already set"),
        ]:
            r = self.launch("-n", self.net, *args)
            self.assertEqual(r.returncode, code, r.stderr)
            self.assertIn(word, r.stderr)
        # sumo accepts GUI-only and console-quieting options without a message. psim2 already complies.
        # The rerouting thread count only sets sumo's own parallelism.
        r = self.launch("-n", self.net, "--start", "--window-size", "800,600", "--no-step-log", "--duration-log.disable",
                        "--device.rerouting.threads", "4")
        self.assertEqual((r.returncode, r.stderr), (0, ""))

    def test_shared_cache(self):
        # Stage the real launcher. A test-only engine entry serializes simulations while
        # all eight independent launcher processes prepare the same cold conversion concurrently.
        tools = self.root / "tools"
        tools.mkdir()
        for filename in ("psim2-sumo", "sumo_launcher.py", "sumo-options.tsv", "psim2scen.py", "psim2net.py", "mapmatch.py"):
            shutil.copy2(ROOT / "tools" / filename, tools / filename)
        stage = self.root / "psim2"
        stage.mkdir()
        gate = stage / "psim2"
        gate.write_text("#!/usr/bin/env python3\nimport fcntl,sys,subprocess,os\n"
                        "with open(os.environ['TEST_SLOT'], 'a+') as lock:\n"
                        "    fcntl.flock(lock, fcntl.LOCK_EX)\n"
                        "    sys.exit(subprocess.call([os.environ['TEST_ENGINE'], *sys.argv[1:]]))\n")
        gate.chmod(0o755)
        def launch(_):
            env = dict(self.env, TEST_ENGINE=str(ROOT / "psim2/psim2"), TEST_SLOT=str(stage / "slot"))
            return subprocess.run([tools / "psim2-sumo", "-n", self.net, "-e", "2"], env=env,
                                  cwd=self.cwd, capture_output=True, text=True, timeout=30)
        with ThreadPoolExecutor(max_workers=8) as pool:
            for r in pool.map(launch, range(8)):
                self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(len(list(self.cache.glob("*.psim2"))), 1)
        self.assertFalse(any(self.cwd.iterdir()))
        old = next(self.cache.glob("*.psim2")).read_bytes()
        self.net.write_text(NETWORK.replace('speed="10"', 'speed="12"'))
        self.assertEqual(self.launch("-n", self.net, "-e", "2").returncode, 0)
        scenes = [p.read_bytes() for p in self.cache.glob("*.psim2")]
        self.assertEqual(len(set(scenes)), 2)
        self.assertIn(old, scenes)


if __name__ == "__main__":
    unittest.main()
