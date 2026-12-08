"""A native engine that stops without a message is reported with how it
ended and the operation it was running (#583): a process killed for memory
used to end the run with "native simulation ended before expected output"."""

import importlib.util
import os
from pathlib import Path
import sys
import tempfile
import unittest

from camlib._runtime import executable
from camlib.simulation import Simulation, SimulationError, _ended_without_output

ROOT = Path(__file__).resolve().parents[2]

# Hands the run to the real engine, but on the "operations" command (the
# operations are then planned) stops the engine and then itself with
# SIGKILL, as the out-of-memory killer does, between whole frames.
RELAY = """
import os, signal, subprocess, sys
engine = subprocess.Popen([{engine!r}], stdin=subprocess.PIPE)
for line in sys.stdin.buffer:
    if b'"command":"operations"' in line:
        engine.kill()
        engine.wait()
        os.kill(os.getpid(), signal.SIGKILL)
    engine.stdin.write(line)
    engine.stdin.flush()
"""


class _Ended:
    def __init__(self, code):
        self.code = code

    def wait(self, timeout=None):
        return self.code


def facing():
    spec = importlib.util.spec_from_file_location("facing_example", ROOT / "python/tests/support/facing.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.facing_job()


class EngineExitTest(unittest.TestCase):
    def test_an_exit_status_and_the_operation_are_said(self):
        self.assertEqual(
            _ended_without_output(_Ended(3), dict(id="geo", kind="geodesic")),
            "the native engine (cam-sim-stream) exited with status 3 while running operation 'geo' (geodesic) "
            "without a message",
        )

    @unittest.skipIf(os.name == "nt", "a negative return code is a signal on POSIX only")
    def test_how_it_ended_and_the_operation_are_said(self):
        geo = dict(id="geo", kind="geodesic")
        killed = _ended_without_output(_Ended(-9), geo)
        self.assertIn("was killed by SIGKILL while running operation 'geo' (geodesic)", killed)
        self.assertIn("out-of-memory killer", killed)
        self.assertIn("CAMLIB_MEMORY_BUDGET_BYTES", killed)
        self.assertNotIn("out-of-memory", _ended_without_output(_Ended(-15), geo))
        self.assertIn("killed by SIGTERM", _ended_without_output(_Ended(-15), geo))
        self.assertEqual(
            _ended_without_output(_Ended(3), None),
            "the native engine (cam-sim-stream) exited with status 3 without a message",
        )

    @unittest.skipIf(os.name == "nt", "SIGKILL is POSIX")
    def test_an_engine_killed_while_planning_names_the_operation(self):
        engine = os.environ.get("CAMLIB_TEST_ENGINE") or str(executable("cam-sim-stream"))
        with tempfile.TemporaryDirectory() as folder:
            relay = Path(folder) / "relay"
            relay.write_text(f"#!{sys.executable}\n" + RELAY.format(engine=engine))
            relay.chmod(0o755)
            with Simulation(**facing(), executable=relay) as sim:
                with self.assertRaises(SimulationError) as raised:
                    for _ in sim.run_operations():
                        pass
        message = str(raised.exception)
        self.assertIn("the native engine (cam-sim-stream) was killed by SIGKILL", message)
        self.assertIn("while running operation 'face' (facing)", message)
        self.assertIn("out-of-memory killer", message)


if __name__ == "__main__":
    unittest.main()
