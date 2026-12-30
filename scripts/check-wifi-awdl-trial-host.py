#!/usr/bin/env python3
"""awdlt=1/2: the plan compiled and run, and the places that use it."""
import re
import shutil
import subprocess
import tempfile
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as td:
    exe = Path(td) / "t"
    subprocess.run([shutil.which("clang++") or "c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", str(ROOT / "package"),
                    str(ROOT / "package/tests/wifi_awdl_trial_host.cpp"), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
def code(name): return re.sub(r"//.*", "", (ROOT / "package" / name).read_text())
eth, probe, awdl = code("ShengEthernet.cpp"), code("WifiProbe.cpp"), code("WifiAwdl.cpp")
def need(ok, what):
    if not ok: raise SystemExit("FAIL: " + what)
need(eth.count("gAwdlEnabled = ") == 1 and "gAwdlEnabled = plan.stack;" in eth, "en0 announces AWDL only with the whole stack")
need(eth.count("if (plan.interface)") == 1 and eth.count("sheng_awdl_plan_for(awdl, awdlt)") == 1, "awdl0 is made from the plan")
need(probe.count("board.awdl_trial = sheng_awdl_plan_for(awdl, awdlt).trial;") == 1, "the module gets the plan's level")
need('PE_parse_boot_argn("awdl", &enabled, sizeof enabled) || enabled != 1) return;' in awdl and "awdlt" not in awdl, "the stack starts at awdl=1 only")
print("PASS: awdlt wiring")
