#!/usr/bin/env python3
"""T59: deliberate breaks of ThorTelemetry.cpp that thor-telemetry-no-access.py --source-only must refuse. argv: board root."""
import pathlib, shutil, subprocess, sys, tempfile
root = pathlib.Path(sys.argv[1]); pkg = root / 'package'; tool = root / 'tools/thor-telemetry-no-access.py'
READ = '    collect(in);\n'
BREAKS = [
    ('nothing, in a copy', READ, READ),   # has to pass: a file missing from the copy would also end with 1
    ('GMU read in the handler', READ, READ + '    gColdDevice.io.read32(gColdDevice.io.cookie, ShengGmuCore, kGmuReg(0x1f844), &t.reads);\n'),
    ('physical read', READ, READ + '    t.reads = ml_phys_read_word(0x3d00000);\n'),
    ('volatile pointer load', READ, READ + '    t.reads = *(volatile uint32_t *)in.idle.ns[0];\n'),
    ('store to a board word', READ, READ + '    native_gpu_perf_vote[0] = 8;\n'),
    ('store to a battery word', READ, READ + '    native_thor_batt[0] = 0;\n'),
    ('writable sysctl', 'CTLFLAG_RD |', 'CTLFLAG_RW |'),
    ('write not refused', 'if (req->newptr) return EPERM;', ''),
    ('partial copy-out', 'if (!plan) return SYSCTL_OUT(req, &t, sizeof t);', 'if (!plan) return SYSCTL_OUT(req, &t, req->oldlen);'),
    ('short buffer accepted', 'if (plan < 0) return ENOMEM;', ''),
    ('starts before 60 s', 'if (now < THOR_TELE_START_MS) return;', ''),
    ('no oid_descr', 's->oid.oid_descr = ', 's->oid.oid_fmt = '),
    ('SPMI lock', READ, READ + '    thor_spmi_lock();\n'),
    ('second use of the fan error word', READ, READ + '    t.reads = native_thor_fan[TF_SPMI_ERR];\n'),
    ('boot argument', READ, READ + '    PE_parse_boot_argn("gpu-dcvs", &t.reads, 4);\n'),
]
def run(d):
    return subprocess.run([sys.executable, str(tool), '--source-only', str(d)], capture_output=True, text=True).returncode
bad = run(pkg) != 0
print('unchanged:', 'REFUSED' if bad else 'passes')
for name, old, new in BREAKS:
    with tempfile.TemporaryDirectory() as t:
        for f in ('ThorTelemetry.cpp', 'ThorTelemetryFill.h', 'ThorTelemetryBatt.h', 'ThorTelemetry.h'):
            shutil.copy(pkg / f, t)
        src = pathlib.Path(t) / 'ThorTelemetry.cpp'; s = src.read_text()
        assert s.count(old) == 1, name
        src.write_text(s.replace(old, new)); rc = run(t)
        want = int(old != new)
        print(f'{name}:', ('passes', 'refused')[want] if rc == want else f'WRONG rc={rc}'); bad |= rc != want
raise SystemExit(bad)
