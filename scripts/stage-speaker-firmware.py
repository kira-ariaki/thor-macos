#!/usr/bin/env python3
"""Stage the AYN Thor's amplifier configuration (ACF) for the Data addon, under the path package/ThorSpk.cpp reads. The file is the
"Speakers" entry of proprietary-files.txt, put by hand into .cache/firmware/ (it never enters a repository); a file with another SHA-256
stops the build. Without the file the build goes on and the speakers stay off. OUTPUT gets <prefix>/ and report.json."""
import argparse
import os
from pathlib import Path

from stage_firmware import ROOT, stage

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('output', type=Path)
p.add_argument('--source', type=Path, default=ROOT / '.cache/firmware', help='the extracted firmware (default .cache/firmware)')
a = p.parse_args()
os.environ['UNIXNU_ALLOW_MISSING_FIRMWARE'] = '1'
stage('Speakers', 'package/ThorSpk.cpp', 'kAmpFile', a.output, a.source, 'speaker amplifier file')
