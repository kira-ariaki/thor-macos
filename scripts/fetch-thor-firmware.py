#!/usr/bin/env python3
"""Download the firmware files that are specific to the AYN Thor and check each against its SHA-256.

usage: fetch-thor-firmware.py [--check] [--device DIR]

Sources: the Armada repository at a fixed commit, and linux-firmware for the GPU ZAP file. Nothing is
taken from a device. A file with a wrong hash is never kept. --check downloads nothing and exits 1 when
a file is missing or wrong. The files stay local: .gitignore keeps them out of the repository.
"""
import argparse
import hashlib
from pathlib import Path
import urllib.request

ARMADA = ('https://raw.githubusercontent.com/armada-os/armada/cbd7f4d0e3d654a880a814ea7e2cfe621c12ebf6/'
          'system_files/usr/lib/firmware/')
LINUX = 'https://gitlab.com/kernel-firmware/linux-firmware/-/raw/main/'
WIFI = 'ath12k/WCN7850/hw2.0/'
# (url, sha256, destinations below the device repository)
FILES = [
    (ARMADA + WIFI + 'amss.bin', '5660a1aa3db12716b42c687b0c88ef4f6ac80bd46e42cfe3636ed332d3f6e6ee',
     ['.cache/firmware/wcn7850/amss.bin', 'firmware/wcn7850/amss.bin']),
    (ARMADA + WIFI + 'm3.bin', 'ff40c57556c2fac552ac192c6e2ad59689fd8f50c9f9bcc997d13623c2bcee86',
     ['.cache/firmware/wcn7850/m3.bin', 'firmware/wcn7850/m3.bin']),
    (ARMADA + WIFI + 'board-2.bin', '8cc9a64baf68681ece5e26a8445630749eccbfb4517bdbf6802856787afa7c2d',
     ['.cache/firmware/wcn7850/board-2.bin', 'firmware/wcn7850/board-2.bin']),
    (ARMADA + 'qcom/vpu/vpu30_p4.mbn', 'f59fec39dc69b34130fbf0b5cd72db266e585071324a1a3e384146bb19f53e66',
     ['.cache/firmware/qcom/sm8550/thor/vpu30_p4.mbn']),
    (ARMADA + 'qcom/sm8550/ayn/thor/aw883xx_acf.bin', 'ecb5419011078e9178d25963ed788003c11c2c5b12cbcfaa8a98ce7eff3028af',
     ['.cache/firmware/qcom/sm8550/thor/aw883xx_acf.bin']),
    (ARMADA + 'qcom/sm8550/ayn/thor/adsp.mbn', 'e771ab967310bc210147d5d0f9e455802c35564584d1ed26e64a2eb4e9c2470c',
     ['.cache/firmware/qcom/sm8550/thor/adsp.mbn']),
    (ARMADA + 'qcom/sm8550/ayn/thor/adsp_dtb.mbn', '660fd8f2051bd2dd8694d1b36b70bc339faf6d86b0f80462395e8d229f376477',
     ['.cache/firmware/qcom/sm8550/thor/adsp_dtb.mbn']),
    (LINUX + 'qcom/sm8550/a740_zap.mbn', '386bbdc25ae94a9398e33e7580eecfdcef6c472682a1e3123e1374bcffe7cde3',
     ['.cache/firmware/sheng-gpu/qcom/sm8550/thor/a740_zap.mbn']),
]


def good(path, digest):
    return path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest() == digest


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--device', type=Path, default=Path(__file__).resolve().parents[1])
    args = parser.parse_args()
    failed = 0
    for url, digest, names in FILES:
        missing = [name for name in names if not good(args.device / name, digest)]
        if missing and args.check:
            failed += len(missing)
            print('\n'.join('MISSING  ' + name for name in missing))
            continue
        if missing:
            request = urllib.request.Request(url, headers={'User-Agent': 'thor-firmware'})
            with urllib.request.urlopen(request, timeout=120) as reply:
                data = reply.read()
            if hashlib.sha256(data).hexdigest() != digest:
                failed += 1
                print('WRONG    ' + url)
                continue
            for name in missing:
                target = args.device / name
                target.parent.mkdir(parents=True, exist_ok=True)
                part = target.with_name(target.name + '.part')
                part.write_bytes(data)
                part.replace(target)
        print('\n'.join('ok       ' + name for name in names))
    raise SystemExit(1 if failed else 0)


if __name__ == '__main__':
    main()
