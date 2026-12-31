# macOS on the AYN Thor

[![Status: early](https://img.shields.io/badge/status-early-orange)](docs/install.md#what-has-been-tested)
[![macOS 27.3 (26C5035r)](https://img.shields.io/badge/macOS-27.3%20(26C5035r)-black?logo=apple)](docs/install.md#requirements)
[![Device: AYN Thor (QCS8550)](https://img.shields.io/badge/device-AYN%20Thor%20(QCS8550)-blue)](docs/install.md#requirements)
[![License: BSD-2-Clause-Patent and others](https://img.shields.io/badge/license-BSD--2--Clause--Patent%20and%20others-green)](NOTICE.md)
[![Last commit](https://img.shields.io/github/last-commit/kira-ariaki/thor-macos)](https://github.com/kira-ariaki/thor-macos/commits/main)

Board support for running macOS 27.3 natively on the AYN Thor (QCS8550), based on [UniXNU](https://github.com/UniXNU/UniXNU) and derived from [UniXNU-sheng](https://github.com/UniXNU/UniXNU-sheng).

**Early. The install procedure in [docs/install.md](docs/install.md) has not been run on a device from start to finish.** One Thor has started builds from this repository, including a first start on new Data. The partition script has only been rehearsed on a disk image. Installing needs a separate partition on internal storage, and a mistake there can erase the device.

macOS sits beside Armada and is started by OpenABL. The keyboard and trackpad on the bottom screen come from [PocketDeck](https://github.com/kira-ariaki/pocketdeck), which the install guide builds and adds.

## Status on the one tested device

| Area | State |
| --- | --- |
| Both displays, GPU | works; heavy load runs hot |
| Touch, gamepad, power and volume keys | works |
| Wi-Fi | works; licence of the upstream driver is unsettled, see NOTICE.md |
| Bluetooth | a keyboard was paired; audio not tested |
| Speakers | works at a limited volume |
| Fan and thermal power-off | works |
| Battery level, charging | works |
| Stick lights | works |
| microSD | only tested with an empty slot |
| USB host, external display | not finished |
| Rumble | not working |
| Apple account sign-in, AirDrop | not enabled, not tested |

## Not included

No Apple software, IPSW, kernel, boot image, signed policy file or vendor firmware is in this repository. You supply them. Comments that cite `docs/thor-*.md` refer to private working notes.

## Layout

- `package/Thor*`: Thor drivers and their host tests
- `dts/thor.dts`, `configs/thor_macos_defconfig`, `board.toml`: board configuration
- `patches/`: XNU patches
- `patches-external/`: one patch per UniXNU repository, with the commit each applies to in `pins.txt`
- `scripts/fetch-thor-sources.sh`: clones the pinned sources beside this repository and applies those patches
- `scripts/build-thor-loader.sh`: builds the Thor loader, `DarwinBoot.efi`
- `scripts/fetch-thor-firmware.py`: downloads the Thor's firmware files and checks their hashes
- `scripts/pack-thor-esp.py`: makes the file set for the MACOS_ESP partition
- `scripts/device/`: partition and install scripts that run on the Thor, in Armada
- `docs/install.md`: install, return to Armada, recovery, and what was tested
- `docs/upstream-sheng-README.md`: README of the repository this is derived from

Files named `S9u*` come from a sibling SM8550 port and are shared by this build.

Licences: [LICENSE](LICENSE) and [NOTICE.md](NOTICE.md). No warranty.
