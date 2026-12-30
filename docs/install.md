# Install, return to Armada, recover

Read all of this before the first command. The partition step can make the Thor unbootable or erase it. Back up everything you need from the device first.

## What has been tested

| Step | State |
| --- | --- |
| Partition layout and sizes | in use on one Thor since November 2026; made there with an earlier script |
| `scripts/device/thor-partition.sh` | rehearsed on a disk image holding that Thor's real partition table, including the way back; not run on a device |
| `scripts/device/thor-install.sh` | `esp` and `remove-entry` run on the Thor; `root` only rehearsed on the disk image |
| Root policies and root image | made from the IPSW with the public tools; the image is byte-identical to the one the Thor runs |
| `scripts/prepare-macos-install.py` | not run as a whole for the Thor; its Data seed step was run by hand with the same UniXNU tool |
| Data seed | made from the IPSW in December 2026; the Thor reached the desktop with it |
| Kernel and payload from this repository | started on the Thor on Data from earlier use and on new Data: picture, touch, sound, Wi-Fi and battery level work. Data was kept over restarts with `set-normal` |
| PocketDeck | an earlier build ran on the new Data, including the Accessibility grant and typing a Wi-Fi password; the pinned commit was tested on a Mac only |
| `UNIXNU.EFI` from the pinned UniXNU commit | started on the Thor |
| Boot entry on MACOS_ESP | started macOS from the OpenABL 1.2 menu |

## Requirements

- AYN Thor (QCS8550) with 16 GiB memory and a disk of 123871232 sectors of 4096 bytes. The scripts refuse any other disk size: the sector numbers are also in `board.toml`.
- Armada installed on internal storage, started by OpenABL 1.2, with `ARMADA_ROOT` as partition 20 and last on the disk. At most 298 GiB may be in use on it.
- An Apple silicon Mac with Xcode, about 100 GB free, Python 3.12, and from Homebrew: bison, flex, cmake, dtc, lld, llvm, mtools, ninja, openssl@3, pkgconf, glslang, spirv-headers, spirv-tools. Also rustup and the `ipsw` tool (blacktop/tap/ipsw). This is what the build machine has; a smaller set was not tried.
- A Linux machine or container with clang, lld and Mu_Basecore for the two EFI programs.
- SSH access to Armada from another computer, and a charged battery.

## 1. Fetch sources and firmware

On the Mac, in an empty directory:

```sh
git clone https://github.com/kira-ariaki/thor-macos board
board/scripts/fetch-thor-sources.sh "$PWD/unixnu"
python3 board/scripts/fetch-thor-firmware.py
python3 board/scripts/extract-files.py
```

The firmware comes from the Armada repository, linux-firmware and the mirror named in `proprietary-files.txt`. Every file is checked against its SHA-256.

## 2. Prepare the Apple files

```sh
. board/scripts/thor-env.sh
export UNIXNU_IPSW=/path/to/UniversalMac_27.3_26C5035r_Restore.ipsw
cd unixnu
python3 ./unixnu defconfig -D ../board --os macos-27 thor_macos_defconfig
python3 ../board/scripts/prepare-macos-install.py
```

Source `thor-env.sh` again in every new shell. Without it the build still succeeds, but battery, charging and speakers are missing.

Only build 26C5035r works. The script asks for sudo to make the Data seed. The seed holds the administrator account `unixnu` with the password `admin` and logs in automatically. To use another password, set `UNIXNU_LAB_PASSWORD` before you run the script. Change the default password in System Settings before you turn on Remote Login or any sharing. It also signs the three system images with a key made on your Mac.

Keep the seed file (`runtime/data.dbr`). Each new seed is different, and Data written with one seed is not usable with another.

## 3. Build

```sh
W=$UNIXNU_OUT/thor/macos-27.3-26C5035r/thor_macos
python3 ./unixnu build -D ../board --os macos-27 --data-ramdisk $W/runtime/data.dbr kernel payload
args=()
for n in OS SystemOS App; do args+=(--object "$n.vroot=$W/tree/build/verified-root-$n/hashes.bin"); done
python3 ./unixnu build -D ../board --os macos-27 userdata "${args[@]}"
shasum -a 256 $W/userdata/userdata-root.img
```

Ignore the `fastboot flash userdata` line that the last build prints. On the Thor, `userdata` is a different partition.

On Linux, build `UniXNU.efi` with `package/build.sh -b DEBUG -t CLANGPDB` in the UniXNU checkout, and `DarwinBoot.efi` with `scripts/build-thor-loader.sh`.

## 4. Make the two file sets

On the Mac, build PocketDeck, which gives the Thor a keyboard and a trackpad on the bottom screen:

```sh
../board/scripts/build-pocketdeck.sh
```

It prints the package directory, `$PD` below. Leave `--pocketdeck` out if you always use a USB or Bluetooth keyboard.

```sh
mkdir vol && mcopy -s -i $W/payload/payload.img ::/EFI vol/
python3 ../board/scripts/pack-thor-esp.py --first-start --pocketdeck $PD vol UniXNU.efi DarwinBoot.efi set-first
python3 ../board/scripts/pack-thor-esp.py --pocketdeck $PD vol UniXNU.efi DarwinBoot.efi set-normal
```

`set-first` creates the Data store and erases an existing one at every start. `set-normal` keeps Data. Do not start the payload as the build leaves it: its boot line also erases Data and leaves the fan driver and the thermal guard off.

Both sets contain Apple and vendor files. Do not publish them.

## 5. Partition the Thor

In Armada, as root:

```sh
bash thor-partition.sh check /var/home/thor-backup
```

This writes nothing to the partition table. Copy `/var/home/thor-backup` to another computer, and compare the printed plan with this:

```
20         6545408        90316543   319.6 GiB   ARMADA_ROOT
21        90316544        90578687   1024.0 MiB  MACOS_ESP
22        90578688       123871226   127.0 GiB   MACOS
```

Close all games, connect the charger, then:

```sh
bash thor-partition.sh write /var/home/thor-backup ERASE-RISK
```

`REFUSE` means the partition table was not changed. `FAILED` means it may have been: do not restart, go to Recovery. After `WRITE_OK`, restart into Armada and check that it works before going on.

## 6. Install

Copy `userdata-root.img` (17.6 GB) and both sets to the Thor, then as root:

```sh
bash thor-install.sh root userdata-root.img <sha256 from step 3>
bash thor-install.sh esp set-first
```

## 7. First start

1. Restart and hold Volume Down. Release it in the OpenABL menu.
2. Choose Boot entries, then `macOS (Thor)`. Volume keys move, Power selects.
3. The system is slow for the first minutes, and the battery level can take about four minutes to appear. Without a keyboard, do not choose Lock Screen: the lock screen offers no on-screen keyboard. The idle screen saver and its password are switched off once per install for this reason.
4. When the desktop is up, choose Restart in the Apple menu. Armada starts.
5. In Armada, replace the set: `bash thor-install.sh esp set-normal`. If you skip this, the next macOS start erases Data again.

## Everyday use

- On the tested Thor with OpenABL 1.2, a start without keys goes to Armada, and macOS is chosen in the menu each time. OpenABL 1.3 orders entries differently and was not tested.
- To return to Armada, choose Restart in the Apple menu.
- Do not install macOS updates. The kernel fits only build 26C5035r. This repository does not block updates, so turn off automatic updates in System Settings.
- Display sleep and system sleep are switched off by a start job, because waking is not tested.
- macOS runs with a kernel and signing policy that are not Apple's. Do not keep anything on it that you cannot lose.

## If macOS hangs

Hold Power until the device turns off, then start it without other keys. Armada should start. To stop offering macOS at all:

```sh
bash thor-install.sh remove-entry
```

## Recovery

**Armada starts, and you want the space back.** This deletes macOS and its Data. The steps were rehearsed on a disk image only. The file system on partition 20 is smaller than the old partition, so restoring the table does not cut it.

```sh
sha256sum -c SHA256SUMS                          # in the backup directory
sgdisk --load-backup=gpt-before.bin /dev/sda
# restart into Armada, then:
btrfs filesystem resize 1:max /var/home
```

Use only the backup made on this same Thor, and only if the partitions were not changed since.

**`thor-partition.sh` printed `FAILED`.** Stay in the running Armada. Run the `sgdisk --load-backup` line above, then `sgdisk -v /dev/sda`. Restart only when it reports no problems.

**Armada no longer starts.** There is no tested procedure for this case. Reinstalling Armada or the stock system with their own tools erases the device.
