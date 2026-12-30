#!/bin/bash
# usage: QCOM_IRIS_DIR=.. SM8550_KIT=.. ARM_SMMU_4K_DIR=.. VPU_FW=vpu30_p4.mbn bash package/tests/thor_video/run.sh [VideoProbe.cpp [ThorVideo.h]]
# The real sources with gcc, ASan and UBSan. Thor has 4 KiB pages. The firmware file stays outside the repository.
set -eu
here=$(cd "$(dirname "$0")" && pwd); pkg=$here/../..; iris=$QCOM_IRIS_DIR; soc=$SM8550_KIT; kit=$ARM_SMMU_4K_DIR
linux=${IRIS_LINUX:-$iris/deps/linux/drivers/media/platform/qcom/iris}
w=$(mktemp -d); trap 'rm -r "$w"' EXIT; mkdir "$w/inc" "$w/o"
python3 "$here/hostify.py" "${1:-$pkg/VideoProbe.cpp}" "$w/VideoProbe.cpp" video
echo 'struct qcom_iris_core *hostCore() {return &v.core;}' >> "$w/VideoProbe.cpp"
python3 "$here/hostify.py" "$iris/src/IrisHfi.c" "$w/IrisHfi.c" hfi
cp "$pkg"/{AppsSmmuLock.h,ShengScm.h,QcomScm.h,QcomMdt.h,QcomRpmh.h} "$w/inc/"
cp "${2:-$pkg/ThorVideo.h}" "$w/inc/ThorVideo.h"
san="-g -O1 -fsanitize=address,undefined -fno-sanitize-recover=undefined"
inc="-I$here/shim -I$w/inc -I$iris/include -I$iris/shim -I$linux -I$soc -I$kit"
for f in "$pkg"/{QcomMdt,QcomRpmh}.c "$soc"/{Sm8550VideoCc,Sm8550AppsSmmu}.c "$kit"/ArmSmmu4K{,Context,Program,Live}.c "$w/IrisHfi.c" "$linux/iris_vpu_buffer.c" \
         "$iris"/src/Iris{Core,Vpu,System,Session,Buffers,Mmu,Iova}.c; do gcc -std=gnu11 -w $san $inc -c "$f" -o "$w/o/$(basename "$f").o"; done
for f in "$w/VideoProbe.cpp" "$here/thor_video_host.cpp"; do
  g++ -std=gnu++20 -Wall -Wextra -Werror -Wno-attributes -Wno-address -Wno-nonnull-compare -Wno-unused-function -Wno-unused-parameter -Wno-missing-field-initializers \
    -Wno-unused-variable -Wno-unused-const-variable -Wno-misleading-indentation -Wno-volatile -Wno-class-memaccess -Wno-deprecated-declarations -DTEST_PAGE=4096 $san $inc -c "$f" -o "$w/o/$(basename "$f").o"
done
g++ $san "$w"/o/*.o -lcrypto -o "$w/t.bin"
ASAN_OPTIONS=detect_leaks=0:detect_stack_use_after_return=0 "$w/t.bin" "$VPU_FW" 2> >(grep -v "makecontext/swapcontext" >&2)
