#!/bin/bash
# usage: QCOM_IRIS_DIR=.. bash package/tests/thor_video/vthost.sh [DIR with replaced kernel/ or src/ files]
# QcomIris' own end to end tests (the real VtHost, IrisMedia, IrisSession, IrisBuffers and IrisIova against a model firmware), then
# vtspace_host.cpp with Thor's 764 MiB of device addresses. gcc on x86, in a copy: the arm64 barrier goes, a thread_t starts as {}.
set -eu
w=$(mktemp -d); trap 'chmod -R u+w "$w"; rm -r "$w"' EXIT
cp -rL "$QCOM_IRIS_DIR"/{src,kernel,include,shim,tests,deps} "$w/"
[ -z "${1:-}" ] || cp -r "$1"/. "$w/"
cd "$w"; i=deps/linux/drivers/media/platform/qcom/iris; mkdir o
sed -i 's/__asm__ volatile("dsb sy" ::: "memory");//' src/IrisHfi.c
sed -i 's/thread_t worker = nullptr;/thread_t worker = {};/' kernel/VtHost.cpp
sed -i 's|^typedef int IOReturn;|static inline char *strnstr(const char *h, const char *n, size_t) {return const_cast<char *>(strstr(h, n));}\n&|' tests/vt-stub/IOKit/IOLib.h
# 3944d59 leaves the UBWC stride out on linear output; its own test still asks for it.
sed -i 's/CHECK(fw.sawUbwcProp \&\& /CHECK(!fw.sawUbwcProp \&\& /' tests/vthost_host.cpp
san="-w -g -O1 -fsanitize=address,undefined -fno-sanitize-recover=undefined"; inc="-Iinclude -Ishim -I$i"
def="-DQCOM_IRIS_ENABLE_ENCODER=1 -DQCOM_IRIS_HEAP_TABLES=1"
for f in $i/iris_vpu_buffer.c src/Iris{Buffers,Hfi,Iova,Session}.c; do gcc -std=gnu11 $san $def $inc -Isrc -c $f -o o/$(basename $f).o; done
for f in kernel/IrisMedia.cpp kernel/VtHost.cpp; do g++ -std=gnu++20 $san $def -Itests/vt-stub $inc -Ikernel -c $f -o o/$(basename $f).o; done
export ASAN_OPTIONS=detect_leaks=0
g++ -std=gnu++20 $san -Itests/kernel-stub $inc -Ikernel kernel/IrisMedia.cpp tests/media_host.cpp -o media
./media
for t in vthost_host vtspace_host; do
    [ -f tests/$t.cpp ] || continue
    g++ -std=gnu++20 $san $def -Itests/vt-stub -Itests $inc -Ikernel -c tests/$t.cpp -o $t.o
    g++ -fsanitize=address,undefined -pthread o/*.o $t.o -o $t; timeout 300 ./$t
done
