// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of ThorPolish.h (hosttests.sh compiles every package/Thor*Tests.cpp): levels, the allowed names, the value check, and that
// the table holds exactly the three display strings and no identity key. Also reads ThorPolish.cpp and the two files that wire it in.
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include "ThorPolish.h"

static int fails, checks;
#define CHECK(x) do {++checks; if (!(x)) {++fails; std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x);}} while (0)
static std::string slurp(const char *p) {std::ifstream f(p); std::stringstream s; s << f.rdbuf(); return s.str();}
static size_t count(const std::string &s, const char *x) {size_t n = 0; for (size_t at = s.find(x); at != std::string::npos; at = s.find(x, at + 1)) ++n; return n;}

int main() {
    // levels: only "present and 1" is on
    CHECK(thor_polish_level(0, 0) == 0); CHECK(thor_polish_level(0, 1) == 0); CHECK(thor_polish_level(1, 0) == 0);
    CHECK(thor_polish_level(1, 1) == 1); CHECK(thor_polish_level(1, 2) == 0); CHECK(thor_polish_level(1, 0xffffffffu) == 0);
    CHECK(thor_polish_level(1, 0x101) == 0);
    // names: the three, nothing that Apple's services match on
    CHECK(thor_polish_name_ok("product-name")); CHECK(thor_polish_name_ok("product-description")); CHECK(thor_polish_name_ok("product-soc-name"));
    for (const char *n : {"model", "target-type", "unique-model", "compatible", "chip-id", "product-name2", "product-nam", "", "fdr-product-type",
                          "sub-product-type", "serial-number", "artwork-device-idiom", "partition-style", "compatible-device-fallback"})
        CHECK(!thor_polish_name_ok(n));
    CHECK(!thor_polish_name_ok(nullptr));
    // values
    CHECK(thor_polish_value_len("AYN Thor") == 8); CHECK(thor_polish_value_len("") == 0); CHECK(thor_polish_value_len(nullptr) == 0);
    CHECK(thor_polish_value_len("a\nb") == 0); CHECK(thor_polish_value_len("caf\xc3\xa9") == 0); CHECK(thor_polish_value_len("\x7f") == 0);
    std::string longest(THOR_POLISH_VALUE_MAX, 'x'), over(THOR_POLISH_VALUE_MAX + 1, 'x');
    CHECK(thor_polish_value_len(longest.c_str()) == THOR_POLISH_VALUE_MAX); CHECK(thor_polish_value_len(over.c_str()) == 0);
    // the table
    CHECK(THOR_POLISH_PROPS == 3);
    for (unsigned i = 0; i < THOR_POLISH_PROPS; ++i) {
        CHECK(thor_polish_name_ok(thor_polish_props[i].name)); CHECK(thor_polish_value_len(thor_polish_props[i].value) > 0);
        CHECK(!std::strstr(thor_polish_props[i].value, "Mac")); CHECK(!std::strstr(thor_polish_props[i].value, "Apple"));
        for (unsigned j = 0; j < i; ++j) CHECK(std::strcmp(thor_polish_props[i].name, thor_polish_props[j].name) != 0);
    }
    CHECK(!std::strcmp(THOR_POLISH_ARG, "tpol")); CHECK(std::strlen(THOR_POLISH_ARG "=1") <= 8);   // room on the boot line: about 24 bytes
    // the kernel file: no device access, the argument read once, off before the registry is touched
    const std::string cpp = slurp("ThorPolish.cpp");
    CHECK(!cpp.empty());
    for (const char *bad : {"IODeviceMemory", "withRange", "withAddressRange", "->map(", "mapDeviceMemory", "volatile uint8_t", "__asm__", "IOSleep",
                            "kernel_thread_start", "removeProperty", "\"model\"", "\"compatible\"", "\"target-type\"", "0xc4", "PE_builtin"})
        CHECK(count(cpp, bad) == 0);
    CHECK(count(cpp, "PE_parse_boot_argn(THOR_POLISH_ARG") == 1); CHECK(count(cpp, "setProperty(") == 1); CHECK(count(cpp, "fromPath(\"/product\", gIODTPlane)") == 1);
    CHECK(cpp.find("if (!thor_polish_level(has, value)) return;") != std::string::npos);
    CHECK(cpp.find("if (!thor_polish_level(has, value)) return;") < cpp.find("fromPath("));
    CHECK(cpp.find("thor_polish_name_ok(p.name)") < cpp.find("setProperty("));
    // wiring: compiled, listed as a source, called through a weak import; not in the built-in arguments
    const std::string build = slurp("../scripts/build-gop-legacy-display-27.py"), probe = slurp("LegacyDisplayProbe.cpp"), policy = slurp("BootWatchdogPolicy.c");
    CHECK(count(build, "('ThorPolish', ())") == 1); CHECK(count(build, "'ThorPolish.cpp', 'ThorPolish.h'") == 1);
    CHECK(count(probe, "void thor_polish_probe(void) __attribute__((weak_import));") == 1); CHECK(count(probe, "if (thor_polish_probe) thor_polish_probe();") == 1);
    CHECK(!policy.empty()); CHECK(count(policy, "tpol") == 0);
    std::printf("ThorPolishTests: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
