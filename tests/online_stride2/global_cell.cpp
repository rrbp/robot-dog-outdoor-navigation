// Experiment only: keep RTAB's native local grid at 5 cm while assembling at 30 cm.
#include <cstdio>
#include <dlfcn.h>
#include <map>
#include <string>

using Parameters = std::map<std::string, std::string>;
#define NATIVE_CTOR "_ZN7rtabmap13OccupancyGridC1EPKNS_14LocalGridCacheERKSt3mapINSt7__cxx1112basic_stringIcSt11char_traitsIcESaIcEEESA_St4lessISA_ESaISt4pairIKSA_SA_EEE"

extern "C" void create_grid(void *, const void *, const Parameters &) asm(NATIVE_CTOR);
extern "C" void create_grid(void * self, const void * cache, const Parameters & parameters) {
    using Constructor = void (*)(void *, const void *, const Parameters &);
    static auto native = reinterpret_cast<Constructor>(dlsym(RTLD_NEXT, NATIVE_CTOR));
    auto global = parameters;
    global["Grid/CellSize"] = "0.3";
    std::fprintf(stderr, "ONLINE_STRIDE2 native OccupancyGrid cell_size=0.3\n");
    native(self, cache, global);
}
