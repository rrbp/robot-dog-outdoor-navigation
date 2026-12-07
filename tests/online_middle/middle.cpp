// Test-process-only adapter: leave the RTAB graph unchanged, extend its occupancy inputs.
#include <rtabmap/core/GlobalMap.h>
#include <rtabmap/core/Memory.h>
#include <rtabmap/core/Signature.h>

#include <chrono>
#include <cstdio>
#include <dlfcn.h>
#include <iterator>
#include <map>

using namespace rtabmap;
using Poses = std::map<int, Transform>;
using Signatures = std::map<int, Signature>;
using Steady = std::chrono::steady_clock;
using Milliseconds = std::chrono::duration<double, std::milli>;

namespace {
struct Node {
    Transform odom;
    double stamp;
    int map_id;
    bool middle;
};
std::map<int, Node> nodes;

struct Assembly {
    bool called = false;
    bool updated = false;
    size_t middle_assembled = 0;
    double latest_middle_stamp = 0;
    double assemble_ms = 0;
};
thread_local Assembly * active_assembly = nullptr;
}

#define MEMORY_UPDATE "_ZN7rtabmap6Memory6updateERKNS_10SensorDataERKNS_9TransformERKN2cv3MatERKSt6vectorIfSaIfEEPNS_10StatisticsE"
extern "C" bool memory_update(Memory *, const SensorData &, const Transform &,
    const cv::Mat &, const std::vector<float> &, Statistics *) asm(MEMORY_UPDATE);

extern "C" bool memory_update(Memory * memory, const SensorData & data, const Transform & odom,
    const cv::Mat & covariance, const std::vector<float> & velocity, Statistics * statistics) {
    using Fn = decltype(&memory_update);
    static auto native = reinterpret_cast<Fn>(dlsym(RTLD_NEXT, MEMORY_UPDATE));
    const bool accepted = native(memory, data, odom, covariance, velocity, statistics);
    if (accepted) {
        // Memory returns here before later graph processing can retire the current node.
        const auto * signature = memory->getLastWorkingSignature(false);
        const int id = signature->id();
        const Node node{signature->getPose(), signature->getStamp(),
                        signature->mapId(), signature->getWeight() == -1};
        nodes.emplace(id, node);
        std::fprintf(stderr, "ONLINE_MIDDLE_NODE {\"id\":%d,\"map_id\":%d,\"middle\":%d,\"stamp\":%.9f}\n",
                     id, node.map_id, node.middle, node.stamp);
    }
    return accepted;
}

#define GLOBAL_UPDATE "_ZN7rtabmap9GlobalMap6updateERKSt3mapIiNS_9TransformESt4lessIiESaISt4pairIKiS2_EEE"
extern "C" bool global_update(GlobalMap *, const Poses &) asm(GLOBAL_UPDATE);

extern "C" bool global_update(GlobalMap * map, const Poses & poses) {
    using Fn = decltype(&global_update);
    static auto native = reinterpret_cast<Fn>(dlsym(RTLD_NEXT, GLOBAL_UPDATE));
    const auto start = Steady::now();
    const bool updated = native(map, poses);
    if (active_assembly) {
        active_assembly->called = true;
        active_assembly->updated = updated;
        active_assembly->assemble_ms = Milliseconds(Steady::now() - start).count();
        // Native occupancy records only positive IDs with nonempty projected grids.
        for (const auto & [id, pose] : map->addedNodes()) {
            const auto node = nodes.find(id);
            if (node != nodes.end() && node->second.middle) {
                ++active_assembly->middle_assembled;
                active_assembly->latest_middle_stamp = node->second.stamp;
            }
        }
    }
    return updated;
}

#define MAP_CACHES "_ZN12rtabmap_util11MapsManager15updateMapCachesERKSt3mapIiN7rtabmap9TransformESt4lessIiESaISt4pairIKiS3_EEEPKNS2_6MemoryEbbRKS1_IiNS2_9SignatureES5_SaIS6_IS7_SG_EEE"
extern "C" Poses map_caches(void *, const Poses &, const Memory *, bool, bool,
    const Signatures &) asm(MAP_CACHES);

extern "C" Poses map_caches(void * manager, const Poses & poses, const Memory * memory,
    bool grid, bool octomap, const Signatures & signatures) {
    using Fn = decltype(&map_caches);
    static auto native = reinterpret_cast<Fn>(dlsym(RTLD_NEXT, MAP_CACHES));
    const auto start = Steady::now();
    Poses extended = poses;
    // Each optimized ordinary node gives the local map<-odom correction. Interpolate
    // only between surviving anchors in the same RTAB map segment, then apply to raw odom.
    std::map<int, Poses> correction;
    size_t ordinary_input = 0;
    double anchor_stamp = 0;
    for (auto it = poses.lower_bound(1); it != poses.end(); ++it) {
        const auto node = nodes.find(it->first);
        if (node != nodes.end() && node->second.middle) {
            extended.erase(it->first);
        } else {
            ++ordinary_input;
            if (node != nodes.end()) {
                const auto & value = node->second;
                correction[value.map_id].emplace(it->first, it->second * value.odom.inverse());
                anchor_stamp = value.stamp;
            }
        }
    }
    size_t middle_accepted = 0, middle_placed = 0, pending = 0;
    double pending_oldest_stamp = 0, pending_latest_stamp = 0;
    for (const auto & [id, node] : nodes) {
        if (!node.middle) continue;
        ++middle_accepted;
        const auto segment = correction.find(node.map_id);
        if (segment != correction.end()) {
            const auto & anchors = segment->second;
            const auto next = anchors.upper_bound(id);
            if (next != anchors.begin() && next != anchors.end()) {
                const auto prev = std::prev(next);
                const auto prev_stamp = nodes.at(prev->first).stamp;
                const auto next_stamp = nodes.at(next->first).stamp;
                const float fraction = (node.stamp - prev_stamp) / (next_stamp - prev_stamp);
                extended.emplace(id, prev->second.interpolate(fraction, next->second) * node.odom);
                ++middle_placed;
                continue;
            }
        }
        // A future native ordinary anchor closes the interval; never extrapolate the tail.
        if (++pending == 1) pending_oldest_stamp = node.stamp;
        pending_latest_stamp = node.stamp;
    }

    Assembly assembly;
    active_assembly = &assembly;
    const auto native_start = Steady::now();
    auto filtered = native(manager, extended, memory, grid, octomap, signatures);
    const auto end = Steady::now();
    active_assembly = nullptr;
    if (assembly.called) {
        const auto wall_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        std::fprintf(stderr,
            "ONLINE_MIDDLE_MAP {\"wall_ns\":%lld,\"anchor_stamp\":%.9f,"
            "\"ordinary_input\":%zu,\"middle_accepted\":%zu,\"middle_placed\":%zu,"
            "\"middle_assembled\":%zu,\"latest_middle_stamp\":%.9f,"
            "\"pending\":%zu,\"pending_oldest_stamp\":%.9f,\"pending_latest_stamp\":%.9f,"
            "\"pose_ms\":%.3f,\"native_ms\":%.3f,\"assemble_ms\":%.3f,\"updated\":%d}\n",
            static_cast<long long>(wall_ns), anchor_stamp, ordinary_input, middle_accepted, middle_placed,
            assembly.middle_assembled, assembly.latest_middle_stamp, pending, pending_oldest_stamp,
            pending_latest_stamp, Milliseconds(native_start - start).count(),
            Milliseconds(end - native_start).count(), assembly.assemble_ms, assembly.updated);
    }
    return filtered;
}
