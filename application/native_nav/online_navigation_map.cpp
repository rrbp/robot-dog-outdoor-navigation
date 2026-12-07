#include "online_navigation_map.hpp"

#include <rtabmap/core/LocalGrid.h>
#include <rtabmap/core/LocalGridMaker.h>
#include <rtabmap/core/Memory.h>
#include <rtabmap/core/Rtabmap.h>
#include <rtabmap/core/Signature.h>
#include <rtabmap/core/Statistics.h>
#include <rtabmap/core/global_map/OccupancyGrid.h>
#include <rtabmap/utilite/UStl.h>
#include <yaml-cpp/yaml.h>
#include <omp.h>
#if defined(__GLIBC__)
#include <malloc.h>
#endif
#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

using namespace rtabmap;
using Clock = std::chrono::steady_clock;

namespace {

bool transformChanged(const Transform & a, const Transform & b, float tol)
{
    if(a.isNull() != b.isNull()) return true;
    if(a.isNull()) return false;
    for(int k = 0; k < 12; ++k) {
        if(tol == 0.0f ? (a[k] != b[k]) : (std::fabs(a[k] - b[k]) > tol))
            return true;
    }
    return false;
}

} // namespace

struct OnlineNavigationMap::Impl {
    struct Observation {
        double stamp = 0.0;
        int weight = 0;
    };

    struct Unclassified {
        int id;
        Transform rawNodePose;
        SensorData data;
    };

    struct Revision {
        std::map<int, Transform> poses;
        std::map<int, Observation> observations; // populated only when final == true
        std::vector<Unclassified> unclassified;
        std::size_t constraints = 0;
        std::size_t middleCount = 0;
        double stamp = 0;
        double snapshotSeconds = 0;
        bool final = false;
        bool fullGraphSync = false;
    };

    struct Classified {
        cv::Mat ground, obstacles, empty;
        cv::Point3f viewpoint;
        double seconds = 0;
    };

    std::filesystem::path output;
    Publish publish;
    ParametersMap localParameters, globalParameters;
    std::vector<std::unique_ptr<LocalGridMaker>> makers;

    // Owner-thread incremental graph & metadata state (never touched by worker thread).
    std::map<int, Transform> ownerPoses;
    std::map<int, Observation> ownerObservations;
    std::size_t ownerMiddleCount = 0;
    std::size_t lastConstraints = 0;
    int lastScannedId = 0;
    int activeMapId = -1;
    Transform lastMapCorrection;
    bool hasMapCorrection = false;
    bool graphDirty = true;

    // Only the persistent worker writes; the owner checks for misses after draining it.
    // Retain grids across temporary graph disconnections, never fuse absent IDs.
    std::map<int, Classified> classified;
    std::map<int, Transform> assembledPoses;
    std::unique_ptr<LocalGridCache> cache;
    std::unique_ptr<OccupancyGrid> occupancy;

    // Single persistent worker avoids per-submit pthread + OpenMP pool churn and
    // cross-thread glibc arena fragmentation on repeated full OccupancyGrid rebuilds.
    std::mutex mutex;
    std::condition_variable cv;
    std::optional<Revision> pendingRevision;
    std::exception_ptr workerError;
    bool busy = false;
    bool stop = false;
    std::size_t trimCounter = 0;
    std::thread worker;

    void startWorker() {
        worker = std::thread([this]() { workerLoop(); });
    }

    ~Impl() {
        {
            std::lock_guard<std::mutex> lock(mutex);
            stop = true;
        }
        cv.notify_one();
        if(worker.joinable()) worker.join();
    }

    void workerLoop() {
        for(;;) {
            std::optional<Revision> rev;
            {
                std::unique_lock<std::mutex> lock(mutex);
                cv.wait(lock, [this]() { return stop || pendingRevision.has_value(); });
                if(stop && !pendingRevision.has_value()) break;
                rev = std::move(pendingRevision);
                pendingRevision.reset();
            }
            std::exception_ptr err;
            bool didRebuild = false;
            try {
                didRebuild = assemble(std::move(*rev));
            } catch(...) {
                err = std::current_exception();
            }
            rev.reset();
#if defined(__GLIBC__)
            if(didRebuild || (++trimCounter % 5 == 0)) {
                malloc_trim(0);
            }
#endif
            {
                std::lock_guard<std::mutex> lock(mutex);
                if(err) workerError = err;
                busy = false;
            }
            cv.notify_all();
        }
        // Release worker-allocated structures on the same thread before exit.
        occupancy.reset();
        cache.reset();
        classified.clear();
        assembledPoses.clear();
#if defined(__GLIBC__)
        malloc_trim(0);
#endif
    }

    void waitIdle() {
        std::exception_ptr err;
        {
            std::unique_lock<std::mutex> lock(mutex);
            cv.wait(lock, [this]() { return !busy; });
            err = workerError;
            workerError = nullptr;
        }
        if(err) std::rethrow_exception(err);
    }

    static SensorData extractUnclassifiedData(const Memory & memory, int id) {
        SensorData data = memory.getNodeData(id, true, true, false, false);
        // Keep the DB observation representation where available, but never
        // discard an uncompressed modality that has no compressed copy.
        data.clearRawData(!data.imageCompressed().empty() && !data.depthOrRightCompressed().empty() &&
                              (data.depthConfidenceRaw().empty() || !data.depthConfidenceCompressed().empty()),
                          !data.laserScanCompressed().isEmpty(), true, true);
        data.setId(id);
        data.setFeatures({}, {}, {});
        data.setGlobalDescriptors({});
        return data;
    }

    bool assemble(Revision revision);
    void save(const Revision & revision, const cv::Mat & map, float xMin, float yMin,
              double classifySeconds, double fusionSeconds, std::size_t newlyClassified);
};

OnlineNavigationMap::OnlineNavigationMap(const std::string & configPath,
        const std::string & outputDir, const ParametersMap & parameters, Publish publish)
    : impl_(new Impl)
{
    auto & self = *impl_;
    self.output = outputDir;
    self.publish = std::move(publish);
    const auto config = YAML::LoadFile(configPath);
    self.localParameters = Parameters::getDefaultParameters();
    for(const auto & entry : parameters)
        self.localParameters[entry.first] = entry.second;
    for(const auto & entry : config["local_grid"])
        self.localParameters[entry.first.as<std::string>()] = entry.second.as<std::string>();
    self.globalParameters = self.localParameters;
    for(const auto & entry : config["global_grid"])
        self.globalParameters[entry.first.as<std::string>()] = entry.second.as<std::string>();
    const int workers = config["worker_threads"].as<int>();
    for(int i = 0; i < workers; ++i)
        self.makers.emplace_back(new LocalGridMaker(self.localParameters));
    self.startWorker();
}

OnlineNavigationMap::~OnlineNavigationMap() = default;

void OnlineNavigationMap::noteUpdate(const Rtabmap & slam)
{
    auto & self = *impl_;
    const auto & stats = slam.getStatistics();
    bool changed = false;
    if(stats.loopClosureId() > 0 || stats.proximityDetectionId() > 0)
        changed = true;
    const auto & data = stats.data();
    if(uValue(data, Statistics::kLoopLandmark_detected(), 0.0f) > 0.0f)
        changed = true;
    if(uValue(data, Statistics::kLoopOptimization_iterations(), 0.0f) > 0.0f)
        changed = true;
    if(uValue(data, Statistics::kMemoryRehearsal_merged(), 0.0f) > 0.0f)
        changed = true;
    const Transform mapCorrection = slam.getMapCorrection();
    if(!self.hasMapCorrection || transformChanged(mapCorrection, self.lastMapCorrection, 1e-6f))
        changed = true;
    if(changed)
        self.graphDirty = true;
}

bool OnlineNavigationMap::ready()
{
    auto & self = *impl_;
    std::exception_ptr err;
    {
        std::lock_guard<std::mutex> lock(self.mutex);
        if(self.busy) return false;
        err = self.workerError;
        self.workerError = nullptr;
    }
    if(err) std::rethrow_exception(err);
    return true;
}

void OnlineNavigationMap::submit(Rtabmap & slam, double stamp, bool final)
{
    auto & self = *impl_;
    Impl::Revision revision;
    revision.final = final;
    revision.stamp = stamp;
    const auto begin = Clock::now();

    const auto & memory = *slam.getMemory();
    const Transform mapCorrection = slam.getMapCorrection();
    if(!self.hasMapCorrection || transformChanged(mapCorrection, self.lastMapCorrection, 1e-6f))
        self.graphDirty = true;

    bool doFullGraphSync = final || self.graphDirty || self.ownerPoses.empty();
    bool incrementalAdded = false;

    if(!doFullGraphSync) {
        // Fast incremental path: no topology change since last full graph solve.
        // Only inspect newly created signature IDs and append mapToOdom * rawNodePose.
        const int latestId = memory.getLastSignatureId();
        for(int id = self.lastScannedId + 1; id <= latestId; ++id) {
            Transform rawNodePose, truth;
            int mapId = -1, weight = 0;
            double sourceStamp = 0.0;
            std::string label;
            std::vector<float> velocity;
            GPS gps;
            EnvSensors sensors;
            if(!memory.getNodeInfo(id, rawNodePose, mapId, weight, label, sourceStamp, truth, velocity, gps, sensors, true))
                continue;
            // RTAB-Map marks unlinked/ignored signatures with weight < -1 (e.g. -9).
            if(weight < -1 || rawNodePose.isNull())
                continue;
            if(self.activeMapId >= 0 && mapId != self.activeMapId) {
                // New map session started; fall back to full graph sync.
                doFullGraphSync = true;
                revision.unclassified.clear();
                break;
            }
            self.activeMapId = mapId;
            self.ownerPoses[id] = mapCorrection * rawNodePose;
            auto [obsIt, inserted] = self.ownerObservations.emplace(id, Impl::Observation{sourceStamp, weight});
            if(inserted) {
                if(weight == -1) ++self.ownerMiddleCount;
            } else {
                if(obsIt->second.weight == -1 && weight != -1) --self.ownerMiddleCount;
                else if(obsIt->second.weight != -1 && weight == -1) ++self.ownerMiddleCount;
                obsIt->second = Impl::Observation{sourceStamp, weight};
            }
            if(self.classified.find(id) == self.classified.end()) {
                revision.unclassified.push_back({id, std::move(rawNodePose), Impl::extractUnclassifiedData(memory, id)});
            }
            incrementalAdded = true;
        }
        if(!doFullGraphSync) {
            self.lastScannedId = std::max(self.lastScannedId, latestId);
            if(!incrementalAdded && revision.unclassified.empty())
                return;
        }
    }

    if(doFullGraphSync) {
        // Full graph solve on first submit, real loop closure / topology change, or final seal.
        // RTAB owns Memory, so graph/observation extraction stays in its owner thread.
        std::multimap<int, Link> links;
        self.ownerPoses.clear();
        slam.getGraph(self.ownerPoses, links, true, true, nullptr);
        self.lastConstraints = links.size();
        self.ownerPoses.erase(self.ownerPoses.begin(), self.ownerPoses.upper_bound(0));
        if(self.ownerPoses.empty()) {
            if(revision.final) throw std::runtime_error("No native graph to seal");
            return;
        }
        self.lastMapCorrection = mapCorrection;
        self.hasMapCorrection = true;
        self.graphDirty = false;

        // Prune observations for any IDs no longer in the active graph.
        for(auto it = self.ownerObservations.begin(); it != self.ownerObservations.end(); ) {
            if(self.ownerPoses.find(it->first) == self.ownerPoses.end())
                it = self.ownerObservations.erase(it);
            else
                ++it;
        }

        self.ownerMiddleCount = 0;
        for(const auto & entry : self.ownerPoses) {
            const int id = entry.first;
            const bool needClassify = (self.classified.find(id) == self.classified.end());
            const auto obsIt = self.ownerObservations.find(id);
            const bool needInfo = final || needClassify || (obsIt == self.ownerObservations.end());
            if(needInfo) {
                Transform rawNodePose, truth;
                int mapId = -1, weight = 0;
                double sourceStamp = 0.0;
                std::string label;
                std::vector<float> velocity;
                GPS gps;
                EnvSensors sensors;
                if(!memory.getNodeInfo(id, rawNodePose, mapId, weight, label, sourceStamp, truth, velocity, gps, sensors, true))
                    throw std::runtime_error("Native navigation graph is missing node metadata for " + std::to_string(id));
                self.ownerObservations[id] = Impl::Observation{sourceStamp, weight};
                self.activeMapId = mapId;
                if(needClassify) {
                    revision.unclassified.push_back({id, std::move(rawNodePose), Impl::extractUnclassifiedData(memory, id)});
                }
                if(revision.final && sourceStamp > revision.stamp)
                    revision.stamp = sourceStamp;
            }
            if(self.ownerObservations.at(id).weight == -1)
                ++self.ownerMiddleCount;
        }
        self.lastScannedId = std::max(self.lastScannedId, self.ownerPoses.rbegin()->first);
    }

    revision.fullGraphSync = doFullGraphSync;
    revision.poses = self.ownerPoses;
    revision.constraints = self.lastConstraints;
    revision.middleCount = self.ownerMiddleCount;
    if(revision.final)
        revision.observations = self.ownerObservations;
    revision.snapshotSeconds = std::chrono::duration<double>(Clock::now() - begin).count();
    {
        std::lock_guard<std::mutex> lock(self.mutex);
        self.pendingRevision = std::move(revision);
        self.busy = true;
    }
    self.cv.notify_one();
}

void OnlineNavigationMap::finish(Rtabmap & slam)
{
    impl_->waitIdle();
    submit(slam, 0, true);
    impl_->waitIdle();
}

bool OnlineNavigationMap::Impl::assemble(Revision revision)
{
    const auto begin = Clock::now();
    bool rebuild = !occupancy;
    // Online: ignore sub-millimeter / sub-0.06-deg solver jitter (<1e-3, vs 0.30 m grid cells).
    // Final seal: require bit-exact pose match so saved grid matches optimized_poses identically.
    const float poseTolerance = revision.final ? 0.0f : 1e-3f;
    if(!rebuild) {
        for(const auto & [id, pose] : assembledPoses) {
            const auto now = revision.poses.find(id);
            if(now == revision.poses.end() || transformChanged(pose, now->second, poseTolerance)) {
                rebuild = true;
                break;
            }
        }
    }
    if(!rebuild && !assembledPoses.empty()) {
        const auto lastAssembled = revision.poses.lower_bound(assembledPoses.rbegin()->first);
        for(auto it = revision.poses.begin(); it != lastAssembled; ++it) {
            if(assembledPoses.find(it->first) == assembledPoses.end()) {
                // A newly connected older ID must be fused in source-ID order.
                rebuild = true;
                break;
            }
        }
    }

    // As in Memory::createSignature, level the observation with its raw odom
    // pose. Native 3D local grids return to base frame; optimized poses only
    // place those grids in the global map, without changing their labels.
    const auto & poses = revision.poses;
    auto & inputs = revision.unclassified;
    const std::size_t newlyClassified = inputs.size();
    if(newlyClassified != 0) {
        std::vector<Classified> grids(newlyClassified);
        const int workers = static_cast<int>(makers.size());
        omp_set_dynamic(0);
        omp_set_max_active_levels(1);
        #pragma omp parallel for num_threads(workers) schedule(dynamic, 1)
        for(std::size_t i = 0; i < newlyClassified; ++i) {
            auto & input = inputs[i];
            auto & grid = grids[i];
            const auto started = Clock::now();
            input.data.uncompressData();
            Signature node(input.data);
            node.setPose(input.rawNodePose);
            makers[omp_get_thread_num()]->createLocalMap(node, grid.ground, grid.obstacles, grid.empty, grid.viewpoint);
            grid.seconds = std::chrono::duration<double>(Clock::now() - started).count();
        }
        for(std::size_t i = 0; i < newlyClassified; ++i)
            classified.emplace(inputs[i].id, std::move(grids[i]));
        inputs.clear();
    }

    const auto fusionStarted = Clock::now();
    if(rebuild) {
        occupancy.reset();
        cache.reset(new LocalGridCache);
        occupancy.reset(new OccupancyGrid(cache.get(), globalParameters));
    }
    const float localSize = makers.front()->getCellSize();
    for(const auto & [id, pose] : poses) {
        if(rebuild || assembledPoses.find(id) == assembledPoses.end()) {
            const auto & grid = classified.at(id);
            cache->add(id, grid.ground, grid.obstacles, grid.empty, localSize, grid.viewpoint);
        }
    }
    occupancy->update(poses);
    float xMin = 0, yMin = 0;
    const cv::Mat map = occupancy->getMap(xMin, yMin);
    assembledPoses = poses;
    const double classifySeconds = std::chrono::duration<double>(fusionStarted - begin).count();
    const double fusionSeconds = std::chrono::duration<double>(Clock::now() - fusionStarted).count();
    std::ostringstream summary;
    summary << "ONLINE_NAV stamp=" << std::setprecision(17) << revision.stamp
            << " nodes=" << poses.size() << " middle=" << revision.middleCount
            << " classified=" << newlyClassified << " reclassified=0"
            << " rebuilt=" << rebuild << " snapshot_s=" << revision.snapshotSeconds
            << " classify_s=" << classifySeconds << " fusion_s=" << fusionSeconds
            << " graph_sync=" << revision.fullGraphSync;
    std::cout << summary.str() << std::endl;
    if(revision.final)
        save(revision, map, xMin, yMin, classifySeconds, fusionSeconds, newlyClassified);
    if(!map.empty())
        publish(map, xMin, yMin, occupancy->getCellSize(), revision.stamp);
    return rebuild;
}

void OnlineNavigationMap::Impl::save(const Revision & revision, const cv::Mat & map,
        float xMin, float yMin, double classifySeconds, double fusionSeconds, std::size_t newlyClassified)
{
    if(map.empty()) throw std::runtime_error("No native navigation grid to seal");
    const auto localization = output / "localization";
    std::filesystem::create_directories(localization);
    std::ofstream pgm(output / "nav_grid.pgm", std::ios::binary);
    std::ofstream yaml(output / "nav_grid.yaml");
    std::ofstream rows(localization / "optimized_poses.txt");
    std::ofstream graph(localization / "optimized_poses.json");
    std::ofstream audit(output / "node_nav.csv");
    std::ofstream metrics(output / "native_nav_metrics.json");
    for(auto * file : {&pgm, &yaml, &rows, &graph, &audit, &metrics}) {
        file->exceptions(std::ios::failbit | std::ios::badbit);
        *file << std::setprecision(17);
    }

    // PGM row zero is north; the native map and ROS grid start at minimum Y.
    pgm << "P5\n" << map.cols << ' ' << map.rows << "\n255\n";
    std::size_t free = 0, occupied = 0, unknown = 0;
    for(int row = map.rows - 1; row >= 0; --row) {
        for(int col = 0; col < map.cols; ++col) {
            const auto value = map.at<signed char>(row, col);
            pgm.put(static_cast<char>(value == 100 ? 0 : value == 0 ? 254 : 205));
            free += value == 0;
            occupied += value == 100;
            unknown += value == -1;
        }
    }
    const float resolution = occupancy->getCellSize();
    yaml << "image: nav_grid.pgm\nmode: trinary\nresolution: " << resolution
         << "\norigin: [" << xMin << ", " << yMin << ", 0.0]"
         << "\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";

    rows << "# id stamp_seconds weight r11 r12 r13 tx r21 r22 r23 ty r31 r32 r33 tz\n";
    graph << "{\n\"frame\":\"map\",\"pose_direction\":\"map_from_base_link\","
          << "\"translation_units\":\"m\",\"stamp_units\":\"source seconds\",\"nodes\":[\n";
    audit << "id,source_stamp,weight,ground_points,obstacle_points,empty_points,grid_wall_seconds\n";
    std::size_t count = 0, middle = 0, ground = 0, obstacles = 0, empty = 0;
    for(const auto & [id, pose] : revision.poses) {
        const auto & obs = revision.observations.at(id);
        const auto & grid = classified.at(id);
        middle += obs.weight == -1;
        ground += grid.ground.total();
        obstacles += grid.obstacles.total();
        empty += grid.empty.total();
        audit << id << ',' << obs.stamp << ',' << obs.weight << ',' << grid.ground.total()
              << ',' << grid.obstacles.total() << ',' << grid.empty.total() << ',' << grid.seconds << '\n';
        rows << id << ' ' << obs.stamp << ' ' << obs.weight;
        for(int k = 0; k < 12; ++k) rows << ' ' << pose[k];
        rows << '\n';
        if(count++) graph << ",\n";
        graph << "{\"id\":" << id << ",\"stamp\":" << obs.stamp << ",\"weight\":" << obs.weight
              << ",\"map_from_base_link\":[";
        for(int r = 0; r < 3; ++r) {
            if(r) graph << ',';
            graph << '[' << pose(r, 0) << ',' << pose(r, 1) << ',' << pose(r, 2) << ',' << pose(r, 3) << ']';
        }
        graph << ",[0,0,0,1]]}";
    }
    graph << "\n],\"node_count\":" << count << ",\"intermediate_count\":" << middle
          << ",\"constraint_count\":" << revision.constraints << "}\n";
    metrics << "{\"frame\":\"map\",\"resolution_m\":" << resolution
            << ",\"origin_xy_yaw\":[" << xMin << ',' << yMin << ",0],\"size_xy_cells\":["
            << map.cols << ',' << map.rows << "],\"free_cells\":" << free << ",\"occupied_cells\":" << occupied
            << ",\"unknown_cells\":" << unknown << ",\"nodes\":" << count << ",\"intermediate_nodes\":" << middle
            << ",\"local_ground_points\":" << ground << ",\"local_obstacle_points\":" << obstacles
            << ",\"local_empty_points_used\":" << empty << ",\"local_cell_size_m\":" << makers.front()->getCellSize()
            << ",\"worker_threads\":" << makers.size() << ",\"source_stamp\":" << revision.stamp
            << ",\"final_snapshot_wall_seconds\":" << revision.snapshotSeconds
            << ",\"final_classification_wall_seconds\":" << classifySeconds
            << ",\"final_assembly_wall_seconds\":" << fusionSeconds
            << ",\"final_classified_nodes\":" << newlyClassified
            << ",\"final_reclassified_nodes\":0"
            << ",\"classification_basis\":\"raw_signature_odometry_pose\""
            << ",\"policy\":\"Native full optimized graph and native log-odds fusion in ascending positive node ID order; unobserved remains unknown\""
            << ",\"limitations\":\"Static geometric candidate, not verified robot traversability; no footprint inflation, ray-free inference, inpainting or semantic vehicle removal\""
            << ",\"native_parameters\":{";
    for(int stage = 0; stage < 2; ++stage) {
        metrics << (stage ? ",\"global\":{" : "\"local\":{");
        bool first = true;
        for(const auto & [key, value] : stage ? globalParameters : localParameters) {
            if(key.rfind("Grid/", 0) != 0 && key.rfind("GridGlobal/", 0) != 0) continue;
            if(!first) metrics << ',';
            first = false;
            metrics << std::quoted(key) << ':' << std::quoted(value);
        }
        metrics << '}';
    }
    metrics << "}}\n";
    for(auto * file : {&pgm, &yaml, &rows, &graph, &audit, &metrics})
        file->close();
}
