// Bind an already-generated navigation map to this derived DB's optimized cache.
// Usage: bind_nav_graph DATABASE OPTIMIZED_POSES_TXT OUTPUT_JSON
#include <rtabmap/core/DBDriver.h>
#include <rtabmap/core/Transform.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>

int main(int, char **argv)
{
    using namespace rtabmap;
    const std::string database = argv[1], poseFile = argv[2], output = argv[3];
    std::ifstream rows(poseFile);
    std::string header;
    std::getline(rows, header);
    std::map<int, Transform> poses;
    int id, weight;
    double stamp;
    while(rows >> id >> stamp >> weight)
    {
        Transform pose = Transform::getIdentity();
        for(int k = 0; k < 12; ++k) rows >> pose[k];
        poses.emplace(id, pose);
    }

    std::unique_ptr<DBDriver> db(DBDriver::create());
    db->openConnection(database, false, true);
    Transform previousLocalization;
    const std::size_t previousCount = db->loadOptimizedPoses(&previousLocalization).size();
    db->closeConnection(false);

    // Native Admin cache write only. Observations, constraints and visual words
    // are not reprocessed or edited. Null localization clears any stale session anchor.
    db->openConnection(database, false, false);
    db->saveOptimizedPoses(poses, Transform());
    db->closeConnection(false);

    std::ofstream record(output);
    record << std::boolalpha
           << "{\"database\":" << std::quoted(database)
           << ",\"pose_file\":" << std::quoted(poseFile)
           << ",\"previous_cached_pose_count\":" << previousCount
           << ",\"previous_last_localization_was_null\":" << previousLocalization.isNull()
           << ",\"pose_count\":" << poses.size()
           << ",\"cache_only_write\":true,\"cleared_last_localization\":true}\n";
    std::cout << "Bound derived DB optimized cache: " << previousCount << " -> " << poses.size() << " poses" << std::endl;
}
