// Native optimized-graph export without source database writes or copies.
// Usage: export_optimized_graph DATABASE OUTPUT_DIR
#include <rtabmap/core/DBDriver.h>
#include <rtabmap/core/Rtabmap.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>

int main(int, char **argv)
{
    using namespace rtabmap;
    const std::string database = argv[1], output = argv[2];
    std::filesystem::create_directories(output);
    std::unique_ptr<DBDriver> db(DBDriver::create());
    db->openConnection(database, false, true);
    ParametersMap parameters = db->getLastParameters();

    // Keep the original graph-mode parameters and native optimization behavior.
    ParametersMap graphParameters = parameters;
    graphParameters[Parameters::kMemIncrementalMemory()] = "false";
    graphParameters[Parameters::kMemLocalizationReadOnly()] = "true";
    graphParameters[Parameters::kMemInitWMWithAllNodes()] = "true";
    graphParameters[Parameters::kRtabmapWorkingDirectory()] = output;
    Rtabmap slam;
    // Parameters were already read through our read-only DBDriver; do not
    // let init reopen the database to reload them through its default path.
    slam.init(graphParameters, database, false);
    std::map<int, Transform> poses;
    std::multimap<int, Link> links;
    slam.getGraph(poses, links, true, true);
    slam.close(false);

    std::ofstream rows(output + "/optimized_poses.txt");
    rows << "# id stamp_seconds weight r11 r12 r13 tx r21 r22 r23 ty r31 r32 r33 tz\n";
    rows << std::setprecision(17);
    std::ofstream json(output + "/optimized_poses.json");
    json << std::setprecision(17)
         << "{\n\"frame\":\"map\",\"pose_direction\":\"map_from_base_link\","
         << "\"translation_units\":\"m\",\"stamp_units\":\"source seconds\",\n\"nodes\":[\n";
    int count = 0, intermediate = 0;
    for(auto it = poses.upper_bound(0); it != poses.end(); ++it)
    {
        Transform odom, truth;
        int mapId, weight;
        std::string label;
        double stamp;
        std::vector<float> velocity;
        GPS gps;
        EnvSensors sensors;
        db->getNodeInfo(it->first, odom, mapId, weight, label, stamp, truth, velocity, gps, sensors);
        rows << it->first << ' ' << stamp << ' ' << weight;
        for(int k = 0; k < 12; ++k) rows << ' ' << it->second[k];
        rows << '\n';
        if(count++) json << ",\n";
        intermediate += weight == -1;
        json << "{\"id\":" << it->first << ",\"stamp\":" << stamp
             << ",\"weight\":" << weight << ",\"map_from_base_link\":[";
        for(int r = 0; r < 3; ++r)
        {
            if(r) json << ',';
            json << '[';
            for(int c = 0; c < 4; ++c) { if(c) json << ','; json << it->second(r,c); }
            json << ']';
        }
        json << ",[0,0,0,1]]}";
    }
    json << "\n],\"node_count\":" << count << ",\"intermediate_count\":" << intermediate
         << ",\"constraint_count\":" << links.size() << "}\n";
    std::cout << "fixed_graph_nodes=" << count << " intermediate=" << intermediate << std::endl;
    db->closeConnection(false);
}

