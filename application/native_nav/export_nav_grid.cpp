// Native offline map adapter; no ROS nodes, database writes, planners or motion.
// Usage: export_nav_grid CONFIG_YAML DATABASE OPTIMIZED_POSES_TXT OUTPUT_DIR
#include <rtabmap/core/DBDriver.h>
#include <rtabmap/core/LocalGridMaker.h>
#include <rtabmap/core/LocalGrid.h>
#include <rtabmap/core/Signature.h>
#include <rtabmap/core/global_map/OccupancyGrid.h>
#include <yaml-cpp/yaml.h>
#include <omp.h>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include <sys/resource.h>

int main(int, char **argv)
{
    using namespace rtabmap;
    const std::string configuration = argv[1], database = argv[2], poseFile = argv[3], output = argv[4];
    const auto started = std::chrono::steady_clock::now();
    std::filesystem::create_directories(output);
    const YAML::Node config = YAML::LoadFile(configuration);
    const int requestedWorkers = config["worker_threads"].as<int>();

    // Read the original observation parameters without changing the database.
    std::unique_ptr<DBDriver> db(DBDriver::create());
    db->openConnection(database, false, true);
    ParametersMap localParameters = Parameters::getDefaultParameters();
    for(const auto &p : db->getLastParameters()) localParameters[p.first] = p.second;
    for(const auto &p : config["local_grid"])
        localParameters[p.first.as<std::string>()] = p.second.as<std::string>();
    ParametersMap globalParameters = localParameters;
    for(const auto &p : config["global_grid"])
        globalParameters[p.first.as<std::string>()] = p.second.as<std::string>();
    db->closeConnection(false);

    // Fixed map<-base poses, including intermediate nodes. No new optimization.
    std::ifstream rows(poseFile);
    std::string header;
    std::getline(rows, header);
    std::vector<int> ids, weights;
    std::vector<double> stamps;
    std::vector<Transform> poses;
    int id, weight;
    double stamp;
    while(rows >> id >> stamp >> weight)
    {
        Transform pose = Transform::getIdentity();
        for(int k = 0; k < 12; ++k) rows >> pose[k];
        ids.push_back(id);
        weights.push_back(weight);
        stamps.push_back(stamp);
        poses.push_back(pose);
    }

    // Makers and SQLite connections are not shared between workers. Native
    // normal-estimation parallelism must not create nested worker teams.
    cv::setNumThreads(1);
    omp_set_dynamic(0);
    omp_set_max_active_levels(1);
    std::vector<std::unique_ptr<DBDriver>> databases;
    std::vector<std::unique_ptr<LocalGridMaker>> makers;
    for(int worker = 0; worker < requestedWorkers; ++worker)
    {
        databases.emplace_back(DBDriver::create());
        databases.back()->openConnection(database, false, true);
        makers.emplace_back(new LocalGridMaker(localParameters));
    }
    const float localCellSize = makers.front()->getCellSize();
    LocalGridCache cache;
    std::map<int, Transform> assemblyPoses;
    std::ofstream audit(output + "/node_nav.csv");
    audit << std::setprecision(17)
          << "id,source_stamp,weight,ground_points,obstacle_points,empty_points,grid_wall_seconds\n";
    int workerThreads = 0, intermediateCount = 0, completed = 0;
    std::size_t groundCount = 0, obstacleCount = 0, emptyCount = 0;
    double gridSeconds = 0;
    #pragma omp parallel num_threads(requestedWorkers)
    {
        const int worker = omp_get_thread_num();
        #pragma omp single
        {
            workerThreads = omp_get_num_threads();
        }
        #pragma omp for ordered schedule(dynamic, 1)
        for(std::size_t i = 0; i < ids.size(); ++i)
        {
            SensorData data;
            databases[worker]->getNodeData(ids[i], data, true, true, false, false);
            data.uncompressData();
            data.setId(ids[i]);
            Signature node(data);
            node.setPose(poses[i]);
            cv::Mat ground, obstacles, empty;
            cv::Point3f viewpoint;
            const auto beforeGrid = std::chrono::steady_clock::now();
            makers[worker]->createLocalMap(node, ground, obstacles, empty, viewpoint);
            const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - beforeGrid).count();
            #pragma omp ordered
            {
                // Keep all evidence from one source node together. Native
                // OccupancyGrid assembles these original positive IDs in order;
                // worker completion order cannot change the fusion sequence.
                cache.add(ids[i], ground, obstacles, empty, localCellSize, viewpoint);
                assemblyPoses.emplace(ids[i], poses[i]);
                intermediateCount += weights[i] == -1;
                groundCount += ground.total();
                obstacleCount += obstacles.total();
                emptyCount += empty.total();
                gridSeconds += seconds;
                audit << ids[i] << ',' << stamps[i] << ',' << weights[i] << ','
                      << ground.total() << ',' << obstacles.total() << ',' << empty.total() << ',' << seconds << '\n';
                if(++completed % 100 == 0)
                    std::cout << "processed=" << completed << " id=" << ids[i] << std::endl;
            }
        }
    }
    for(auto &connection : databases) connection->closeConnection(false);
    const auto generated = std::chrono::steady_clock::now();

    // Native OccupancyGrid projects XYZ with each full optimized pose, using its
    // own configured lattice (default 0.3 m). Local segmentation uses 0.05 m,
    // depth stride 1 and a 45-degree ground gate; YAML controls log-odds fusion. No
    // footprint stamping, erosion, ray-free inference or inpainting is enabled.
    OccupancyGrid occupancy(&cache, globalParameters);
    occupancy.update(assemblyPoses);
    float xMin, yMin;
    const cv::Mat map = occupancy.getMap(xMin, yMin);
    const auto assembled = std::chrono::steady_clock::now();

    // ROS OccupancyGrid rows increase toward +Y; PGM rows increase downward.
    // Encode standard trinary map-server colors and preserve the native origin.
    std::ofstream pgm(output + "/nav_grid.pgm", std::ios::binary);
    pgm << "P5\n" << map.cols << ' ' << map.rows << "\n255\n";
    std::size_t freeCells = 0, occupiedCells = 0, unknownCells = 0;
    for(int row = map.rows - 1; row >= 0; --row)
    {
        for(int col = 0; col < map.cols; ++col)
        {
            const signed char value = map.at<signed char>(row, col);
            const unsigned char pixel = value == 100 ? 0 : value == 0 ? 254 : 205;
            pgm.put(static_cast<char>(pixel));
            freeCells += value == 0;
            occupiedCells += value == 100;
            unknownCells += value == -1;
        }
    }
    pgm.close();
    std::ofstream yaml(output + "/nav_grid.yaml");
    yaml << std::setprecision(17)
         << "image: nav_grid.pgm\nmode: trinary\nresolution: " << occupancy.getCellSize()
         << "\norigin: [" << xMin << ", " << yMin << ", 0.0]\n"
         << "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
    yaml.close();
    const auto finished = std::chrono::steady_clock::now();

    rusage usage{};
    getrusage(RUSAGE_SELF, &usage);
    std::ofstream metrics(output + "/native_nav_metrics.json");
    metrics << std::setprecision(17)
            << "{\n\"frame\":\"map\",\"resolution_m\":" << occupancy.getCellSize()
            << ",\"origin_xy_yaw\":[" << xMin << ',' << yMin << ",0],\"size_xy_cells\":[" << map.cols << ',' << map.rows << ']'
            << ",\"free_cells\":" << freeCells << ",\"occupied_cells\":" << occupiedCells << ",\"unknown_cells\":" << unknownCells
            << ",\"nodes\":" << ids.size() << ",\"intermediate_nodes\":" << intermediateCount
            << ",\"local_ground_points\":" << groundCount << ",\"local_obstacle_points\":" << obstacleCount
            << ",\"local_empty_points_used\":" << emptyCount << ",\"local_cell_size_m\":" << localCellSize
            << ",\"worker_threads\":" << workerThreads << ",\"opencv_threads\":" << cv::getNumThreads()
            << ",\"openmp_max_active_levels\":" << omp_get_max_active_levels()
            << ",\"policy\":\"native log-odds fusion in ascending source node ID order; each node's ground, obstacle and empty layers submitted together; unobserved remains unknown\""
            << ",\"limitations\":\"static geometric candidate, not verified robot traversability; no footprint inflation, terrain safety threshold, ray-free inference, inpainting or semantic vehicle removal\""
            << ",\"database_read_only\":true,\"assembly_uses_source_node_ids\":true"
            << ",\"native_grid_cumulative_seconds\":" << gridSeconds
            << ",\"generation_wall_seconds\":" << std::chrono::duration<double>(generated - started).count()
            << ",\"assembly_wall_seconds\":" << std::chrono::duration<double>(assembled - generated).count()
            << ",\"save_wall_seconds\":" << std::chrono::duration<double>(finished - assembled).count()
            << ",\"total_wall_seconds\":" << std::chrono::duration<double>(finished - started).count()
            << ",\"peak_rss_kib\":" << usage.ru_maxrss << ",\"native_parameters\":{";
    for(int stage = 0; stage < 2; ++stage)
    {
        metrics << (stage ? ",\"global\":{" : "\"local\":{");
        const auto &parameters = stage ? globalParameters : localParameters;
        bool first = true;
        for(const auto &p : parameters)
        {
            if(p.first.rfind("Grid/", 0) == 0 || p.first.rfind("GridGlobal/", 0) == 0)
            {
                if(!first) metrics << ',';
                metrics << std::quoted(p.first) << ':' << std::quoted(p.second);
                first = false;
            }
        }
        metrics << '}';
    }
    metrics << "}}\n";
    std::cout << "complete nodes=" << ids.size() << " grid=" << map.cols << 'x' << map.rows
              << " free=" << freeCells << " occupied=" << occupiedCells << " unknown=" << unknownCells
              << " wall_s=" << std::chrono::duration<double>(finished - started).count() << std::endl;
}
