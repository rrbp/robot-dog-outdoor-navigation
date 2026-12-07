// Native RTAB terrain regeneration: one fixed graph, two depth sampling choices.
// Usage: export_dense_terrain graph|depth_full|grid_coarse DATABASE SHARED_DIR OUTPUT_DIR
#include <rtabmap/core/DBDriver.h>
#include <rtabmap/core/LocalGridMaker.h>
#include <rtabmap/core/Rtabmap.h>
#include <rtabmap/core/Signature.h>
#include <rtabmap/core/util3d.h>
#include <rtabmap/core/util3d_filtering.h>
#include <pcl/common/io.h>
#include <pcl/io/pcd_io.h>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include <omp.h>
#include <sys/resource.h>

int main(int argc, char **argv)
{
    using namespace rtabmap;
    const std::string mode = argv[1], database = argv[2], shared = argv[3], output = argv[4];
    std::filesystem::create_directories(output);
    const auto started = std::chrono::steady_clock::now();
    std::unique_ptr<DBDriver> db(DBDriver::create());
    db->openConnection(database, false, true); // The source database is read-only.
    ParametersMap parameters = db->getLastParameters();

    // Ask RTAB for one globally optimized connected graph, including intermediate
    // nodes. No images are processed and no new constraints or database are saved.
    if(mode == "graph")
    {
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

        std::ofstream rows(shared + "/optimized_poses.txt");
        rows << "# id stamp_seconds weight r11 r12 r13 tx r21 r22 r23 ty r31 r32 r33 tz\n";
        rows << std::setprecision(17);
        std::ofstream json(shared + "/optimized_poses.json");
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
        return 0;
    }

    // Regenerate every selected node from BOTH saved depth and LiDAR, not from
    // cached local grids or the ROS lazy-rebuild path that requests depth only.
    const int decimation = mode == "depth_full" ? 1 : 4;
    parameters[Parameters::kGridDepthDecimation()] = std::to_string(decimation);
    std::ofstream parameterFile(output + "/native_grid_parameters.txt");
    for(const auto &p : parameters)
        if(p.first.rfind("Grid/", 0) == 0) parameterFile << p.first << '=' << p.second << '\n';
    std::ifstream rows(shared + "/optimized_poses.txt");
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
    db->closeConnection(false);

    // LocalGridMaker temporarily changes instance parameters while handling a
    // scan. Give each worker its own maker and read-only SQLite connection.
    // Native normal estimation must not spawn another team inside every worker.
    const int requestedWorkers = 4;
    cv::setNumThreads(1);
    omp_set_dynamic(0);
    omp_set_max_active_levels(1);
    std::vector<std::unique_ptr<DBDriver>> databases;
    std::vector<std::unique_ptr<LocalGridMaker>> makers;
    for(int worker = 0; worker < requestedWorkers; ++worker)
    {
        databases.emplace_back(DBDriver::create());
        databases.back()->openConnection(database, false, true);
        makers.emplace_back(new LocalGridMaker(parameters));
    }
    const float voxelSize = makers.front()->getCellSize();
    std::ofstream audit(output + "/node_terrain.csv");
    audit << std::setprecision(17)
          << "id,source_stamp,weight,rgb_width,rgb_height,depth_width,depth_height,scan_points,ground_points,obstacle_points,empty_points,grid_wall_seconds\n";
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr assembled(new pcl::PointCloud<pcl::PointXYZRGB>);
    int nodeCount = 0, intermediateCount = 0, workerThreads = 0;
    double gridSeconds = 0;
    std::size_t groundCount = 0, intermediateGroundCount = 0, obstacleCount = 0;
    #pragma omp parallel num_threads(requestedWorkers)
    {
        const int worker = omp_get_thread_num();
        #pragma omp single
        {
            workerThreads = omp_get_num_threads();
        }

        // The ordered section preserves the serial cloud/CSV order. At most
        // one node per worker is in flight, rather than retaining all images.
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

            // Native local-grid XYZ coordinates are in this node's base frame.
            // Move them into the SAME fixed map frame for both choices.
            pcl::PointCloud<pcl::PointXYZRGB>::Ptr transformed(new pcl::PointCloud<pcl::PointXYZRGB>);
            if(!ground.empty())
                transformed = util3d::laserScanToPointCloudRGB(
                    LaserScan::backwardCompatibility(ground), poses[i], 0, 255, 0);
            #pragma omp ordered
            {
                *assembled += *transformed;
                gridSeconds += seconds;
                ++nodeCount;
                intermediateCount += weights[i] == -1;
                groundCount += ground.total();
                intermediateGroundCount += weights[i] == -1 ? ground.total() : 0;
                obstacleCount += obstacles.total();
                audit << ids[i] << ',' << stamps[i] << ',' << weights[i] << ','
                      << data.imageRaw().cols << ',' << data.imageRaw().rows << ','
                      << data.depthOrRightRaw().cols << ',' << data.depthOrRightRaw().rows << ','
                      << data.laserScanRaw().size() << ',' << ground.total() << ','
                      << obstacles.total() << ',' << empty.total() << ',' << seconds << '\n';
                if(nodeCount % 100 == 0) std::cout << "processed=" << nodeCount << " id=" << ids[i] << std::endl;
            }
        }
    }
    for(auto &connection : databases) connection->closeConnection(false);

    // Match cloud_ground's final native global voxel filter (Grid/CellSize=0.05 m).
    assembled = util3d::voxelize(assembled, voxelSize);
    // Downstream PCL/plotting consumes three float fields (XYZ, meters), not RGB.
    pcl::PointCloud<pcl::PointXYZ> xyz;
    pcl::copyPointCloud(*assembled, xyz);
    pcl::io::savePCDFileBinary(output + "/global_ground.pcd", xyz);
    const double wallSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    rusage usage;
    getrusage(RUSAGE_SELF, &usage);
    std::ofstream summary(output + "/native_terrain_metrics.json");
    summary << std::setprecision(17)
            << "{\n\"mode\":\"" << mode << "\",\"frame\":\"map\",\"coordinates_units\":\"m\","
            << "\"depth_decimation\":" << decimation << ",\"global_voxel_m\":" << voxelSize
            << ",\"worker_threads\":" << workerThreads << ",\"requested_worker_threads\":" << requestedWorkers
            << ",\"opencv_threads\":" << cv::getNumThreads() << ",\"openmp_max_active_levels\":" << omp_get_max_active_levels()
            << ",\n\"nodes\":" << nodeCount << ",\"intermediate_nodes\":" << intermediateCount
            << ",\"local_ground_points\":" << groundCount
            << ",\"intermediate_local_ground_points\":" << intermediateGroundCount
            << ",\"local_obstacle_points\":" << obstacleCount
            << ",\"global_ground_points\":" << assembled->size()
            << ",\n\"native_grid_cumulative_seconds\":" << gridSeconds << ",\"wall_seconds\":" << wallSeconds
            << ",\"peak_rss_kib\":" << usage.ru_maxrss << "}\n";
    std::cout << "complete nodes=" << nodeCount << " map_ground=" << assembled->size()
              << " wall_s=" << wallSeconds << std::endl;
}
