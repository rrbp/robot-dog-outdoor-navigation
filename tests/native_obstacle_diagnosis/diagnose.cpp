// Read-only saved-observation diagnosis: selected nodes, sensors 0/1, height 0/1.
#include <rtabmap/core/DBDriver.h>
#include <rtabmap/core/LocalGridMaker.h>
#include <rtabmap/core/Signature.h>
#include <rtabmap/core/util3d.h>
#include <rtabmap/core/util3d_filtering.h>
#include <opencv2/imgcodecs.hpp>
#include <yaml-cpp/yaml.h>
#include <omp.h>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <numeric>

// Trace two existing cases through public native operations. No reclassification
// of the already-filtered outputs: the input is the same original sensor cloud.
template<typename PointT>
void traceSegmentation(const typename pcl::PointCloud<PointT>::Ptr &input,
                       const pcl::IndicesPtr &inputIndices,
                       const rtabmap::Transform &pose, const cv::Point3f &viewpoint,
                       const rtabmap::LocalGridMaker &maker, int id, int sensor,
                       std::size_t expectedGround, std::size_t expectedObstacles,
                       const std::string &output)
{
    using namespace rtabmap;
    pcl::IndicesPtr ground, obstacles, flatObstacles;
    const auto cloud = maker.segmentCloud<PointT>(input, inputIndices, pose, viewpoint, ground, obstacles, &flatObstacles);
    pcl::IndicesPtr indices(new std::vector<int>(cloud->size()));
    std::iota(indices->begin(), indices->end(), 0);
    // This trace is height=0 only: no footprint, height or radius crop is active.
    const auto flat = util3d::normalFiltering(cloud, indices, float(10.0*M_PI/180.0), Eigen::Vector4f(0,0,1,0), 20,
                                             Eigen::Vector4f(viewpoint.x,viewpoint.y,viewpoint.z,1), 0.0f);
    int largest = -1;
    std::vector<pcl::IndicesPtr> clusters;
    if(!flat->empty()) clusters = util3d::extractClusters(cloud, flat, 0.1f, 10, std::numeric_limits<int>::max(), &largest);
    std::vector<int> groundFlag(cloud->size()), obstacleFlag(cloud->size()), flatObstacleFlag(cloud->size()), flatFlag(cloud->size()), clusterIds(cloud->size(), -1);
    for(int i : *ground) groundFlag[i] = 1;
    for(int i : *obstacles) obstacleFlag[i] = 1;
    for(int i : *flatObstacles) flatObstacleFlag[i] = 1;
    for(int i : *flat) flatFlag[i] = 1;
    const std::string stem = output + "/trace_" + std::to_string(id) + "_sensor" + std::to_string(sensor);
    std::ofstream summary(stem + ".json");
    summary << std::setprecision(12) << "{\"node_id\":" << id << ",\"sensor\":" << sensor << ",\"height_limit\":0,\"voxel_points\":" << cloud->size()
            << ",\"flat_candidates\":" << flat->size() << ",\"ground\":" << ground->size() << ",\"obstacles\":" << obstacles->size()
            << ",\"flat_obstacles\":" << flatObstacles->size() << ",\"signature_ground\":" << expectedGround << ",\"signature_obstacles\":" << expectedObstacles
            << ",\"largest_cluster\":" << largest << ",\"clusters\":[";
    for(std::size_t k = 0; k < clusters.size(); ++k)
    {
        float low = std::numeric_limits<float>::max(), high = std::numeric_limits<float>::lowest();
        double sum = 0;
        for(int i : *clusters[k])
        {
            clusterIds[i] = int(k);
            const float z = cloud->at(i).z;
            low = std::min(low,z); high = std::max(high,z); sum += z;
        }
        summary << (k?",":"") << "{\"cluster\":" << k << ",\"points\":" << clusters[k]->size()
                << ",\"min_z\":" << low << ",\"max_z\":" << high << ",\"centroid_z\":" << sum/clusters[k]->size() << '}';
    }
    summary << "]}\n";
    float roll, pitch, yaw;
    pose.getEulerAngles(roll,pitch,yaw);
    const Transform mapFromLevel = pose * Transform(0,0,0,roll,pitch,0).inverse();
    std::ofstream rows(stem + ".csv");
    rows << "index,map_x,map_y,map_z,level_x,level_y,level_z,flat_candidate,flat_cluster,ground,obstacle,flat_obstacle\n" << std::setprecision(9);
    for(std::size_t i = 0; i < cloud->size(); ++i)
    {
        const auto &p = cloud->at(i);
        rows << i << ',' << mapFromLevel[0]*p.x+mapFromLevel[1]*p.y+mapFromLevel[2]*p.z+mapFromLevel[3]
             << ',' << mapFromLevel[4]*p.x+mapFromLevel[5]*p.y+mapFromLevel[6]*p.z+mapFromLevel[7]
             << ',' << mapFromLevel[8]*p.x+mapFromLevel[9]*p.y+mapFromLevel[10]*p.z+mapFromLevel[11]
             << ',' << p.x << ',' << p.y << ',' << p.z << ',' << flatFlag[i] << ',' << clusterIds[i]
             << ',' << groundFlag[i] << ',' << obstacleFlag[i] << ',' << flatObstacleFlag[i] << '\n';
    }
}

int main(int, char **argv)
{
    using namespace rtabmap;
    const std::string database = argv[1], configFile = argv[2], selectedFile = argv[3], output = argv[4];
    cv::setNumThreads(1);
    omp_set_num_threads(1);
    omp_set_max_active_levels(1);
    std::unique_ptr<DBDriver> db(DBDriver::create());
    db->openConnection(database, false, true);
    ParametersMap parameters = Parameters::getDefaultParameters();
    for(const auto &p : db->getLastParameters()) parameters[p.first] = p.second;
    const YAML::Node config = YAML::LoadFile(configFile);
    for(const auto &p : config["local_grid"])
        parameters[p.first.as<std::string>()] = p.second.as<std::string>();

    std::ifstream selected(selectedFile);
    std::string header;
    std::getline(selected, header);
    std::ofstream points(output + "/points.bin", std::ios::binary);
    std::ofstream scanMetadata(output + "/scan_metadata.jsonl");
    scanMetadata << std::setprecision(12);
    std::ofstream counts(output + "/native_counts.csv");
    counts << "node_id,sensor,height_limit,ground_points,obstacle_points,empty_points,wall_seconds\n" << std::setprecision(12);
    int id, weight;
    double stamp;
    while(selected >> id >> stamp >> weight)
    {
        Transform pose = Transform::getIdentity();
        for(int k = 0; k < 12; ++k) selected >> pose[k];
        SensorData data;
        db->getNodeData(id, data, true, true, false, false);
        data.uncompressData();
        data.setId(id);
        Signature node(data);
        node.setPose(pose);
        cv::imwrite(output + "/rgb_" + std::to_string(id) + ".jpg", data.imageRaw(), {cv::IMWRITE_JPEG_QUALITY, 92});
        const LaserScan &scan = data.laserScanRaw();
        const Transform scanToBase = scan.localTransform();
        int negativeNormals = 0, upwardNormals = 0, zeroNormals = 0;
        if(scan.hasNormals())
        {
            for(int row = 0; row < scan.data().rows; ++row)
            {
                const float *values = scan.data().ptr<float>(row);
                for(int col = 0; col < scan.data().cols; ++col)
                {
                    const float *n = values + col*scan.channels() + scan.getNormalsOffset();
                    const float nx = scanToBase[0]*n[0]+scanToBase[1]*n[1]+scanToBase[2]*n[2];
                    const float ny = scanToBase[4]*n[0]+scanToBase[5]*n[1]+scanToBase[6]*n[2];
                    const float nz = scanToBase[8]*n[0]+scanToBase[9]*n[1]+scanToBase[10]*n[2];
                    const float length = std::sqrt(nx*nx+ny*ny+nz*nz);
                    const float levelZ = pose[8]*nx+pose[9]*ny+pose[10]*nz;
                    zeroNormals += length == 0;
                    negativeNormals += levelZ < 0;
                    upwardNormals += levelZ > length*std::cos(10.0*M_PI/180.0);
                }
            }
        }
        scanMetadata << "{\"node_id\":" << id << ",\"format\":\"" << scan.formatName()
                     << "\",\"channels\":" << scan.channels() << ",\"has_normals\":" << (scan.hasNormals()?"true":"false")
                     << ",\"input_points\":" << scan.data().total() << ",\"leveled_normal_z_negative\":" << negativeNormals
                     << ",\"normal_zero_length\":" << zeroNormals << ",\"leveled_normal_within_10deg_up\":" << upwardNormals
                     << ",\"ground_normals_up\":\"" << parameters.at("Icp/PointToPlaneGroundNormalsUp") << "\",\"scan_to_base_3x4\":[";
        for(int k = 0; k < 12; ++k) scanMetadata << (k?",":"") << scanToBase[k];
        scanMetadata << "]}\n";
        for(int sensor : {0, 1})
        {
            for(int height : {0, 1})
            {
                parameters["Grid/Sensor"] = std::to_string(sensor);
                parameters["Grid/MaxObstacleHeight"] = std::to_string(height);
                LocalGridMaker maker(parameters);
                cv::Mat ground, obstacles, empty;
                cv::Point3f viewpoint;
                const auto start = std::chrono::steady_clock::now();
                maker.createLocalMap(node, ground, obstacles, empty, viewpoint);
                const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
                counts << id << ',' << sensor << ',' << height << ',' << ground.total() << ',' << obstacles.total() << ',' << empty.total() << ',' << seconds << '\n';
                if(id == 707 && sensor == 0 && height == 0)
                {
                    const LaserScan filtered = util3d::rangeFiltering(data.laserScanRaw(), 0.0f, 20.0f);
                    const auto cloud = util3d::laserScanToPointCloud(filtered, filtered.localTransform());
                    traceSegmentation<pcl::PointXYZ>(cloud, pcl::IndicesPtr(new std::vector<int>), pose, viewpoint, maker, id, sensor, ground.total(), obstacles.total(), output);
                }
                if(id == 2085 && sensor == 1 && height == 0)
                {
                    pcl::IndicesPtr indices(new std::vector<int>);
                    const auto cloud = util3d::cloudRGBFromSensorData(data, 4, 20.0f, 0.0f, indices.get(), parameters, std::vector<float>{0,0,0,0});
                    traceSegmentation<pcl::PointXYZRGB>(cloud, indices, pose, viewpoint, maker, id, sensor, ground.total(), obstacles.total(), output);
                }

                // Native 3D cells are returned in body/base coordinates. Reapply
                // roll/pitch for segmentation height; yaw does not affect z.
                // MapFrameProjection=false: leveled z excludes pose.z translation.
                const cv::Mat layers[] = {ground, obstacles, empty};
                for(int label = 0; label < 3; ++label)
                {
                    const cv::Mat &cells = layers[label];
                    for(int row = 0; row < cells.rows; ++row)
                    {
                        const float *values = cells.ptr<float>(row);
                        for(int col = 0; col < cells.cols; ++col)
                        {
                            const float *p = values + col * cells.channels();
                            const float x = p[0], y = p[1], z = p[2];
                            const float levelZ = pose[8]*x + pose[9]*y + pose[10]*z;
                            const float record[] = {float(id), float(sensor), float(height), float(label),
                                pose[0]*x + pose[1]*y + pose[2]*z + pose[3],
                                pose[4]*x + pose[5]*y + pose[6]*z + pose[7],
                                levelZ + pose[11], levelZ, x, y, z};
                            points.write(reinterpret_cast<const char *>(record), sizeof(record));
                        }
                    }
                }
                std::cout << "node=" << id << " sensor=" << sensor << " height=" << height
                          << " ground=" << ground.total() << " obstacles=" << obstacles.total() << std::endl;
            }
        }
    }
    db->closeConnection(false);
}
