// Whole-view native segmentation; only the diagnostic outputs are cropped to ROI.
// Usage: diagnose DATABASE APP_CONFIG SELECTED_POSES DIAGNOSTIC_CONFIG OUTPUT
#include <rtabmap/core/DBDriver.h>
#include <rtabmap/core/LocalGridMaker.h>
#include <rtabmap/core/util3d.h>
#include <rtabmap/core/util3d_filtering.h>
#include <rtabmap/core/util3d_transforms.h>
#include <yaml-cpp/yaml.h>
#include <omp.h>
#include <array>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <vector>
#include <sys/resource.h>

struct Region { std::string name; int x0, x1, y0, y1; };
struct Evidence {
    std::array<int,6> count{};
    std::array<float,6> low, high;
    Evidence() { low.fill(std::numeric_limits<float>::infinity()); high.fill(-std::numeric_limits<float>::infinity()); }
};
struct Result {
    std::ostringstream support, counts, trace, clusters, components;
    std::vector<float> inputPoints, voxelPoints;
};

template<typename PointT>
void diagnoseSensor(const typename pcl::PointCloud<PointT>::Ptr &input,
                    const rtabmap::Transform &pose, const cv::Point3f &viewpoint,
                    rtabmap::ParametersMap parameters, int id, double stamp, int weight, int sensor,
                    float xMin, float yMin, float cellSize, int width,
                    const std::vector<Region> &regions, const std::vector<int> &angles, bool traceNative, Result &result)
{
    using namespace rtabmap;
    // Both coordinates and truncation match native OccupancyGrid.cpp. Its
    // exported origin already includes the native half-cell adjustment.
    std::map<int, Evidence> rawCells;
    for(std::size_t i=0; i<input->size(); ++i)
    {
        const auto &p = input->at(i);
        const auto world = util3d::transformPoint(cv::Point3f(p.x,p.y,p.z), pose);
        const cv::Point2i index((world.x-xMin)/cellSize, (world.y-yMin)/cellSize);
        int region=-1;
        for(std::size_t r=0; r<regions.size(); ++r)
            if(index.x>=regions[r].x0 && index.x<=regions[r].x1 && index.y>=regions[r].y0 && index.y<=regions[r].y1) region=int(r);
        if(region<0) continue;
        auto &e=rawCells[index.y*width+index.x];
        ++e.count[0]; e.low[0]=std::min(e.low[0],world.z); e.high[0]=std::max(e.high[0],world.z);
        const float record[]={float(id),float(sensor),float(i),float(index.x),float(index.y),world.x,world.y,world.z,p.x,p.y,p.z};
        result.inputPoints.insert(result.inputPoints.end(),std::begin(record),std::end(record));
    }

    float roll,pitch,yaw;
    pose.getEulerAngles(roll,pitch,yaw);
    const Transform levelToBase=Transform(0,0,0,roll,pitch,0).inverse();
    cv::Mat basePoints;
    std::vector<std::array<int,3>> labels;
    for(std::size_t a=0; a<angles.size(); ++a)
    {
        parameters["Grid/MaxGroundAngle"]=std::to_string(angles[a]);
        LocalGridMaker maker(parameters);
        pcl::IndicesPtr ground,obstacles,flatObstacles;
        const auto started=std::chrono::steady_clock::now();
        // Full sensor view enters the original native normal/cluster algorithm.
        // Cropping here would change its neighbours and largest ground cluster.
        const auto level=maker.segmentCloud<PointT>(input,pcl::IndicesPtr(new std::vector<int>),pose,viewpoint,ground,obstacles,&flatObstacles);
        const double seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
        if(a==0)
        {
            basePoints=util3d::transformLaserScan(util3d::laserScanFromPointCloud(*level),levelToBase).data();
            labels.resize(level->size());
        }
        for(int i:*ground) labels[i][a]|=1;
        for(int i:*obstacles) labels[i][a]|=2;
        for(int i:*flatObstacles) labels[i][a]|=4;
        if(traceNative)
        {
            // Reuse the exact public normal gate, not an approximated normal
            // estimator. Min-size=1 components expose the native size gate;
            // min-size=10 clusters remain the unchanged classification rule.
            pcl::IndicesPtr all(new std::vector<int>(level->size()));
            for(std::size_t k=0;k<level->size();++k) all->at(k)=int(k);
            const auto flat=util3d::normalFiltering(level,all,float(angles[a]*M_PI/180.0),Eigen::Vector4f(0,0,1,0),20,
                Eigen::Vector4f(viewpoint.x,viewpoint.y,viewpoint.z,1),0.0f);
            std::vector<int> flatFlag(level->size()),flatCluster(level->size(),-1),flatComponentId(level->size(),-1),flatComponentSize(level->size()),otherComponentSize(level->size());
            std::vector<pcl::IndicesPtr> acceptedClusters;
            int largest=-1;
            if(!flat->empty())
            {
                for(int k:*flat) flatFlag[k]=1;
                acceptedClusters=util3d::extractClusters(level,flat,0.1f,10,std::numeric_limits<int>::max(),&largest);
                const auto components=util3d::extractClusters(level,flat,0.1f,1,std::numeric_limits<int>::max());
                for(std::size_t c=0;c<components.size();++c)
                {
                    float low=std::numeric_limits<float>::infinity(),high=-std::numeric_limits<float>::infinity();
                    int nGround=0,nObstacle=0;
                    for(int k:*components[c])
                    {
                        flatComponentId[k]=int(c);flatComponentSize[k]=int(components[c]->size());
                        low=std::min(low,level->at(k).z);high=std::max(high,level->at(k).z);
                        nGround+=bool(labels[k][a]&1);nObstacle+=bool(labels[k][a]&2);
                    }
                    result.components<<id<<','<<sensor<<','<<angles[a]<<','<<c<<','<<components[c]->size()<<','<<low<<','<<high
                        <<','<<nGround<<','<<nObstacle<<','<<components[c]->size()-nGround-nObstacle<<'\n';
                }
            }
            pcl::IndicesPtr other(new std::vector<int>);
            for(std::size_t k=0;k<level->size();++k) if(!(labels[k][a]&1)) other->push_back(int(k));
            if(!other->empty()) for(const auto &component:util3d::extractClusters(level,other,0.1f,1))
                for(int k:*component) otherComponentSize[k]=int(component->size());
            for(std::size_t c=0;c<acceptedClusters.size();++c)
            {
                float low=std::numeric_limits<float>::infinity(),high=-std::numeric_limits<float>::infinity();double sum=0;
                for(int k:*acceptedClusters[c])
                {
                    flatCluster[k]=int(c);const float z=level->at(k).z;low=std::min(low,z);high=std::max(high,z);sum+=z;
                }
                result.clusters<<id<<','<<sensor<<','<<angles[a]<<','<<c<<','<<acceptedClusters[c]->size()<<','<<low<<','<<high<<','<<sum/acceptedClusters[c]->size()<<','<<int(int(c)==largest)<<'\n';
            }
            for(int k=0;k<basePoints.cols;++k)
            {
                const float *p=basePoints.ptr<float>()+k*basePoints.channels();
                const auto world=util3d::transformPoint(cv::Point3f(p[0],p[1],p[2]),pose);
                const cv::Point2i index((world.x-xMin)/cellSize,(world.y-yMin)/cellSize);
                int region=-1;
                for(std::size_t r=0;r<regions.size();++r)
                    if(index.x>=regions[r].x0 && index.x<=regions[r].x1 && index.y>=regions[r].y0 && index.y<=regions[r].y1) region=int(r);
                if(region<0) continue;
                result.trace<<id<<','<<sensor<<','<<k<<','<<angles[a]<<','<<index.x<<','<<index.y<<','<<world.x<<','<<world.y<<','<<world.z<<','<<level->at(k).z
                    <<','<<flatFlag[k]<<','<<flatCluster[k]<<','<<flatComponentSize[k]<<','<<otherComponentSize[k]<<','<<int(bool(labels[k][a]&1))
                    <<','<<int(bool(labels[k][a]&2))<<','<<int(bool(labels[k][a]&4))<<','<<largest<<','<<flatComponentId[k]<<'\n';
            }
        }
        result.counts << id << ',' << stamp << ',' << weight << ',' << sensor << ',' << angles[a]
                      << ',' << input->size() << ',' << level->size() << ',' << ground->size() << ',' << obstacles->size()
                      << ",0," << flatObstacles->size() << ',' << seconds << '\n';

        auto cells=rawCells;
        for(int i=0; i<basePoints.cols; ++i)
        {
            const float *p=basePoints.ptr<float>()+i*basePoints.channels();
            const auto world=util3d::transformPoint(cv::Point3f(p[0],p[1],p[2]),pose);
            const cv::Point2i index((world.x-xMin)/cellSize,(world.y-yMin)/cellSize);
            int region=-1;
            for(std::size_t r=0; r<regions.size(); ++r)
                if(index.x>=regions[r].x0 && index.x<=regions[r].x1 && index.y>=regions[r].y0 && index.y<=regions[r].y1) region=int(r);
            if(region<0) continue;
            auto &e=cells[index.y*width+index.x];
            const int flag=labels[i][a];
            const std::array<bool,6> present={false,true,bool(flag&1),bool(flag&2),!(flag&3),bool(flag&4)};
            for(int k=1;k<6;++k) if(present[k])
            {
                ++e.count[k]; e.low[k]=std::min(e.low[k],world.z); e.high[k]=std::max(e.high[k],world.z);
            }
        }
        for(const auto &entry:cells)
        {
            const int col=entry.first%width,row=entry.first/width;
            std::string region;
            for(const auto &r:regions) if(col>=r.x0 && col<=r.x1 && row>=r.y0 && row<=r.y1) region=r.name;
            result.support << id << ',' << stamp << ',' << weight << ',' << region << ',' << sensor << ',' << angles[a] << ',' << col << ',' << row;
            for(int n:entry.second.count) result.support << ',' << n;
            for(int k=0;k<6;++k)
            {
                result.support << ',';
                if(entry.second.count[k]) result.support << entry.second.low[k];
                result.support << ',';
                if(entry.second.count[k]) result.support << entry.second.high[k];
            }
            result.support << '\n';
        }
    }
    // Every ROI voxel is retained once with labels for all three angles.
    for(int i=0;i<basePoints.cols;++i)
    {
        const float *p=basePoints.ptr<float>()+i*basePoints.channels();
        const auto world=util3d::transformPoint(cv::Point3f(p[0],p[1],p[2]),pose);
        const cv::Point2i index((world.x-xMin)/cellSize,(world.y-yMin)/cellSize);
        int region=-1;
        for(std::size_t r=0;r<regions.size();++r)
            if(index.x>=regions[r].x0 && index.x<=regions[r].x1 && index.y>=regions[r].y0 && index.y<=regions[r].y1) region=int(r);
        if(region<0) continue;
        const float record[]={float(id),float(sensor),float(i),float(index.x),float(index.y),world.x,world.y,world.z,p[0],p[1],p[2],float(labels[i][0]),float(labels[i][1]),float(labels[i][2])};
        result.voxelPoints.insert(result.voxelPoints.end(),std::begin(record),std::end(record));
    }
}

int main(int,char **argv)
{
    using namespace rtabmap;
    const auto started=std::chrono::steady_clock::now();
    const std::string database=argv[1],appConfig=argv[2],selectedFile=argv[3],diagnosticConfig=argv[4],output=argv[5];
    const auto config=YAML::LoadFile(appConfig), settings=YAML::LoadFile(diagnosticConfig);
    const float xMin=settings["origin"][0].as<float>(),yMin=settings["origin"][1].as<float>(),cellSize=settings["resolution"].as<float>();
    const int width=settings["width"].as<int>(),workers=4;
    const bool traceNative=settings["trace_native_flat"].as<bool>(false);
    const auto angles=settings["ground_angles"].as<std::vector<int>>(std::vector<int>{10,20,35});
    std::vector<Region> regions;
    for(const auto &r:settings["regions"])
    {
        const auto b=r["bbox"];
        regions.push_back({r["name"].as<std::string>(),int((b[0].as<float>()-xMin)/cellSize),int((b[1].as<float>()-xMin)/cellSize),
                           int((b[2].as<float>()-yMin)/cellSize),int((b[3].as<float>()-yMin)/cellSize)});
    }
    std::unique_ptr<DBDriver> metadata(DBDriver::create());
    metadata->openConnection(database,false,true);
    ParametersMap parameters=Parameters::getDefaultParameters();
    for(const auto &p:metadata->getLastParameters()) parameters[p.first]=p.second;
    for(const auto &p:config["local_grid"]) parameters[p.first.as<std::string>()]=p.second.as<std::string>();
    metadata->closeConnection(false);
    const int depthStride=settings["depth_stride"].as<int>(std::stoi(parameters["Grid/DepthDecimation"]));
    parameters["Grid/DepthDecimation"]=std::to_string(depthStride);
    std::ifstream rows(selectedFile); std::string header; std::getline(rows,header);
    std::vector<int> ids,weights;std::vector<double> stamps;std::vector<Transform> poses;
    int id,weight;double stamp;
    while(rows>>id>>stamp>>weight)
    {
        auto pose=Transform::getIdentity();for(int k=0;k<12;++k) rows>>pose[k];
        ids.push_back(id);weights.push_back(weight);stamps.push_back(stamp);poses.push_back(pose);
    }
    std::vector<std::unique_ptr<DBDriver>> databases;
    for(int worker=0;worker<workers;++worker)
    {
        databases.emplace_back(DBDriver::create());databases.back()->openConnection(database,false,true);
    }
    std::ofstream support(output+"/node_cell_support.csv"),counts(output+"/node_counts.csv");
    support << "node_id,stamp,weight,roi,sensor,angle,col,row,prevoxel_points,input_points,ground_points,obstacle_points,ignored_points,flat_obstacle_points";
    for(const auto &name:{"prevoxel","input","ground","obstacle","ignored","flat_obstacle"}) support << ',' << name << "_min_map_z," << name << "_max_map_z";
    support << '\n';
    counts << "node_id,stamp,weight,sensor,angle,prevoxel_points,input_points,ground_points,obstacle_points,empty_points,flat_obstacle_points,native_seconds\n";
    std::ofstream inputPoints(output+"/roi_prevoxel.bin",std::ios::binary),voxelPoints(output+"/roi_voxels.bin",std::ios::binary);
    std::ofstream trace,clusters,components;
    if(traceNative)
    {
        trace.open(output+"/trace_points.csv");clusters.open(output+"/trace_clusters.csv");components.open(output+"/trace_components.csv");
        trace<<"node_id,sensor,point_index,angle,col,row,map_x,map_y,map_z,leveled_z,flat_candidate,flat_cluster,flat_component_size_min1,nonground_component_size_min1,ground,obstacle,flat_obstacle,reference_cluster,flat_component_id_min1\n";
        clusters<<"node_id,sensor,angle,cluster,points,min_leveled_z,max_leveled_z,centroid_leveled_z,is_reference\n";
        components<<"node_id,sensor,angle,component,points,min_leveled_z,max_leveled_z,ground_points,obstacle_points,ignored_points\n";
    }
    cv::setNumThreads(1);omp_set_dynamic(0);omp_set_max_active_levels(1);
    int completed=0;
    #pragma omp parallel num_threads(workers)
    {
        const int worker=omp_get_thread_num();
        #pragma omp for ordered schedule(dynamic,1)
        for(std::size_t i=0;i<ids.size();++i)
        {
            SensorData data;databases[worker]->getNodeData(ids[i],data,true,true,false,false);data.uncompressData();data.setId(ids[i]);
            Result result;result.support << std::setprecision(17);result.counts << std::setprecision(17);result.trace<<std::setprecision(17);result.clusters<<std::setprecision(17);result.components<<std::setprecision(17);
            // Match the native Sensor=2 preparation separately for each sensor.
            const auto scan=util3d::rangeFiltering(util3d::downsample(data.laserScanRaw(),1),0.0f,20.0f);
            const auto scanCloud=util3d::laserScanToPointCloud(scan,scan.localTransform());
            const auto &scanTransform=scan.localTransform();
            diagnoseSensor<pcl::PointXYZ>(scanCloud,poses[i],cv::Point3f(scanTransform.x(),scanTransform.y(),scanTransform.z()),parameters,
                ids[i],stamps[i],weights[i],0,xMin,yMin,cellSize,width,regions,angles,traceNative,result);
            pcl::IndicesPtr indices(new std::vector<int>);
            const auto rgb=util3d::cloudRGBFromSensorData(data,depthStride,20.0f,0.0f,indices.get(),parameters,std::vector<float>{0,0,0,0});
            const LaserScan depthScan(util3d::laserScanFromPointCloud(*rgb,indices),0,0.0f);
            const auto depthCloud=util3d::laserScanToPointCloudRGB(depthScan,depthScan.localTransform());
            cv::Point3f viewpoint;
            for(const auto &camera:data.cameraModels())
            {
                viewpoint.x+=camera.localTransform().x();viewpoint.y+=camera.localTransform().y();viewpoint.z+=camera.localTransform().z();
            }
            viewpoint.x/=data.cameraModels().size();viewpoint.y/=data.cameraModels().size();viewpoint.z/=data.cameraModels().size();
            diagnoseSensor<pcl::PointXYZRGB>(depthCloud,poses[i],viewpoint,parameters,ids[i],stamps[i],weights[i],1,xMin,yMin,cellSize,width,regions,angles,traceNative,result);
            #pragma omp ordered
            {
                support<<result.support.str();counts<<result.counts.str();
                if(traceNative) { trace<<result.trace.str();clusters<<result.clusters.str();components<<result.components.str(); }
                inputPoints.write(reinterpret_cast<const char*>(result.inputPoints.data()),result.inputPoints.size()*sizeof(float));
                voxelPoints.write(reinterpret_cast<const char*>(result.voxelPoints.data()),result.voxelPoints.size()*sizeof(float));
                if(++completed%100==0) std::cout<<"processed="<<completed<<" id="<<ids[i]<<std::endl;
            }
        }
    }
    for(auto &db:databases) db->closeConnection(false);
    support.close();counts.close();inputPoints.close();voxelPoints.close();
    rusage usage{};getrusage(RUSAGE_SELF,&usage);
    std::ofstream metrics(output+"/native_metrics.json");
    metrics<<std::setprecision(17)<<"{\"nodes\":"<<ids.size()<<",\"depth_stride\":"<<depthStride<<",\"angle_count\":"<<angles.size()<<",\"worker_threads\":4,\"database_read_only\":true,\"full_view_segmentation_before_roi_crop\":true,\"wall_seconds\":"
           <<std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()<<",\"peak_rss_kib\":"<<usage.ru_maxrss<<"}\n";
    std::cout<<"complete nodes="<<ids.size()<<std::endl;
}
