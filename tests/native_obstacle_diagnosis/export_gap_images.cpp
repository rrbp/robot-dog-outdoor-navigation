// Small read-only evidence export, before/at/after the two navigation gaps.
#include <rtabmap/core/DBDriver.h>
#include <rtabmap/core/SensorData.h>
#include <opencv2/imgcodecs.hpp>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <set>

int main(int argc, char **argv)
{
    using namespace rtabmap;
    const std::string database=argv[1], poseFile=argv[2], output=argv[3];
    const std::set<int> selected={1,19,1638,1654,1672,1690,3625,3633,3642};
    std::filesystem::create_directories(output);
    std::unique_ptr<DBDriver> db(DBDriver::create());
    db->openConnection(database,false,true);
    std::ifstream rows(poseFile);
    // --all exports exactly the IDs listed in the input pose file.
    const bool all = argc == 5 && std::string(argv[4]) == "--all";
    std::ofstream rawPoses(output+"/raw_poses.txt");
    rawPoses << std::setprecision(17) << "# id stamp weight raw_odom_from_base_3x4\n";
    std::string header;
    std::getline(rows,header);
    int id,weight;
    double stamp;
    while(rows>>id>>stamp>>weight)
    {
        Transform pose=Transform::getIdentity();
        for(int k=0;k<12;++k) rows>>pose[k];
        if(!all && selected.count(id)==0) continue;
        Transform rawPose, truth;
        int mapId, rawWeight;
        double rawStamp;
        std::string label;
        std::vector<float> velocity;
        GPS gps;
        EnvSensors sensors;
        db->getNodeInfo(id,rawPose,mapId,rawWeight,label,rawStamp,truth,velocity,gps,sensors);
        rawPoses<<id<<' '<<rawStamp<<' '<<rawWeight;
        for(int k=0;k<12;++k) rawPoses<<' '<<rawPose[k];
        rawPoses<<'\n';
        SensorData data;
        db->getNodeData(id,data,true,false,false,false);
        data.uncompressData();
        const CameraModel &camera=data.cameraModels().at(0);
        const cv::Mat rgb=data.imageRaw(), depth=data.depthOrRightRaw(), k=camera.K(), d=camera.D();
        const std::string prefix=output+"/node_"+std::to_string(id);
        cv::imwrite(prefix+"_rgb.png",rgb);
        std::ofstream raw(prefix+"_depth.f32",std::ios::binary);
        for(int row=0;row<depth.rows;++row) raw.write(reinterpret_cast<const char*>(depth.ptr<float>(row)),depth.cols*sizeof(float));
        std::ofstream meta(prefix+".json");
        meta<<std::setprecision(17)<<"{\"node_id\":"<<id<<",\"source_stamp\":"<<stamp<<",\"weight\":"<<weight
            <<",\"width\":"<<depth.cols<<",\"height\":"<<depth.rows<<",\"depth_units\":\"optical z metres\",\"depth_dtype\":\"float32\",\"camera_model_count\":"<<data.cameraModels().size()
            <<",\"K\":[";
        for(int row=0;row<3;++row) for(int col=0;col<3;++col) meta<<(row||col?",":"")<<k.at<double>(row,col);
        meta<<"],\"D\":[";
        for(std::size_t i=0;i<d.total();++i) meta<<(i?",":"")<<d.ptr<double>()[i];
        meta<<"],\"base_from_camera_3x4\":[";
        for(int i=0;i<12;++i) meta<<(i?",":"")<<camera.localTransform()[i];
        meta<<"],\"map_from_base_3x4\":[";
        for(int i=0;i<12;++i) meta<<(i?",":"")<<pose[i];
        meta<<"],\"raw_odom_from_base_3x4\":[";
        for(int i=0;i<12;++i) meta<<(i?",":"")<<rawPose[i];
        meta<<"],\"extrinsics_status\":\"saved candidate, physical optical extrinsics not accepted\"}\n";
    }
    db->closeConnection(false);
}
