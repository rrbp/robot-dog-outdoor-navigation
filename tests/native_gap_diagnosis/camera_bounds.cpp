// Calibration/scan-info fields only: no RGB, depth or point-cloud decompression.
// Usage: camera_bounds DATABASE OPTIMIZED_POSES OUTPUT_CSV
#include <rtabmap/core/DBDriver.h>
#include <rtabmap/core/CameraModel.h>
#include <rtabmap/core/StereoCameraModel.h>
#include <rtabmap/core/LaserScan.h>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>

int main(int,char **argv)
{
    using namespace rtabmap;
    std::unique_ptr<DBDriver> db(DBDriver::create());
    db->openConnection(argv[1],false,true);
    std::ifstream rows(argv[2]);std::string line;std::getline(rows,line);
    std::ofstream output(argv[3]);
    output<<"node_id,camera,width,height,fx,fy,cx,cy,camera_translation_norm,radial_bound_m,scan_format,scan_has_normals,scan_translation_norm\n"<<std::setprecision(17);
    int id;
    while(rows>>id)
    {
        std::getline(rows,line);
        std::vector<CameraModel> cameras;std::vector<StereoCameraModel> stereo;
        db->getCalibration(id,cameras,stereo);
        LaserScan scan;db->getLaserScanInfo(id,scan);
        const auto &s=scan.localTransform();
        const double scanOffset=std::sqrt(double(s.x())*s.x()+double(s.y())*s.y()+double(s.z())*s.z());
        for(std::size_t c=0;c<cameras.size();++c)
        {
            const auto &camera=cameras[c];const auto &t=camera.localTransform();
            const double offset=std::sqrt(double(t.x())*t.x()+double(t.y())*t.y()+double(t.z())*t.z());
            double rayNorm=0;
            for(int u:{0,camera.imageWidth()-1}) for(int v:{0,camera.imageHeight()-1})
            {
                const double x=(u-camera.cx())/camera.fx(),y=(v-camera.cy())/camera.fy();
                rayNorm=std::max(rayNorm,std::sqrt(x*x+y*y+1.0));
            }
            const double bound=std::max(20.0*rayNorm+offset,20.0+scanOffset)+0.3;
            output<<id<<','<<c<<','<<camera.imageWidth()<<','<<camera.imageHeight()<<','<<camera.fx()<<','<<camera.fy()<<','<<camera.cx()<<','<<camera.cy()
                  <<','<<offset<<','<<bound<<','<<scan.formatName()<<','<<scan.hasNormals()<<','<<scanOffset<<'\n';
        }
    }
    db->closeConnection(false);
}
