#pragma once

#include <rtabmap/core/Parameters.h>
#include <opencv2/core/mat.hpp>
#include <functional>
#include <memory>
#include <string>

namespace rtabmap { class Rtabmap; }

class OnlineNavigationMap {
public:
    using Publish = std::function<void(cv::Mat, float, float, float, double)>;
    OnlineNavigationMap(const std::string & configPath, const std::string & outputDir,
                        const rtabmap::ParametersMap & parameters, Publish publish);
    ~OnlineNavigationMap();

    // Owner-thread API. Call noteUpdate() after every Rtabmap::process() return true
    // so topology/optimization events are latched even while a worker revision is in flight.
    void noteUpdate(const rtabmap::Rtabmap & slam);
    bool ready();
    void submit(rtabmap::Rtabmap & slam, double stamp, bool final = false);
    void finish(rtabmap::Rtabmap & slam);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
