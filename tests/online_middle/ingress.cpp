// RTAB 0.23.13 / aarch64 experiment only. Observe its existing RGB-D/scan
// callback and single work slot without introducing another DDS subscriber.
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <dlfcn.h>

#define TF_UPDATE "_ZN12rtabmap_slam11CoreWrapper12odomTFUpdateERKNSt7__cxx1112basic_stringIcSt11char_traitsIcESaIcEEERKN6rclcpp4TimeE"
#define TIME_NS "_ZNK6rclcpp4Time11nanosecondsEv"
#define SLOT "_ZN12rtabmap_slam11CoreWrapper29commonMultiCameraCallbackImplERKNSt7__cxx1112basic_stringIcSt11char_traitsIcESaIcEEERKSt10shared_ptrIKN12rtabmap_msgs3msg9UserData_ISaIvEEEERKSt6vectorIS9_IKN9cv_bridge7CvImageEESaISN_EESR_RKSJ_IN11sensor_msgs3msg11CameraInfo_ISD_EESaISV_EESZ_RKNST_10LaserScan_ISD_EERKNST_12PointCloud2_ISD_EERKS9_IKNSB_9OdomInfo_ISD_EEERKSJ_INSB_17GlobalDescriptor_ISD_EESaIS1F_EERKSJ_ISJ_INSB_9KeyPoint_ISD_EESaIS1L_EESaIS1N_EERKSJ_ISJ_INSB_8Point3f_ISD_EESaIS1T_EESaIS1V_EERKSJ_IN2cv3MatESaIS21_EE"

using Ref = const void *;
thread_local int64_t input_stamp_ns;

static long long mono_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

extern "C" bool observe_tf(void *, Ref, Ref) asm(TF_UPDATE);
extern "C" bool observe_tf(void *self, Ref frame, Ref stamp) {
    static auto native = reinterpret_cast<bool (*)(void *, Ref, Ref)>(dlsym(RTLD_NEXT, TF_UPDATE));
    static auto stamp_ns = reinterpret_cast<int64_t (*)(Ref)>(dlsym(RTLD_NEXT, TIME_NS));
    input_stamp_ns = stamp_ns(stamp);
    const auto entry = mono_ns();
    const bool ok = native(self, frame, stamp);
    std::fprintf(stderr, "ONLINE_MIDDLE_INGRESS {\"stamp_ns\":%lld,\"entry_ns\":%lld,\"return_ns\":%lld,\"tf\":%d}\n",
                 static_cast<long long>(input_stamp_ns), entry, mono_ns(), ok);
    return ok;
}

extern "C" void observe_slot(void *, Ref, Ref, Ref, Ref, Ref, Ref, Ref, Ref, Ref, Ref, Ref, Ref, Ref) asm(SLOT);
extern "C" void observe_slot(void *self, Ref odom_frame, Ref user, Ref rgb, Ref depth,
                             Ref cam, Ref depth_cam, Ref scan, Ref cloud, Ref odom,
                             Ref descriptors, Ref keys, Ref points, Ref local_descriptors) {
    using Native = void (*)(void *, Ref, Ref, Ref, Ref, Ref, Ref, Ref, Ref, Ref, Ref, Ref, Ref, Ref);
    static auto native = reinterpret_cast<Native>(dlsym(RTLD_NEXT, SLOT));
    const auto entry = mono_ns();
    native(self, odom_frame, user, rgb, depth, cam, depth_cam, scan, cloud, odom,
           descriptors, keys, points, local_descriptors);
    std::fprintf(stderr, "ONLINE_MIDDLE_SLOT {\"stamp_ns\":%lld,\"entry_ns\":%lld,\"return_ns\":%lld}\n",
                 static_cast<long long>(input_stamp_ns), entry, mono_ns());
}
