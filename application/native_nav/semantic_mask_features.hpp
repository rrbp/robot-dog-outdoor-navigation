#ifndef OUTDOOR_NAVIGATION_SEMANTIC_MASK_FEATURES_HPP_
#define OUTDOOR_NAVIGATION_SEMANTIC_MASK_FEATURES_HPP_

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include <rtabmap/core/Features2d.h>
#include <rtabmap/core/Parameters.h>
#include <rtabmap/core/SensorData.h>

class SemanticMaskFeatures
{
public:
	struct Stats
	{
		bool applied = false;
		uint64_t frames = 0;
		uint64_t zeroMaskFrames = 0;
		double lastIpcMs = 0.0;
		double lastExtMs = 0.0;
		double meanIpcMs = 0.0;
		double maxIpcMs = 0.0;
		double meanExtMs = 0.0;
		double meanKpts = 0.0;
		int lastKpts = 0;
	};

	SemanticMaskFeatures(
		std::string socketPath,
		const rtabmap::ParametersMap & params,
		double startupTimeoutSec = 30.0);
	~SemanticMaskFeatures();

	SemanticMaskFeatures(const SemanticMaskFeatures &) = delete;
	SemanticMaskFeatures & operator=(const SemanticMaskFeatures &) = delete;

	// Runs Scheme-A SegFormer mask IPC + Feature2D extraction on a 1 Hz keyframe,
	// attaching pre-extracted keypoints/3D points/descriptors to data while keeping
	// data.imageRaw() and data.depthRaw() completely untouched.
	// Returns Stats with applied=false ONLY if shouldContinue() returns false during
	// initial startup connection wait; throws std::runtime_error on any IPC failure.
	Stats apply(rtabmap::SensorData & data, const std::function<bool()> & shouldContinue);

private:
	bool ensureConnected(const std::function<bool()> & shouldContinue);
	void closeSocket();
	void sendAll(const void * buf, size_t len);
	void recvAll(void * buf, size_t len);
	cv::Mat requestMask(const cv::Mat & imageRaw);

	std::string socketPath_;
	double startupTimeoutSec_;
	bool depthAsMask_ = true;
	int fd_ = -1;
	bool hasConnectedOnce_ = false;
	std::unique_ptr<rtabmap::Feature2D> feature2d_;

	uint64_t frames_ = 0;
	uint64_t zeroMaskFrames_ = 0;
	double sumIpcMs_ = 0.0;
	double maxIpcMs_ = 0.0;
	double sumExtMs_ = 0.0;
	uint64_t sumKpts_ = 0;
};

#endif /* OUTDOOR_NAVIGATION_SEMANTIC_MASK_FEATURES_HPP_ */
