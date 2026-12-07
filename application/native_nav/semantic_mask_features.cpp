#include "semantic_mask_features.hpp"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <thread>

#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>

#include <opencv2/imgproc.hpp>

namespace {

using Clock = std::chrono::steady_clock;

cv::Mat buildDepthValidMask(const cv::Mat & depth)
{
	if(depth.empty())
	{
		return cv::Mat();
	}
	cv::Mat valid(depth.size(), CV_8UC1, cv::Scalar(0));
	if(depth.type() == CV_16UC1)
	{
		for(int r = 0; r < depth.rows; ++r)
		{
			const uint16_t * src = depth.ptr<uint16_t>(r);
			uint8_t * dst = valid.ptr<uint8_t>(r);
			for(int c = 0; c < depth.cols; ++c)
			{
				if(src[c] > 0)
				{
					dst[c] = 255;
				}
			}
		}
	}
	else if(depth.type() == CV_32FC1)
	{
		for(int r = 0; r < depth.rows; ++r)
		{
			const float * src = depth.ptr<float>(r);
			uint8_t * dst = valid.ptr<uint8_t>(r);
			for(int c = 0; c < depth.cols; ++c)
			{
				if(std::isfinite(src[c]) && src[c] > 0.0f)
				{
					dst[c] = 255;
				}
			}
		}
	}
	return valid;
}

} // namespace

SemanticMaskFeatures::SemanticMaskFeatures(
	std::string socketPath,
	const rtabmap::ParametersMap & params,
	double startupTimeoutSec)
	: socketPath_(std::move(socketPath)),
	  startupTimeoutSec_(startupTimeoutSec)
{
	if(socketPath_.empty())
	{
		throw std::invalid_argument("SemanticMaskFeatures requires a non-empty socketPath");
	}
	if(socketPath_.size() >= sizeof(sockaddr_un::sun_path))
	{
		throw std::invalid_argument("SemanticMaskFeatures socket path exceeds sun_path limit: " + socketPath_);
	}

	rtabmap::ParametersMap f2dParams = params;
	auto itMax = f2dParams.find(rtabmap::Parameters::kKpMaxFeatures());
	if(itMax != f2dParams.end())
	{
		f2dParams[rtabmap::Parameters::kVisMaxFeatures()] = itMax->second;
	}
	feature2d_.reset(rtabmap::Feature2D::create(f2dParams));
	if(!feature2d_)
	{
		throw std::runtime_error("SemanticMaskFeatures failed to create rtabmap::Feature2D");
	}

	depthAsMask_ = rtabmap::Parameters::defaultMemDepthAsMask();
	rtabmap::Parameters::parse(params, rtabmap::Parameters::kMemDepthAsMask(), depthAsMask_);
}

SemanticMaskFeatures::~SemanticMaskFeatures()
{
	closeSocket();
}

void SemanticMaskFeatures::closeSocket()
{
	if(fd_ >= 0)
	{
		::close(fd_);
		fd_ = -1;
	}
}

bool SemanticMaskFeatures::ensureConnected(const std::function<bool()> & shouldContinue)
{
	if(fd_ >= 0)
	{
		return true;
	}
	if(hasConnectedOnce_)
	{
		throw std::runtime_error("SemanticMaskFeatures lost connection to " + socketPath_);
	}

	sockaddr_un addr;
	std::memset(&addr, 0, sizeof(addr));
	addr.sun_family = AF_UNIX;
	std::strncpy(addr.sun_path, socketPath_.c_str(), sizeof(addr.sun_path) - 1);

	const auto deadline = Clock::now() + std::chrono::duration<double>(startupTimeoutSec_);
	int lastErr = 0;
	while(true)
	{
		if(shouldContinue && !shouldContinue())
		{
			return false;
		}
		int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
		if(fd < 0)
		{
			throw std::runtime_error(std::string("SemanticMaskFeatures socket() failed: ") + std::strerror(errno));
		}
		if(::connect(fd, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) == 0)
		{
			timeval tv;
			tv.tv_sec = 10;
			tv.tv_usec = 0;
			::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
			::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
			fd_ = fd;
			hasConnectedOnce_ = true;
			return true;
		}
		lastErr = errno;
		::close(fd);

		if(Clock::now() >= deadline)
		{
			throw std::runtime_error(
				"SemanticMaskFeatures timed out waiting for " + socketPath_ +
				" (" + std::strerror(lastErr) + ")");
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
	}
}

void SemanticMaskFeatures::sendAll(const void * buf, size_t len)
{
	const uint8_t * ptr = static_cast<const uint8_t *>(buf);
	size_t sent = 0;
	while(sent < len)
	{
		const ssize_t n = ::send(fd_, ptr + sent, len - sent, MSG_NOSIGNAL);
		if(n < 0)
		{
			if(errno == EINTR)
			{
				continue;
			}
			const int err = errno;
			closeSocket();
			throw std::runtime_error(std::string("SemanticMaskFeatures send() failed: ") + std::strerror(err));
		}
		if(n == 0)
		{
			closeSocket();
			throw std::runtime_error("SemanticMaskFeatures peer closed connection during send()");
		}
		sent += static_cast<size_t>(n);
	}
}

void SemanticMaskFeatures::recvAll(void * buf, size_t len)
{
	uint8_t * ptr = static_cast<uint8_t *>(buf);
	size_t got = 0;
	while(got < len)
	{
		const ssize_t n = ::recv(fd_, ptr + got, len - got, 0);
		if(n < 0)
		{
			if(errno == EINTR)
			{
				continue;
			}
			const int err = errno;
			closeSocket();
			throw std::runtime_error(std::string("SemanticMaskFeatures recv() failed: ") + std::strerror(err));
		}
		if(n == 0)
		{
			closeSocket();
			throw std::runtime_error("SemanticMaskFeatures peer closed connection during recv()");
		}
		got += static_cast<size_t>(n);
	}
}

cv::Mat SemanticMaskFeatures::requestMask(const cv::Mat & imageRaw)
{
	if(imageRaw.depth() != CV_8U || (imageRaw.channels() != 1 && imageRaw.channels() != 3 && imageRaw.channels() != 4))
	{
		throw std::runtime_error("SemanticMaskFeatures unsupported image type=" + std::to_string(imageRaw.type()));
	}
	cv::Mat contiguous = imageRaw.isContinuous() ? imageRaw : imageRaw.clone();
	const uint32_t reqHdr[3] = {
		static_cast<uint32_t>(contiguous.cols),
		static_cast<uint32_t>(contiguous.rows),
		static_cast<uint32_t>(contiguous.channels())
	};
	sendAll(reqHdr, sizeof(reqHdr));
	sendAll(contiguous.data, contiguous.total() * contiguous.elemSize());

	uint32_t respHdr[2] = {0, 0};
	recvAll(respHdr, sizeof(respHdr));
	if(static_cast<int>(respHdr[0]) != contiguous.cols || static_cast<int>(respHdr[1]) != contiguous.rows)
	{
		closeSocket();
		throw std::runtime_error("SemanticMaskFeatures mask dimension mismatch from service");
	}
	cv::Mat mask(contiguous.rows, contiguous.cols, CV_8UC1);
	recvAll(mask.data, mask.total());
	return mask;
}

SemanticMaskFeatures::Stats SemanticMaskFeatures::apply(
	rtabmap::SensorData & data,
	const std::function<bool()> & shouldContinue)
{
	Stats out;
	if(!ensureConnected(shouldContinue))
	{
		out.applied = false;
		return out;
	}

	const auto t0 = Clock::now();
	cv::Mat mask;
	try
	{
		mask = requestMask(data.imageRaw());
	}
	catch(const std::runtime_error &)
	{
		// Guard against a few-ms SIGINT delivery skew between launch children during shutdown.
		if(shouldContinue)
		{
			if(!shouldContinue())
			{
				out.applied = false;
				return out;
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(50));
			if(!shouldContinue())
			{
				out.applied = false;
				return out;
			}
		}
		throw;
	}
	const auto t1 = Clock::now();

	if(depthAsMask_)
	{
		cv::Mat depthMask = buildDepthValidMask(data.depthRaw());
		if(!depthMask.empty())
		{
			if(depthMask.size() != mask.size())
			{
				cv::resize(depthMask, depthMask, mask.size(), 0, 0, cv::INTER_NEAREST);
			}
			cv::bitwise_and(mask, depthMask, mask);
		}
	}

	int nKpts = 0;
	if(cv::countNonZero(mask) < 20)
	{
		data.setFeatures({}, {}, cv::Mat());
		++zeroMaskFrames_;
	}
	else
	{
		cv::Mat gray;
		if(data.imageRaw().channels() == 3)
		{
			cv::cvtColor(data.imageRaw(), gray, cv::COLOR_BGR2GRAY);
		}
		else if(data.imageRaw().channels() == 4)
		{
			cv::cvtColor(data.imageRaw(), gray, cv::COLOR_BGRA2GRAY);
		}
		else
		{
			gray = data.imageRaw();
		}

		auto kpts = feature2d_->generateKeypoints(gray, mask);
		if(kpts.empty())
		{
			data.setFeatures({}, {}, cv::Mat());
			++zeroMaskFrames_;
		}
		else
		{
			// Extract descriptors BEFORE 3D projection, retaining NaN 3D points identically
			// to native Memory::createSignature so BoW quantization matches native behavior.
			cv::Mat desc = feature2d_->generateDescriptors(gray, kpts);
			if(kpts.empty() || desc.empty())
			{
				data.setFeatures({}, {}, cv::Mat());
				++zeroMaskFrames_;
			}
			else
			{
				auto kpts3d = feature2d_->generateKeypoints3D(data, kpts);
				nKpts = static_cast<int>(kpts.size());
				data.setFeatures(kpts, kpts3d, desc);
			}
		}
	}
	const auto t2 = Clock::now();

	const double ipcMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
	const double extMs = std::chrono::duration<double, std::milli>(t2 - t1).count();
	++frames_;
	sumIpcMs_ += ipcMs;
	if(ipcMs > maxIpcMs_)
	{
		maxIpcMs_ = ipcMs;
	}
	sumExtMs_ += extMs;
	sumKpts_ += static_cast<uint64_t>(nKpts);

	out.applied = true;
	out.frames = frames_;
	out.zeroMaskFrames = zeroMaskFrames_;
	out.lastIpcMs = ipcMs;
	out.lastExtMs = extMs;
	out.meanIpcMs = sumIpcMs_ / static_cast<double>(frames_);
	out.maxIpcMs = maxIpcMs_;
	out.meanExtMs = sumExtMs_ / static_cast<double>(frames_);
	out.meanKpts = static_cast<double>(sumKpts_) / static_cast<double>(frames_);
	out.lastKpts = nKpts;
	return out;
}
