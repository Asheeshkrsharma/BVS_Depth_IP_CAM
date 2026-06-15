#pragma once
#include <k4a/k4a.h>
#include <k4arecord/record.h>
#include <vector>
#include <string>
#include <Eigen/Dense>
#include <open3d/geometry/PointCloud.h>
typedef struct DeviceConfigInfo_t {
	std::string deviceSN = "";
	std::string ip = "";
	std::string name = "";
	k4a_device_configuration_t syncConfig;
} DeviceConfigInfo;

typedef std::shared_ptr<std::remove_pointer<k4a_image_t>::type> K4aImagePtr;
typedef std::shared_ptr<std::remove_pointer<k4a_record_t>::type> K4aRecordPtr;
struct CaptureData {
	K4aImagePtr color_image = nullptr;
	K4aImagePtr depth_image = nullptr;
	std::shared_ptr<open3d::geometry::PointCloud> pcd = nullptr;
	Eigen::Matrix4d extrinsic;
	uint64_t color_timestamp = 0;
	uint64_t depth_timestamp = 0;
	uint64_t color_timestamp_adj = 0;
	k4a_imu_sample_t imu;
	std::string deviceSN = "";
};