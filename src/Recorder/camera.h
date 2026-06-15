#pragma once
#pragma comment(lib, "Open3D.lib")

#include <k4a/k4a.h>
#include <iostream>
#include <string>
#include "types.h"
#include <vector>
#include <mutex>
#include <barrier>
#include <windows.h>
#include "cJSON.h"
#include "linmath.h"
#include "ConfigParser.h"

#include <open3d/geometry/RGBDImage.h>
#include <open3d/camera/PinholeCameraIntrinsic.h>
#include <open3d/geometry/PointCloud.h>
#include <open3d/geometry/Image.h>

struct K4aImageDeleter {
	void operator()(k4a_image_t image) const {
		if (image != nullptr) {
			k4a_image_release(image);
		}
	}
};

// Helper function to create a shared_ptr for k4a_image_t
K4aImagePtr make_k4a_image_ptr(k4a_image_t image) {
	return K4aImagePtr(image, K4aImageDeleter());
}

std::shared_ptr<open3d::geometry::Image> CreateOpen3DImageFromK4AImage(k4a_image_t k4a_image, bool is_depth) {
	// Get image dimensions and buffer
	int width = k4a_image_get_width_pixels(k4a_image);
	int height = k4a_image_get_height_pixels(k4a_image);
	uint8_t* buffer = k4a_image_get_buffer(k4a_image);

	// Create an Open3D image
	auto image = std::make_shared<open3d::geometry::Image>();

	if (is_depth) {
		// Depth image: 1 channel, 2 bytes per channel (uint16_t)
		image->Prepare(width, height, 1, sizeof(uint16_t));
		std::memcpy(image->data_.data(), buffer, k4a_image_get_size(k4a_image));
	}
	else {
		// Color image: 3 channels, 1 byte per channel (uint8_t)
		image->Prepare(width, height, 3, sizeof(uint8_t));

		// The image is in K4A_IMAGE_FORMAT_COLOR_BGRA32 format, convert to RGB directly
		for (int i = 0; i < height; ++i) {
			for (int j = 0; j < width; ++j) {
				int idx = i * width * 4 + j * 4;
				int out_idx = i * width * 3 + j * 3;
				image->data_[out_idx] = buffer[idx + 2]; // R
				image->data_[out_idx + 1] = buffer[idx + 1]; // G
				image->data_[out_idx + 2] = buffer[idx]; // B
			}
		}
	}

	return image;
}

class Camera {
private:
	bool is_running;
	char* serial;
	bool is_master;
	std::mutex mutex;
	std::thread captureThread;
	k4a_image_t xy_table = NULL;
	k4a_calibration_t calibration;
	k4a_transformation_t d2cTransformation;
	k4a_imu_sample_t readIMUSample() {
		k4a_imu_sample_t sample;
		k4a_wait_result_t result = k4a_device_get_imu_sample(device, &sample, 0);
		return sample;
	}

	linmath::mat4x4 extrinsicTransform;
	void streamLoop() {
		while (shouldRun) {
			k4a_capture_t capture = nullptr;
			if (k4a_device_get_capture(device, &capture, K4A_WAIT_INFINITE) == K4A_WAIT_RESULT_SUCCEEDED) {
				std::lock_guard<std::mutex> lock(mutex);
				k4a_image_t colorImg = k4a_capture_get_color_image(capture);
				k4a_image_t depthImg = k4a_capture_get_depth_image(capture);

				if (colorImg && depthImg) {
					data.color_image = make_k4a_image_ptr(colorImg);
					data.depth_image = make_k4a_image_ptr(depthImg);
					if (generatePCD) {
						// Depth to color
						k4a_image_t transformed_depth_image = NULL;
						k4a_result_t result1 = k4a_image_create(
							K4A_IMAGE_FORMAT_DEPTH16,
							k4a_image_get_width_pixels(colorImg),
							k4a_image_get_height_pixels(colorImg),
							k4a_image_get_width_pixels(colorImg) * sizeof(uint16_t),
							&transformed_depth_image
						);
						k4a_result_t result2 = k4a_transformation_depth_image_to_color_camera(
							d2cTransformation, depthImg, transformed_depth_image);

						if (result1 == K4A_RESULT_SUCCEEDED && result2 == K4A_RESULT_SUCCEEDED){
							// Open3d
							auto depthO3d = CreateOpen3DImageFromK4AImage(transformed_depth_image, true);
							auto colorO3d = CreateOpen3DImageFromK4AImage(colorImg, false);
							auto rgbd_image = open3d::geometry::RGBDImage::CreateFromColorAndDepth(
								*colorO3d, *depthO3d, 1000.0, 10.0, false);
							
							auto params = calibration.color_camera_calibration.intrinsics.parameters.param;
							auto intrinsic = open3d::camera::PinholeCameraIntrinsic(
								k4a_image_get_width_pixels(colorImg), k4a_image_get_height_pixels(colorImg),
								params.fx, params.fy, params.cx, params.cy
							);
							data.pcd = open3d::geometry::PointCloud::CreateFromRGBDImage(
								*rgbd_image, intrinsic, Eigen::Matrix4d::Identity(), true
							);
							data.pcd->Transform(data.extrinsic);
							data.pcd->Transform(upsideDown);
							// Open3d
						}
						else {
							std::cerr << "Failed to compute transformed depth image" << std::endl;
							data.pcd = NULL;
							data.pcd = NULL;
						}
						k4a_image_release(transformed_depth_image);
					}
					else {
						data.pcd = nullptr;
						data.pcd = nullptr;
					}
					data.color_timestamp = k4a_image_get_device_timestamp_usec(colorImg);
					data.color_timestamp_adj = data.color_timestamp - deviceConfig->syncConfig.subordinate_delay_off_master_usec;
					data.depth_timestamp = k4a_image_get_device_timestamp_usec(depthImg);
					data.deviceSN = deviceConfig->deviceSN;
					//data.imu = readIMUSample();
				}
				// Signal the semaphore once the data is ready
				if (!ReleaseSemaphore(semaphore, 1, NULL)) {
					continue;
				}
				k4a_capture_release(capture);

			}
			else {
				std::cerr << "Failed to capture data\n";
			}
		}
	}
public:
	std::shared_ptr <DeviceConfigInfo> deviceConfig;
	CaptureData data = { nullptr, nullptr, 0 };
	static HANDLE semaphore; // Handle for the semaphore
	k4a_device_t device;
	bool isCallibrationSequence;
	bool generatePCD;
	k4a_device_configuration_t config;
	Eigen::Matrix4d upsideDown;
	std::atomic<bool> shouldRun;

	Camera(uint32_t device_id, std::vector<std::shared_ptr<DeviceConfigInfo>> deviceConfigList, bool isCallibrationCapture, bool generatePointCloud, std::string extrinsicsPath) : device(nullptr), is_running(false), is_master(false), isCallibrationSequence(false), generatePCD(false){
		if (K4A_FAILED(k4a_device_open(device_id, &device))) {
			std::cerr << "Failed to open k4a device!\n";
			throw std::runtime_error("Failed to open device");
		}

		// Get the size of the serial number
		size_t serial_size = 0;
		k4a_device_get_serialnum(device, NULL, &serial_size);
		serial = new char[serial_size]();
		k4a_device_get_serialnum(device, serial, &serial_size);

		// Compare the serial numbers and get the config
		config = K4A_DEVICE_CONFIG_INIT_DISABLE_ALL;
		for (auto& dev : deviceConfigList) {
			if (dev->deviceSN == std::string(serial)) {
				deviceConfig = dev;
			}
		}

		// Load the config if found
		if (deviceConfig->deviceSN != "") {
			// Check to see if the camera is a master or subordinate
			is_master = deviceConfig->syncConfig.wired_sync_mode == K4A_WIRED_SYNC_MODE_MASTER;
			std::cout << "===========================================\n"
				<< "Starting: " << deviceConfig->name << "@" << deviceConfig->ip << ":" << deviceConfig->deviceSN << ":\n"
				<< "color_format: " << deviceConfig->syncConfig.color_format << "\n"
				<< "color_resolution: " << deviceConfig->syncConfig.color_resolution << "\n"
				<< "camera_fps: " << deviceConfig->syncConfig.camera_fps << "\n"
				<< "synchronized_images_only: " << deviceConfig->syncConfig.synchronized_images_only << "\n"
				<< "wired_sync_mode: " << deviceConfig->syncConfig.wired_sync_mode << "\n"
				<< "depth_delay_off_color_usec: " << deviceConfig->syncConfig.depth_delay_off_color_usec << "\n"
				<< "subordinate_delay_off_master_usec: " << deviceConfig->syncConfig.subordinate_delay_off_master_usec << "\n"
				<< "disable_streaming_indicator: " << deviceConfig->syncConfig.disable_streaming_indicator << "\n"
				<< "depth_mode: " << deviceConfig->syncConfig.depth_mode
				<< "\n" << serial << " is " << (is_master ? "Master\n" : "Subordinate or Standalone\n");
			// Start the camera
			if (K4A_FAILED(k4a_device_start_cameras(device, &deviceConfig->syncConfig))) {
				std::cerr << "Failed to start cameras!\n";
				k4a_device_close(device);
				throw std::runtime_error("Failed to start camera");
			}
			//if (K4A_FAILED(k4a_device_start_imu(device))) {
			//	std::cerr << "Failed to start camera IMU!\n";
			//	k4a_device_close(device);
			//	throw std::runtime_error("Failed to start camera IMU");
			//}

			// PCD stream setup
			if (K4A_RESULT_SUCCEEDED !=
				k4a_device_get_calibration(device, deviceConfig->syncConfig.depth_mode, deviceConfig->syncConfig.color_resolution, &calibration))
			{
				printf("Failed to get calibration\n");
			}
			d2cTransformation = k4a_transformation_create(&calibration);
			generatePCD = generatePointCloud;
			// PCD stream setup

			// Extrinsics
			get_transformation_matrix(extrinsicsPath, deviceConfig->deviceSN.c_str(), extrinsicTransform);
			for (int i = 0; i < 4; i++)
				for (int j = 0; j < 4; j++)
					data.extrinsic(i, j) = extrinsicTransform[i][j];
			// Extrinsics
			upsideDown << 1, 0, 0, 0, 0, -1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1;
			std::cout << "==================DONE=====================\n" << std::endl;
			is_running = true;
			isCallibrationSequence = isCallibrationCapture;
		}
		else {
			std::cerr << "No compatible configuration found for device: " << serial << std::endl;
		}
	}
	static void setSemaphore(HANDLE sem) {
		semaphore = sem;
	}
	CaptureData getLatestCapture() {
		std::lock_guard<std::mutex> lock(mutex);
		return data;
	}

	void startCapture() {
		std::cout << deviceConfig->deviceSN << " started capturing." << std::endl;
		shouldRun = true;
		captureThread = std::thread(&Camera::streamLoop, this);
	}

	cJSON* cameraCalibration(k4a_calibration_camera_t calib) {
		cJSON* intrinsic;
		auto param = calib.intrinsics.parameters.param;
		intrinsic = cJSON_CreateObject();
		cJSON_AddItemToObject(intrinsic, "fx",
			cJSON_CreateString(std::to_string(param.fx).c_str()));
		cJSON_AddItemToObject(intrinsic, "fy",
			cJSON_CreateString(std::to_string(param.fy).c_str()));
		cJSON_AddItemToObject(intrinsic, "cx",
			cJSON_CreateString(std::to_string(param.cx).c_str()));
		cJSON_AddItemToObject(intrinsic, "cy",
			cJSON_CreateString(std::to_string(param.cy).c_str()));
		cJSON_AddItemToObject(intrinsic, "width",
			cJSON_CreateString(std::to_string(calib.resolution_width).c_str()));
		cJSON_AddItemToObject(intrinsic, "height",
			cJSON_CreateString(std::to_string(calib.resolution_height).c_str()));
		cJSON_AddItemToObject(intrinsic, "k1",
			cJSON_CreateString(std::to_string(param.k1).c_str()));
		cJSON_AddItemToObject(intrinsic, "k2",
			cJSON_CreateString(std::to_string(param.k2).c_str()));
		cJSON_AddItemToObject(intrinsic, "k3",
			cJSON_CreateString(std::to_string(param.k3).c_str()));
		cJSON_AddItemToObject(intrinsic, "k4",
			cJSON_CreateString(std::to_string(param.k4).c_str()));
		cJSON_AddItemToObject(intrinsic, "k5",
			cJSON_CreateString(std::to_string(param.k5).c_str()));
		cJSON_AddItemToObject(intrinsic, "k6",
			cJSON_CreateString(std::to_string(param.k6).c_str()));
		cJSON_AddItemToObject(intrinsic, "p1",
			cJSON_CreateString(std::to_string(param.p1).c_str()));
		cJSON_AddItemToObject(intrinsic, "p2",
			cJSON_CreateString(std::to_string(param.p2).c_str()));
		cJSON_AddItemToObject(intrinsic, "codx",
			cJSON_CreateString(std::to_string(param.codx).c_str()));
		cJSON_AddItemToObject(intrinsic, "cody",
			cJSON_CreateString(std::to_string(param.cody).c_str()));
		cJSON_AddItemToObject(intrinsic, "metric_radius",
			cJSON_CreateString(std::to_string(param.metric_radius).c_str()));
		return intrinsic;
	}

	cJSON* callibrationJson() {
		k4a_calibration_t calib;
		k4a_device_get_calibration(device, deviceConfig->syncConfig.depth_mode, deviceConfig->syncConfig.color_resolution, &calib);
		cJSON* intrinsic;
		intrinsic = cJSON_CreateObject();
		cJSON_AddItemToObject(intrinsic, "color", cameraCalibration(calib.color_camera_calibration));
		cJSON_AddItemToObject(intrinsic, "depth", cameraCalibration(calib.depth_camera_calibration));
		return intrinsic;
	}
	~Camera() {
		shouldRun = false;
		if (captureThread.joinable()) {
			captureThread.join();
		}
		std::cout << "Closing: " << serial << std::endl;
		if (device) {
			k4a_device_stop_imu(device);
			k4a_device_stop_cameras(device);
			k4a_device_close(device);
			device = nullptr;
		}
		delete[] serial;
	}
	void close() {
		shouldRun = false;
		if (captureThread.joinable()) {
			captureThread.join();
		}
		std::cout << "Closing: " << serial << std::endl;
		if (device) {
			k4a_device_stop_imu(device);
			k4a_device_stop_cameras(device);
			k4a_device_close(device);
			device = nullptr;
		}
		delete[] serial;
	}
};