#pragma once
// Copyright (c) Microsoft Corporation. All rights reserved.
// Licensed under the MIT License.

#include <k4a/k4a.h>
#include <k4arecord/playback.h>
//#include "transformation_helpers.h"
#include <k4abt.h>
#include "opencv2/core.hpp"
#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"
#include "opencv2/calib3d/calib3d.hpp"
#include "opencv2/highgui.hpp"

#include "assert.h"
#include <boost/filesystem.hpp>
#include "undistort_depth.h"
#if defined(_WIN32)
#include <windows.h>
#endif

#include <atomic>
#include <ctime>
#include <chrono>
#include <csignal>
#include <math.h>

#include <algorithm>
#include <thread>
#include <functional>
#include <vector>
#include <stdio.h>
#include <nlohmann/json.hpp>

#include <iostream>
#include <fstream>
#include <string>

#include "Utilities.h"
#include "BodyTrackingHelpers.h"
#include "zdepth.hpp"

#define VERIFY(result, error)                                                                            \
    if(result != K4A_RESULT_SUCCEEDED)                                                                   \
    {                                                                                                    \
        printf("%s \n - (File: %s, Function: %s, Line: %d)\n", error, __FILE__, __FUNCTION__, __LINE__); \
        exit(1);                                                                                         \
    }

using namespace std::chrono;

static steady_clock::time_point exiting_timestamp;

#define MAX_NUMBER_OF_CAPTURES 259200
#define CAPTURES_IN_BATCH 16
#define INTERPOLATION_TYPE_DEFAULT INTERPOLATION_NEARESTNEIGHBOR
#define INTERPOLATION_TYPE_DEFAULT INTERPOLATION_BILINEAR_DEPTH
#define INTERPOLATION_TYPE_DEFAULT INTERPOLATION_BILINEAR
zdepth::DepthCompressor decompressor;

k4a_image_t LUT = NULL;
[[noreturn]] static void
list_devices()
{
	uint32_t device_count = k4a_device_get_installed_count();
	if (device_count > 0) {
		for (uint8_t i = 0; i < device_count; i++) {
			std::cout << "Index:" << (int)i;
			k4a_device_t device;
			if (K4A_SUCCEEDED(k4a_device_open(i, &device))) {
				char serial_number_buffer[256];
				size_t serial_number_buffer_size = sizeof(serial_number_buffer);
				if (k4a_device_get_serialnum(device, serial_number_buffer,
					&serial_number_buffer_size) ==
					K4A_BUFFER_RESULT_SUCCEEDED) {
					std::cout << "\tSerial:" << serial_number_buffer;
				}
				else {
					std::cout << "\tSerial:ERROR";
				}

				k4a_hardware_version_t version_info;
				if (K4A_SUCCEEDED(k4a_device_get_version(device, &version_info))) {
					std::cout << "\tColor:" << version_info.rgb.major << "."
						<< version_info.rgb.minor << "."
						<< version_info.rgb.iteration;
					std::cout << "\tDepth:" << version_info.depth.major << "."
						<< version_info.depth.minor << "."
						<< version_info.depth.iteration;
				}
				k4a_device_close(device);
			}
			else {
				std::cout << i << "\tDevice Open Failed";
			}
			std::cout << std::endl;
		}
	}
	else {
		std::cout << "No devices connected." << std::endl;
	}
	exit(0);
}

// From https://stackoverflow.com/questions/36246300/parallel-loops-in-c
/// @param[in] nb_elements : size of your for loop
/// @param[in] functor(start, end) :
/// your function processing a sub chunk of the for loop.
/// "start" is the first index to process (included) until the index "end"
/// (excluded)
/// @code
///     for(int i = start; i < end; ++i)
///         computation(i);
/// @endcode
/// @param use_threads : enable / disable threads.
///
///
static void
parallel_for(unsigned nb_elements,
	std::function<void(int start, int end)> functor,
	bool use_threads = true)
{
	// -------
	unsigned nb_threads_hint = std::thread::hardware_concurrency();
	unsigned nb_threads = nb_threads_hint == 0 ? 8 : (nb_threads_hint);

	unsigned batch_size = nb_elements / nb_threads;
	unsigned batch_remainder = nb_elements % nb_threads;

	std::vector<std::thread> my_threads(nb_threads);

	if (use_threads) {
		// Multithread execution
		for (unsigned i = 0; i < nb_threads; ++i) {
			int start = i * batch_size;
			my_threads[i] = std::thread(functor, start, start + batch_size);
		}
	}
	else {
		// Single thread execution (for easy debugging)
		for (unsigned i = 0; i < nb_threads; ++i) {
			int start = i * batch_size;
			functor(start, start + batch_size);
		}
	}

	// Deform the elements left
	int start = nb_threads * batch_size;
	functor(start, start + batch_remainder);

	// Wait for the other thread to finish their task
	if (use_threads)
		std::for_each(my_threads.begin(), my_threads.end(),
			std::mem_fn(&std::thread::join));
}

template<typename T>
inline void ConvertToGrayScaleImage(const T* imgDat, const int size, const int vmin, const int vmax, uint8_t* img)
{
	for (int i = 0; i < size; i++)
	{
		T v = imgDat[i];
		float colorValue = 0.0f;
		if (v <= vmin)
		{
			colorValue = 0.0f;
		}
		else if (v >= vmax)
		{
			colorValue = 1.0f;
		}
		else
		{
			colorValue = (float)(v - vmin) / (float)(vmax - vmin);
		}
		img[i] = (uint8_t)(colorValue * 255);
	}
}

bool
extract(k4a_capture_t capture, k4a_playback_data_block_t depthBlock, const char* output_path,
	k4a_transformation_t transformation,
	k4a_image_t transformed_depth_image, int color_image_width_pixels,
	int color_image_height_pixels, int depth_image_width_pixels,
	int depth_image_height_pixels, cv::Mat distortion, cv::Matx33d matrix,
	std::vector<int> compression_params, bool undist_project,
	int undistortionType, const k4a_calibration_t* callibration)
{
	k4a_image_t depth_image = NULL;
	k4a_image_t color_image = NULL;
	k4a_image_t undistorted = NULL;

	uint64_t color_timestamp;
	uint64_t depth_timestamp;

	uint8_t* buffer;
	size_t size;

	cv::Mat img_array;
	cv::Mat img_array_undistorted;

	// Fetch color and depth frames
	color_image = k4a_capture_get_color_image(capture);
	auto depthCompressedBuffer = k4a_playback_data_block_get_buffer(depthBlock);
	auto depthComressedBufferSize = k4a_playback_data_block_get_buffer_size(depthBlock);
	if (depthCompressedBuffer != NULL) {
		std::vector<uint8_t> compressedImage(depthCompressedBuffer, depthCompressedBuffer + depthComressedBufferSize);
		std::vector<uint16_t> decompressed;
		zdepth::DepthResult result = decompressor.Decompress(
			compressedImage, depth_image_width_pixels, depth_image_height_pixels, decompressed);

		if (result != zdepth::DepthResult::Success) {
			return false;
		}
		else {
			// To buffers
			uint8_t* depth_buffer = (uint8_t*)decompressed.data();
			depth_timestamp = k4a_playback_data_block_get_device_timestamp_usec(depthBlock);
			color_timestamp = k4a_image_get_device_timestamp_usec(color_image);
			std::string color_filename = std::to_string(color_timestamp) + ".jpg";
			std::string depth_filename = std::to_string(depth_timestamp) + ".png";
			color_filename = std::string(output_path) + "/color/" + color_filename;
			depth_filename = std::string(output_path) + "/depth/" + depth_filename;
			// To opencv
			auto depth_array = cv::Mat(depth_image_height_pixels, depth_image_width_pixels,
				CV_16U, depth_buffer, cv::Mat::AUTO_STEP);
			k4a_result_t result1 = k4a_image_create(
				K4A_IMAGE_FORMAT_DEPTH16,
				depth_image_width_pixels,
				depth_image_height_pixels,
				depth_image_width_pixels * sizeof(uint16_t),
				&depth_image);

			k4a_result_t result2 = k4a_image_create(
				K4A_IMAGE_FORMAT_DEPTH16,
				color_image_width_pixels,
				color_image_height_pixels,
				color_image_width_pixels * sizeof(uint16_t),
				&transformed_depth_image
			);

			if (result1 != K4A_RESULT_SUCCEEDED || result2 != K4A_RESULT_SUCCEEDED) {
				std::cerr << "Failed to create one or both images. Depth image result: " << result1 << ", Transformed depth image result: " << result2 << std::endl;
				return false;
			}
			else {
				// register the uncompresses depth image to the capture
				// the depth image might be used later on for body tracking.
				k4a_image_set_device_timestamp_usec(depth_image, depth_timestamp);
				k4a_capture_set_depth_image(capture, depth_image);
			}

			// Check if depth_array data exists
			if (!depth_array.empty()) {
				memcpy(k4a_image_get_buffer(depth_image), depth_array.data, depth_image_height_pixels * depth_image_width_pixels * sizeof(uint16_t));
			}
			else {
				std::cerr << "Depth data is empty." << std::endl;
				return false;
			}

			if (!undist_project) {
				cv::Mat colorMat = cv::Mat(
					k4a_image_get_height_pixels(color_image),
					k4a_image_get_width_pixels(color_image),
					CV_8UC4, k4a_image_get_buffer(color_image)
				);
				std::cout << "Expected image dimensions: " << depth_image_height_pixels << "x" << depth_image_width_pixels << std::endl;
				std::cout << "Depth image dimensions: " << k4a_image_get_height_pixels(depth_image) << "x" << k4a_image_get_width_pixels(depth_image) << std::endl;
				std::cout << "Transformed depth image dimensions: " << k4a_image_get_height_pixels(transformed_depth_image) << "x" << k4a_image_get_width_pixels(transformed_depth_image) << std::endl;
				std::cout << "Color image dimensions: " << k4a_image_get_height_pixels(color_image) << "x" << k4a_image_get_width_pixels(color_image) << std::endl;
				if (K4A_RESULT_SUCCEEDED !=
					k4a_transformation_depth_image_to_color_camera(
						transformation, depth_image, transformed_depth_image)) {
					std::cerr << "Failed to compute transformed depth image" << std::endl;
					return false;
				}
				depth_array = cv::Mat(color_image_height_pixels, color_image_width_pixels,
					CV_16U, k4a_image_get_buffer(transformed_depth_image), cv::Mat::AUTO_STEP);
				cv::imwrite(color_filename, colorMat);
				cv::imwrite(depth_filename, depth_array);
			}
			else {
				if (K4A_RESULT_SUCCEEDED !=
					k4a_transformation_depth_image_to_color_camera(
						transformation, depth_image, transformed_depth_image)) {
					std::cerr << "Failed to compute transformed depth image" << std::endl;
					return false;
				}
				// Write color map after undistortion
				try {
					buffer = k4a_image_get_buffer(color_image);
					size = k4a_image_get_size(color_image);
					/*img_array = cv::imdecode(cv::Mat(1, (int)size, CV_8UC1, buffer),
						cv::IMREAD_UNCHANGED);*/
					cv::Mat colorMat = cv::Mat(
						k4a_image_get_height_pixels(color_image),
						k4a_image_get_width_pixels(color_image),
						CV_8UC4, k4a_image_get_buffer(color_image)
					);
					cv::undistort(colorMat, img_array_undistorted, matrix, distortion);
					cv::imwrite(color_filename, img_array_undistorted, compression_params);
				}
				catch (...) {
					printf("Could not write color image");
					return false;
				}

				// Write depth map
				if (undistortionType == 3) {
					try {
						buffer = k4a_image_get_buffer(transformed_depth_image);
						size = k4a_image_get_size(transformed_depth_image);

						img_array = cv::Mat(color_image_height_pixels, color_image_width_pixels,
							CV_16UC1, buffer);
						cv::undistort(img_array, img_array_undistorted, matrix, distortion);
						cv::imwrite(depth_filename, img_array_undistorted);
					}
					catch (...) {
						return false;
					}
				}
				else if (undistortionType == 4) {
					try {
						buffer = k4a_image_get_buffer(transformed_depth_image);
						size = k4a_image_get_size(transformed_depth_image);

						img_array = cv::Mat(color_image_height_pixels, color_image_width_pixels,
							CV_16UC1, buffer);
						cv::Mat_<double> I = cv::Mat_<double>::eye(3, 3);
						auto new_camera_matrix = cv::getOptimalNewCameraMatrix(
							matrix,
							distortion,
							img_array.size(),
							1,
							img_array_undistorted.size());
						cv::Mat map1 = cv::Mat::zeros(img_array_undistorted.size(), CV_16SC2);
						cv::Mat map2 = cv::Mat::zeros(img_array_undistorted.size(), CV_16UC1);
						initUndistortRectifyMap(matrix, distortion, I, new_camera_matrix, img_array_undistorted.size(),
							map1.type(), map1, map2);
						remap(img_array, img_array_undistorted, map1, map2, cv::INTER_NEAREST, cv::BORDER_CONSTANT);
						cv::imwrite(depth_filename, img_array_undistorted);
					}
					catch (...) {
						return false;
					}
				}
				else if (undistortionType == 2 || undistortionType == 1 || undistortionType == 0) {
					interpolation_t interpolation_type = (interpolation_t)(undistortionType);
					// Generate a pinhole camera model for depth camera
					pinhole_t pinhole = create_pinhole_from_xy_range(callibration, K4A_CALIBRATION_TYPE_COLOR);
					//if (K4A_RESULT_SUCCEEDED != k4a_image_create(K4A_IMAGE_FORMAT_CUSTOM,
					//	pinhole.width,
					//	pinhole.height,
					//	pinhole.width * (int)sizeof(coordinate_t),
					//	&lut
					//)) {
					//	std::cout << "Failed to create pinhole" << std::endl;
					//}
					//create_undistortion_lut(callibration, K4A_CALIBRATION_TYPE_COLOR, &pinhole, lut, interpolation_type);
					if (K4A_RESULT_SUCCEEDED != k4a_image_create(K4A_IMAGE_FORMAT_DEPTH16,
						color_image_width_pixels,
						color_image_height_pixels,
						color_image_width_pixels * (int)sizeof(uint16_t),
						&undistorted
					)) {
						std::cout << "Failed to create undistorted image" << std::endl;
					}
					//img_array = cv::Mat(k4a_image_get_height_pixels(transformed_depth_image), k4a_image_get_width_pixels(transformed_depth_image),
					//	CV_16U, k4a_image_get_buffer(transformed_depth_image), cv::Mat::AUTO_STEP);
					//if (!cv::imwrite(depth_filename, img_array)) {
					//	//std::cout << "Didnt save: " << depth_filename << std::endl;
					//	return false;
					//}
					k4a_remap(transformed_depth_image, LUT, undistorted, interpolation_type);
					img_array = cv::Mat(k4a_image_get_height_pixels(undistorted), k4a_image_get_width_pixels(undistorted),
						CV_16U, k4a_image_get_buffer(undistorted), cv::Mat::AUTO_STEP);
					if (!cv::imwrite(depth_filename, img_array)) {
						//std::cout << "Didnt save: " << depth_filename << std::endl;
						return false;
					}
				}
			}
		}
		k4a_image_release(undistorted);
		k4a_image_release(color_image);
		k4a_image_release(depth_image);
		k4a_image_release(transformed_depth_image);
	}
	return true;
}
// Transform skeleton results from 3d depth space to 2d color image space
inline bool
transform_joint_from_depth_3d_to_color_2d(const k4a_calibration_t* calibration,
	k4a_float3_t joint_in_depth_space, k4a_float2_t& joint_in_color_2d,
	k4a_float2_t& joint_in_color_2d_distorted, bool undist_project)
{
	int valid;
	VERIFY(
		k4a_calibration_3d_to_2d(
			calibration, &joint_in_depth_space, K4A_CALIBRATION_TYPE_DEPTH,
			K4A_CALIBRATION_TYPE_COLOR, &joint_in_color_2d, &valid),
		"Failed to project 3d joint from depth space to 2d color image space!");
	if (undist_project) {
		joint_in_color_2d_distorted.v[0] = joint_in_color_2d.v[0];
		joint_in_color_2d_distorted.v[1] = joint_in_color_2d.v[1];
		cv::Mat distortion;
		cv::Matx33d matrix;
		auto calib_color = calibration->color_camera_calibration;
		auto param = calib_color.intrinsics.parameters.param;
		int height = calib_color.resolution_height;
		int width = calib_color.resolution_width;
		distortion = (cv::Mat_<double>(8, 1) << param.k1, param.k2, param.p1,
			param.p2, param.k3, param.k4, param.k5, param.k6);
		matrix = cv::Matx33d(param.fx, 0.0, param.cx, 0.0, param.fy, param.cy, 0.0,
			0.0, 1.0);
		// OpenCV undistortion function is wrong, try following
		// @TODO
		// https://yangyushi.github.io/code/2020/03/04/opencv-undistort.html
		cv::Mat_<cv::Point2f> point(1, 1);
		point(0) = cv::Point2f(joint_in_color_2d.v[0], joint_in_color_2d.v[1]);

		cv::Mat_<cv::Point2f> dst;
		auto P = cv::getOptimalNewCameraMatrix(matrix, distortion, cv::Size(width, height), 1);
		cv::undistortPoints(point, dst, matrix, distortion, P);
		joint_in_color_2d.v[0] = dst.at<float>(0, 0);
		joint_in_color_2d.v[1] = dst.at<float>(0, 1);
	}
	return valid != 0;
}

bool
predict_joints(k4abt_tracker_t tracker, const char* output_path, k4a_capture_t capture_handle,
	int frame_count, nlohmann::json& frames_json,
	const k4a_calibration_t* sensor_calibration, bool undist_project)
{
	//k4a_wait_result_t queue_capture_result =
	//	k4abt_tracker_enqueue_capture(tracker, capture_handle, K4A_WAIT_INFINITE);
	//if (queue_capture_result != K4A_WAIT_RESULT_SUCCEEDED) {
	//	printf("Error! Adding capture to tracker process queue failed!");
	//	return false;
	//}
	//k4abt_frame_t body_frame = nullptr;
	//k4a_wait_result_t pop_frame_result =
	//	k4abt_tracker_pop_result(tracker, &body_frame, K4A_WAIT_INFINITE);
	//if (pop_frame_result != K4A_WAIT_RESULT_SUCCEEDED) {
	//	printf("Error! Popping body tracking result failed!");
	//	return false;
	//}
	//uint32_t num_bodies = k4abt_frame_get_num_bodies(body_frame);
	//uint64_t timestamp = k4abt_frame_get_device_timestamp_usec(body_frame);
	//-------------------SIMPLIFY---------------------------
	k4a_image_t depth_image = NULL;
	k4a_image_t color_image = NULL;

	// Fetch color and depth frames
	color_image = k4a_capture_get_color_image(capture_handle);
	depth_image = k4a_capture_get_depth_image(capture_handle);

	uint64_t color_timestamp;
	uint64_t depth_timestamp;

	color_timestamp = k4a_image_get_device_timestamp_usec(color_image);
	depth_timestamp = k4a_image_get_device_timestamp_usec(depth_image);

	std::string color_filename = std::to_string(color_timestamp) + ".jpg";
	std::string depth_filename = std::to_string(depth_timestamp) + ".png";

	color_filename = std::string(output_path) + "/color/" + color_filename;
	depth_filename = std::string(output_path) + "/depth/" + depth_filename;
	// ------------------------------------------------------

	nlohmann::json frame_result_json;
	frame_result_json["timestamp_usec"] = depth_timestamp;
	frame_result_json["color_file"] = color_filename;
	frame_result_json["depth_file"] = depth_filename;
	frame_result_json["num_bodies"] = 0;
	frame_result_json["bodies"] = nlohmann::json::array();
	//for (uint32_t i = 0; i < num_bodies; i++) {
	//	k4abt_skeleton_t skeleton;
	//	VERIFY(k4abt_frame_get_body_skeleton(body_frame, i, &skeleton),
	//		"Get body from body frame failed!");
	//	nlohmann::json body2D;

	//	nlohmann::json body_result_json;
	//	int body_id = k4abt_frame_get_body_id(body_frame, i);
	//	body_result_json["body_id"] = body_id;
	//	body_result_json["joint_positions_2D"] = body2D;
	//	for (int j = 0; j < (int)K4ABT_JOINT_COUNT; j++) {
	//		body_result_json["joint_positions"].push_back(
	//			{ skeleton.joints[j].position.xyz.x, skeleton.joints[j].position.xyz.y,
	//			  skeleton.joints[j].position.xyz.z });

	//		k4a_float2_t joint_in_color_2d;
	//		k4a_float2_t distorted_2d;
	//		bool valid = transform_joint_from_depth_3d_to_color_2d(
	//			sensor_calibration, skeleton.joints[j].position, joint_in_color_2d, distorted_2d, undist_project);
	//		// Convert 3D skeleton to 2D in color space
	//		if (valid) {
	//			body_result_json["joint_positions_2D"].push_back(
	//				{ joint_in_color_2d.v[0], joint_in_color_2d.v[1] });
	//			body_result_json["joint_positions_2D_distorted"].push_back(
	//				{ distorted_2d.v[0], distorted_2d.v[1] });
	//		}
	//		else {
	//			body_result_json["joint_positions_2D"].push_back({ NULL, NULL });
	//			std::cout << "Could not transform skeleton to 2D" << std::endl;
	//		}

	//		body_result_json["joint_orientations"].push_back(
	//			{ skeleton.joints[j].orientation.wxyz.w,
	//			  skeleton.joints[j].orientation.wxyz.x,
	//			  skeleton.joints[j].orientation.wxyz.y,
	//			  skeleton.joints[j].orientation.wxyz.z });
	//		body_result_json["joint_confidences"].push_back(
	//			{ skeleton.joints[j].confidence_level });
	//	}
	//	frame_result_json["bodies"].push_back(body_result_json);
	//}
	//std::cout << frame_result_json << std::endl;
	frames_json.push_back(frame_result_json);
	//k4abt_frame_release(body_frame);
	k4a_image_release(depth_image);
	k4a_image_release(color_image);
	return true;
}

bool
check_depth_image_exists(k4a_capture_t capture)
{
	k4a_image_t depth = k4a_capture_get_depth_image(capture);
	if (depth != nullptr) {
		k4a_image_release(depth);
		return true;
	}
	else {
		return false;
	}
}

static int
playback(std::string input_path, std::string output_path, bool undist_project, int undistortionType)
{
	k4a_playback_t playback = NULL;

	k4a_calibration_t calibration;
	k4a_transformation_t transformation = NULL;
	k4a_calibration_camera_t calib_color;
	k4a_calibration_camera_t calib_depth;
	struct k4a_calibration_intrinsic_parameters_t::_param param;

	k4a_capture_t array_of_captures[CAPTURES_IN_BATCH]{};
	k4a_playback_data_block_t array_of_data_blocks[CAPTURES_IN_BATCH]{};
	k4a_image_t array_of_transformed_depth_images[CAPTURES_IN_BATCH]{};

	k4a_result_t result;
	k4a_stream_result_t stream_result;

	int color_image_width_pixels;
	int color_image_height_pixels;

	int depth_image_width_pixels;
	int depth_image_height_pixels;

	cv::Mat distortion;
	cv::Matx33d matrix;
	cv::Mat img_array;
	cv::Mat img_array_undistorted;
	std::vector<int> compression_params;

	compression_params.push_back(cv::IMWRITE_JPEG_QUALITY);
	compression_params.push_back(96);

	uint32_t i;
	uint32_t number_of_captures = 0;
	bool flag_to_finish = false;
	bool array_of_extraction_results[CAPTURES_IN_BATCH]{};

	int frame_count = 0;
	nlohmann::json json_output;
	bool success = false;
	json_output["k4abt_sdk_version"] = K4ABT_VERSION_STR;
	json_output["source_file"] = input_path;
	// Store all joint names to the json
	json_output["joint_names"] = nlohmann::json::array();
	for (int i = 0; i < (int)K4ABT_JOINT_COUNT; i++) {
		json_output["joint_names"].push_back(
			g_jointNames.find((k4abt_joint_id_t)i)->second);
	}

	// Open recording
	result = k4a_playback_open(input_path.c_str(), &playback);
	if (result != K4A_RESULT_SUCCEEDED || playback == NULL) {
		printf("Failed to open recording %s\n", input_path);
		return 1;
	}

	if (K4A_RESULT_SUCCEEDED !=
		k4a_playback_get_calibration(playback, &calibration)) {
		printf("Failed to get calibration\n");
		return 1;
	}

	// Initialise the body tracker
	k4abt_tracker_t tracker = NULL;
	k4abt_tracker_configuration_t tracker_config = K4ABT_TRACKER_CONFIG_DEFAULT;
	if (K4A_RESULT_SUCCEEDED !=
		k4abt_tracker_create(&calibration, tracker_config, &tracker)) {
		printf("Body tracker initialisation failed!\n");
		return 1;
	}

	transformation = k4a_transformation_create(&calibration);
	nlohmann::json intrinsicsdepth;
	auto calib = calibration.depth_camera_calibration;

	intrinsicsdepth["width"] = calib.resolution_width;
	intrinsicsdepth["height"] = calib.resolution_height;
	intrinsicsdepth["parameter_count"] = calib.intrinsics.parameter_count;
	intrinsicsdepth["type"] = calib.intrinsics.type;
	intrinsicsdepth["cx"] = calib.intrinsics.parameters.param.cx;
	intrinsicsdepth["cy"] = calib.intrinsics.parameters.param.cy;
	intrinsicsdepth["fx"] = calib.intrinsics.parameters.param.fx;
	intrinsicsdepth["fy"] = calib.intrinsics.parameters.param.fy;
	intrinsicsdepth["k1"] = calib.intrinsics.parameters.param.k1;
	intrinsicsdepth["k2"] = calib.intrinsics.parameters.param.k2;
	intrinsicsdepth["k3"] = calib.intrinsics.parameters.param.k3;
	intrinsicsdepth["k4"] = calib.intrinsics.parameters.param.k4;
	intrinsicsdepth["k5"] = calib.intrinsics.parameters.param.k5;
	intrinsicsdepth["k6"] = calib.intrinsics.parameters.param.k6;
	intrinsicsdepth["codx"] = calib.intrinsics.parameters.param.codx;
	intrinsicsdepth["cody"] = calib.intrinsics.parameters.param.cody;
	intrinsicsdepth["p1"] = calib.intrinsics.parameters.param.p1;
	intrinsicsdepth["p2"] = calib.intrinsics.parameters.param.p2;
	intrinsicsdepth["metricradius"] =
		calib.intrinsics.parameters.param.metric_radius;

	nlohmann::json intrinsicscolor;
	calib = calibration.color_camera_calibration;
	intrinsicscolor["width"] = calib.resolution_width;
	intrinsicscolor["height"] = calib.resolution_height;
	intrinsicscolor["parameter_count"] = calib.intrinsics.parameter_count;
	intrinsicscolor["type"] = calib.intrinsics.type;
	intrinsicscolor["cx"] = calib.intrinsics.parameters.param.cx;
	intrinsicscolor["cy"] = calib.intrinsics.parameters.param.cy;
	intrinsicscolor["fx"] = calib.intrinsics.parameters.param.fx;
	intrinsicscolor["fy"] = calib.intrinsics.parameters.param.fy;
	intrinsicscolor["k1"] = calib.intrinsics.parameters.param.k1;
	intrinsicscolor["k2"] = calib.intrinsics.parameters.param.k2;
	intrinsicscolor["k3"] = calib.intrinsics.parameters.param.k3;
	intrinsicscolor["k4"] = calib.intrinsics.parameters.param.k4;
	intrinsicscolor["k5"] = calib.intrinsics.parameters.param.k5;
	intrinsicscolor["k6"] = calib.intrinsics.parameters.param.k6;
	intrinsicscolor["codx"] = calib.intrinsics.parameters.param.codx;
	intrinsicscolor["cody"] = calib.intrinsics.parameters.param.cody;
	intrinsicscolor["p1"] = calib.intrinsics.parameters.param.p1;
	intrinsicscolor["p2"] = calib.intrinsics.parameters.param.p2;
	intrinsicscolor["metricradius"] =
		calib.intrinsics.parameters.param.metric_radius;
	json_output["intrinsicDepth"] = intrinsicsdepth;
	json_output["intrinsicColor"] = intrinsicscolor;

	calib_color = calibration.color_camera_calibration;
	color_image_width_pixels = calib_color.resolution_width;
	color_image_height_pixels = calib_color.resolution_height;
	calib_depth = calibration.depth_camera_calibration;
	depth_image_width_pixels = calib_depth.resolution_width;
	depth_image_height_pixels = calib_depth.resolution_height;
	param = calib_color.intrinsics.parameters.param;
	distortion = (cv::Mat_<double>(8, 1) << param.k1, param.k2, param.p1,
		param.p2, param.k3, param.k4, param.k5, param.k6);
	matrix = cv::Matx33d(param.fx, 0.0, param.cx, 0.0, param.fy, param.cy, 0.0,
		0.0, 1.0);

	// Precompute undistortion LUT
	// Generate a pinhole camera model for depth camera
	std::cout << "Creating undistortion LUT" << std::endl;
	pinhole_t pinhole = create_pinhole_from_xy_range(&calibration, K4A_CALIBRATION_TYPE_COLOR);
	if (K4A_RESULT_SUCCEEDED != k4a_image_create(K4A_IMAGE_FORMAT_CUSTOM,
		pinhole.width,
		pinhole.height,
		pinhole.width * (int)sizeof(coordinate_t),
		&LUT
	)) {
		std::cout << "Failed to create pinhole" << std::endl;
	}
	create_undistortion_lut(&calibration, K4A_CALIBRATION_TYPE_COLOR, &pinhole, LUT, (interpolation_t)(undistortionType));
	std::cout << "LUT ready" << std::endl;
	// Init depth frame buffer
	for (i = 0; i < CAPTURES_IN_BATCH; i++) {
		array_of_captures[i] = NULL;
	}

	nlohmann::json frames_json;
	for (uint32_t batch = 0; batch < MAX_NUMBER_OF_CAPTURES / CAPTURES_IN_BATCH;
		batch++) {
		if (flag_to_finish == true) {
			break;
		}
		printf("Batch #%d, ", batch + 1);

		number_of_captures = 0;
		for (i = 0; i < CAPTURES_IN_BATCH; i++) {
			stream_result =
				k4a_playback_get_next_capture(playback, &array_of_captures[i]);
			k4a_playback_get_next_data_block(playback, "DEPTH_COMP", &array_of_data_blocks[i]);
			if (stream_result != K4A_STREAM_RESULT_SUCCEEDED ||
				array_of_captures[i] == NULL) {
				if (stream_result == K4A_STREAM_RESULT_EOF) {
					flag_to_finish = true;
				}
				else {
					printf("Failed to fetch frame\n");
					return 1;
				}
				break;
			}
		}
		number_of_captures = i;
		printf("%d captures, ", number_of_captures);

		std::chrono::steady_clock::time_point begin =
			std::chrono::steady_clock::now();

		// The core loop
		parallel_for(number_of_captures, [&](int start, int end) {
			for (int i = start; i < end; ++i) {
				try {
					array_of_extraction_results[i] =
						extract(array_of_captures[i], array_of_data_blocks[i], output_path.c_str(), transformation,
							array_of_transformed_depth_images[i],
							color_image_width_pixels, color_image_height_pixels,
							depth_image_width_pixels, depth_image_height_pixels,
							distortion, matrix, compression_params, undist_project,
							undistortionType, &calibration);
				}
				catch (const std::exception& exc) {
					std::cout << "Skipped a file" << ". See below for more information" << std::endl;
					std::cerr << exc.what() << std::endl;
				}
				// Only try to predict joints when capture contains depth image
				//if (check_depth_image_exists(array_of_captures[i]) && array_of_extraction_results[i]) {
				success = predict_joints(tracker, output_path.c_str(), array_of_captures[i], frame_count,
						frames_json, &calibration, undist_project);
				//}
				k4a_capture_release(array_of_captures[i]);
				k4a_image_release(array_of_transformed_depth_images[i]);
				k4a_playback_data_block_release(array_of_data_blocks[i]);
			}
			}, false);

		std::chrono::steady_clock::time_point end =
			std::chrono::steady_clock::now();
		float res =
			(float)(number_of_captures) * (float)1000000.0 /
			(float)(std::chrono::duration_cast<std::chrono::microseconds>(end - begin)
				.count());
		printf("%f fps. \n", res);
	}
	//if (!success) {
	//	std::cout << "Predict joints failed for clip at frame" << std::endl;
	//}
	//else {
	json_output["frames"] = frames_json;
	auto boostResult = boost::filesystem::path(output_path) /
		boost::filesystem::path("track.json");
	std::ofstream ofs;
	ofs.open(boostResult.string(), std::ofstream::out | std::ofstream::trunc);
	if (ofs.bad()) {
		std::cout << "Could not write body track." << std::endl;
	}
	else {
		std::cout << "File written to: \r";
		std::cout << boostResult << std::endl;
	}
	ofs << std::setw(4) << json_output;
	ofs.close();
	//}

	// Release
	k4a_image_release(LUT);
	std::cout << "Shutting down tracker..." << std::endl;
	if (tracker != NULL) {
		k4abt_tracker_shutdown(tracker);
		k4abt_tracker_destroy(tracker);
	}
	if (playback != NULL) {
		k4a_playback_close(playback);
	}
	if (transformation != NULL) {
		k4a_transformation_destroy(transformation);
	}
	std::cout << "Ok." << std::endl;
	return 0;
}