#pragma once
#include <k4a/k4a.h>
#include <k4arecord/record.h>
#include <iostream>
#include <stdexcept>
#include <vector>
#include "types.h"
#include <map>
#include "camera.h"
#include "opencv2/opencv.hpp"
#include "CustomRecord.h"
#include "zdepth.hpp"

constexpr uint16_t swap_bytes_16(uint16_t input) {
#if __has_builtin(__builtin_bswap16)
	return __builtin_bswap16(input);
#else
	return input >> 8 | input << 8;
#endif
}

struct K4aRecordDeleter {
	void operator()(k4a_record_t record) const {
		if (record != nullptr) {
			std::cout << "Saving recording..." << std::endl;
			k4a_record_flush(record);
			k4a_record_close(record);
		}
	}
};

// Helper function to create a shared_ptr for k4a_record_t
K4aRecordPtr make_k4a_record_ptr(k4a_record_t record) {
	return K4aRecordPtr(record, K4aRecordDeleter());
}

class RecordManager {
private:
	std::map<std::string, K4aRecordPtr> Records;
	std::vector<int> compression_params = {cv::IMWRITE_JPEG_QUALITY, 100}; // Adjust the quality value here (0-100)};
	zdepth::DepthCompressor compressor;
	bool isCallibrationSequence = false;
public:
	RecordManager(std::string outputFolderPath, std::vector<std::unique_ptr<Camera>>&camera_list, bool isCallibrationSeq) {
		isCallibrationSequence = isCallibrationSeq;
		for (auto& dev : camera_list) {
			std::string recording_filename = outputFolderPath + "/" + dev->deviceConfig->deviceSN + ".mkv";
			Records[dev->deviceConfig->deviceSN] = nullptr;
			// In order to test the custom track recording, we disable the default
			// capture recording and set the device to be NULL
			k4a_record_t recording;
			if (K4A_FAILED(k4a_record_create(recording_filename.c_str(), NULL,
				K4A_DEVICE_CONFIG_INIT_DISABLE_ALL,
				&recording))) {
				std::cerr << "Unable to create recording file: " << recording_filename
					<< std::endl;
				throw std::exception("Could not create the recording.");
			}
			// Write the header
			uint32_t depth_width, depth_height, color_width, color_height, camera_fps;
			createTrack(dev->device, recording, dev->deviceConfig->syncConfig, depth_width, depth_height,
				color_width, color_height, camera_fps);
			if (K4A_FAILED(k4a_record_write_header(recording))) {
				std::cerr << "Unable to create header: " << recording_filename
					<< std::endl;
				throw std::exception("Could not create the header");
			}
			Records[dev->deviceConfig->deviceSN] = make_k4a_record_ptr(recording);

			// Save the intrinsics
			cJSON* calib_json = dev->callibrationJson();
			char* out = cJSON_Print(calib_json);
			// write the JSON string to a file
			FILE* fp;
			auto error = fopen_s(&fp, (outputFolderPath + "/" + dev->deviceConfig->deviceSN + ".json").c_str(), "w");
			if (error) {
				std::cerr << "Error: Unable to open the file." << std::endl;
				throw std::exception("Could not write callibration file");
			}
			fputs(out, fp);
			fclose(fp);
			cJSON_Delete(calib_json);
		}
	}
	void update(std::string deviceSN, k4a_image_t &color, k4a_image_t &depth, k4a_imu_sample_t imu) {

		// Save the jpeg compressed color image
		//cv::Mat colorMat = cv::Mat(k4a_image_get_height_pixels(color), k4a_image_get_width_pixels(color), CV_8UC4, k4a_image_get_buffer(color));
		//std::vector<uchar> compressed_image;
		//cv::imencode(".jpg", colorMat, compressed_image, compression_params);
		//k4a_record_write_custom_track_data(
		//	Records[deviceSN].get(), "COLOR",
		//	k4a_image_get_device_timestamp_usec(color),
		//	compressed_image.data(),  // Use the JPEG data directly
		//	static_cast<uint32_t>(compressed_image.size()));
		k4a_record_write_custom_track_data(
			Records[deviceSN].get(), "COLOR",
			k4a_image_get_device_timestamp_usec(color),
			k4a_image_get_buffer(color),  // Use the JPEG data directly
			(uint32_t)k4a_image_get_size(color));

		//if (isCallibrationSequence)
		//{
		//	k4a_record_write_custom_track_data(Records[deviceSN].get(),
		//		"IR",
		//		k4a_image_get_device_timestamp_usec(ir),
		//		k4a_image_get_buffer(ir),
		//		static_cast<uint32_t>(k4a_image_get_size(ir)));
		//}

		// Or save the decoded image, usefull for debugging.
		//cv::Mat decodedImage = cv::imdecode(compressed_image, cv::IMREAD_COLOR);
		//cv::Mat bgraImage;
		//cv::cvtColor(decodedImage, bgraImage, cv::COLOR_BGR2BGRA);  // Convert BGR to BGRA
		// Now 'compressed_image' contains the JPEG compressed image data
		//k4a_record_write_custom_track_data(
		//	Records[deviceSN].get(), "COLOR",
		//	k4a_image_get_device_timestamp_usec(color),
		//	bgraImage.data,  // Use the JPEG data directly
		//	static_cast<uint32_t>(bgraImage.total() * bgraImage.elemSize()));


		// Compression using zdepth
		std::vector<uint8_t> compressedImage;
		auto depthBufferUncompressed = k4a_image_get_buffer(depth);
		compressor.Compress(
			k4a_image_get_width_pixels(depth), k4a_image_get_height_pixels(depth),
			reinterpret_cast<uint16_t*>(depthBufferUncompressed),
			compressedImage, true);
		k4a_record_write_custom_track_data(
			Records[deviceSN].get(), "DEPTH_COMP",
			k4a_image_get_device_timestamp_usec(depth),
			compressedImage.data(), (uint32_t)compressedImage.size());
		//std::cout << k4a_image_get_device_timestamp_usec(depth) << std::endl;
		//k4a_record_write_custom_track_data(
		//	Records[deviceSN].get(), "DEPTH",
		//	k4a_image_get_device_timestamp_usec(depth),
		//	depthBufferUncompressed, (uint32_t)k4a_image_get_size(depth));
		//k4a_record_write_imu_sample(Records[deviceSN].get(), imu);
	}
	~RecordManager() {
		// Save on exit
	}
};