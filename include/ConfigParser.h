#pragma once
#include <algorithm>
#include <condition_variable>
#include <fstream>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <filesystem>
#include <sstream>
#include "cJSON.h"
#include <iostream>
#include "types.h"
#include "linmath.h"

constexpr auto CONFIG_FILE = "./MultiDeviceSyncConfig.json";


std::vector<std::shared_ptr<DeviceConfigInfo>> deviceConfigList;

k4a_wired_sync_mode_t textToOBSyncMode(const char* text);
k4a_image_format_t textToOBColorFormat(const char* text);
k4a_color_resolution_t textToOBColorResolution(const char* text);
k4a_depth_mode_t textToDepthMode(const char* text);
std::string readFileContent(const char* filePath);
k4a_fps_t textToOBFPS(const char* text);
bool loadConfigFile();

int strcmp_nocase(const char* str0, const char* str1) {
#if defined(WIN32) || defined(_WIN32) || defined(__WIN32__) || defined(__NT__)
	return _strcmpi(str0, str1);
#else
	return strcasecmp(str0, str1);
#endif
}
std::string readFileContent(const char* filePath) {
	std::ostringstream oss;

	long length = 0;
	long readSum = 0;
	int readSize = 0;
	char buf[512];
	bool isOpened = false;
	bool success = false;
	std::ifstream file;
	file.exceptions(std::fstream::badbit | std::fstream::failbit);
	try {
		file.open(filePath, std::fstream::in);
		isOpened = true;
		file.seekg(0, std::fstream::end);
		length = file.tellg();
		file.seekg(0, std::fstream::beg);

		while (!file.eof() && readSum < length) {
			readSize = (std::min)((long)512, length - readSum);
			file.read(buf, readSize);
			if (file.gcount() > 0) {
				oss << std::string(buf, file.gcount());
				readSum += file.gcount();
			}
		}
		success = true;
	}
	catch (std::fstream::failure e) {
		if ((file.rdstate() & std::fstream::failbit) != 0 &&
			(file.rdstate() & std::fstream::eofbit) != 0) {
			if (readSize > 0 && file.gcount() > 0) {
				oss << std::string(buf, file.gcount());
				readSum += file.gcount();
			}
			success = true;
		}
		else {
			std::string errorMsg = (nullptr != e.what() ? std::string(e.what()) : "");
			std::cerr << "open or reading file: " << std::string(filePath)
				<< ", errorMsg: " << errorMsg << std::endl;
		}
	}

	if (isOpened) {
		try {
			file.close();
		}
		catch (std::fstream::failure e) {
			std::string errorMsg = (nullptr != e.what() ? std::string(e.what()) : "");
			std::cerr << "close file: " << std::string(filePath)
				<< ", errorMsg: " << errorMsg << std::endl;
		}
	}

	return success ? oss.str() : "";
}

bool loadConfigFile() {
	auto content = readFileContent(CONFIG_FILE);
	if (content.empty()) {
		std::cerr << "load config file failed." << std::endl;
		return false;
	}

	int deviceCount = 0;

	cJSON* rootElem = cJSON_Parse(content.c_str());
	if (rootElem == nullptr) {
		const char* errMsg = cJSON_GetErrorPtr();
		std::cout << std::string(errMsg) << std::endl;
		cJSON_Delete(rootElem);
		return true;
	}

	std::shared_ptr<DeviceConfigInfo> devConfigInfo = nullptr;
	cJSON* deviceElem = nullptr;
	cJSON* devicesElem = cJSON_GetObjectItem(rootElem, "devices");
	cJSON_ArrayForEach(deviceElem, devicesElem) {
		devConfigInfo = std::make_shared<DeviceConfigInfo>();
		memset(&devConfigInfo->syncConfig, 0, sizeof(devConfigInfo->syncConfig));
		devConfigInfo->syncConfig.wired_sync_mode = K4A_WIRED_SYNC_MODE_STANDALONE;

		cJSON* snElem = cJSON_GetObjectItem(deviceElem, "sn");
		if (cJSON_IsString(snElem) && snElem->valuestring != nullptr) {
			devConfigInfo->deviceSN = std::string(snElem->valuestring);
		}
		cJSON* ipElem = cJSON_GetObjectItem(deviceElem, "ip");
		if (cJSON_IsString(ipElem) && ipElem->valuestring != nullptr) {
			devConfigInfo->ip = std::string(ipElem->valuestring);
		}
		cJSON* nameElem = cJSON_GetObjectItem(deviceElem, "name");
		if (cJSON_IsString(nameElem) && nameElem->valuestring != nullptr) {
			devConfigInfo->name = std::string(nameElem->valuestring);
		}
		cJSON* deviceConfigElem = cJSON_GetObjectItem(deviceElem, "syncConfig");
		if (cJSON_IsObject(deviceConfigElem)) {
			cJSON* numberElem = nullptr;
			cJSON* strElem = nullptr;
			cJSON* bElem = nullptr;

			// Get the color format
			strElem = cJSON_GetObjectItemCaseSensitive(deviceConfigElem, "color_format");
			if (cJSON_IsString(strElem) && strElem->valuestring != nullptr) {
				devConfigInfo->syncConfig.color_format =
					textToOBColorFormat(strElem->valuestring);
			}
			// Get the color resolution
			strElem = cJSON_GetObjectItemCaseSensitive(deviceConfigElem, "color_resolution");
			if (cJSON_IsString(strElem) && strElem->valuestring != nullptr) {
				devConfigInfo->syncConfig.color_resolution =
					textToOBColorResolution(strElem->valuestring);
			}
			// Get the camera fps
			strElem = cJSON_GetObjectItemCaseSensitive(deviceConfigElem, "camera_fps");
			if (cJSON_IsString(strElem) && strElem->valuestring != nullptr) {
				devConfigInfo->syncConfig.camera_fps =
					textToOBFPS(strElem->valuestring);
			}
			// Get the depth_mode
			strElem = cJSON_GetObjectItemCaseSensitive(deviceConfigElem, "depth_mode");
			if (cJSON_IsString(strElem) && strElem->valuestring != nullptr) {
				devConfigInfo->syncConfig.depth_mode =
					textToDepthMode(strElem->valuestring);
			}
			// Get synchronized_images_only property
			bElem = cJSON_GetObjectItemCaseSensitive(deviceConfigElem,
				"synchronized_images_only");
			if (cJSON_IsBool(bElem)) {
				devConfigInfo->syncConfig.synchronized_images_only = (bool)bElem->valueint;
			}
			// Get wired_sync_mode property
			strElem = cJSON_GetObjectItemCaseSensitive(deviceConfigElem, "wired_sync_mode");
			if (cJSON_IsString(strElem) && strElem->valuestring != nullptr) {
				devConfigInfo->syncConfig.wired_sync_mode =
					textToOBSyncMode(strElem->valuestring);
				std::cout << (deviceCount++)
					<< ": Config found for " << devConfigInfo->name << "@"
					<< devConfigInfo->ip << ":"
					<< devConfigInfo->deviceSN
					<< " with mode:" << strElem->valuestring << "." << std::endl;
			}

			// depth_delay_off_color_usec
			numberElem =
				cJSON_GetObjectItemCaseSensitive(deviceConfigElem, "depth_delay_off_color_usec");
			if (cJSON_IsNumber(numberElem)) {
				devConfigInfo->syncConfig.depth_delay_off_color_usec = numberElem->valueint;
			}
			// subordinate_delay_off_master_usec
			numberElem =
				cJSON_GetObjectItemCaseSensitive(deviceConfigElem, "subordinate_delay_off_master_usec");
			if (cJSON_IsNumber(numberElem)) {
				devConfigInfo->syncConfig.subordinate_delay_off_master_usec = numberElem->valueint;
			}
			// disable_streaming_indicator
			bElem = cJSON_GetObjectItemCaseSensitive(deviceConfigElem,
				"disable_streaming_indicator");
			if (cJSON_IsBool(bElem)) {
				devConfigInfo->syncConfig.disable_streaming_indicator = (bool)bElem->valueint;
			}
		}

		if (K4A_WIRED_SYNC_MODE_STANDALONE !=
			devConfigInfo->syncConfig.wired_sync_mode) {
			deviceConfigList.push_back(devConfigInfo);
		}
		else {
			std::cerr << "invalid sync mode of deviceSN: " << devConfigInfo->deviceSN
				<< std::endl;
		}

		devConfigInfo = nullptr;
	}

	cJSON_Delete(rootElem);
	return true;
}

// Function to parse JSON and get transformation matrix
void get_transformation_matrix(const std::string extrinsicsPath, const char* camera_key, linmath::mat4x4 matrix) {
	auto json_string = readFileContent(extrinsicsPath.c_str());
	if (json_string.empty()) {
		std::cerr << "load config file failed." << std::endl;
		linmath::mat4x4_identity(matrix);
	}

	// Parse the JSON string
	cJSON* json = cJSON_Parse(json_string.c_str());
	if (json == NULL) {
		fprintf(stderr, "Error parsing JSON.\n");
		linmath::mat4x4_identity(matrix);
	}

	// Get the JSON object for the specified camera key
	cJSON* camera_matrix = cJSON_GetObjectItemCaseSensitive(json, camera_key);
	if (!cJSON_IsArray(camera_matrix)) {
		fprintf(stderr, "Error: Camera key not found or not an array.\n");
		cJSON_Delete(json);
		linmath::mat4x4_identity(matrix);
	}

	// Fill the linmath::mat4x4 matrix
	for (int i = 0; i < 4; ++i) {
		cJSON* row = cJSON_GetArrayItem(camera_matrix, i);
		std::cout << row << std::endl;
		if (!cJSON_IsArray(row)) {
			fprintf(stderr, "Error: Invalid row in matrix.\n");
			cJSON_Delete(json);
			return;
		}
		for (int j = 0; j < 4; ++j) {
			cJSON* element = cJSON_GetArrayItem(row, j);
			if (!cJSON_IsNumber(element)) {
				fprintf(stderr, "Error: Invalid element in matrix.\n");
				cJSON_Delete(json);
				return;
			}
			matrix[i][j] = (float)cJSON_GetNumberValue(element);
		}
	}
	cJSON_Delete(json);
}

k4a_wired_sync_mode_t textToOBSyncMode(const char* text) {
	if (strcmp(text, "K4A_WIRED_SYNC_MODE_MASTER") == 0) {
		return K4A_WIRED_SYNC_MODE_MASTER;
	}
	else if (strcmp(text, "K4A_WIRED_SYNC_MODE_SUBORDINATE") == 0) {
		return K4A_WIRED_SYNC_MODE_SUBORDINATE;
	}
	return K4A_WIRED_SYNC_MODE_STANDALONE;
}
k4a_image_format_t textToOBColorFormat(const char* text) {
	if (strcmp(text, "K4A_IMAGE_FORMAT_COLOR_MJPG") == 0) {
		return K4A_IMAGE_FORMAT_COLOR_MJPG;
	}
	else if (strcmp(text, "K4A_IMAGE_FORMAT_COLOR_NV12") == 0) {
		return K4A_IMAGE_FORMAT_COLOR_NV12;
	}
	else if (strcmp(text, "K4A_IMAGE_FORMAT_COLOR_YUY2") == 0) {
		return K4A_IMAGE_FORMAT_COLOR_YUY2;
	}
	else if (strcmp(text, "K4A_IMAGE_FORMAT_COLOR_BGRA32") == 0) {
		return K4A_IMAGE_FORMAT_COLOR_BGRA32;
	}
	else if (strcmp(text, "K4A_IMAGE_FORMAT_DEPTH16") == 0) {
		return K4A_IMAGE_FORMAT_DEPTH16;
	}
	else if (strcmp(text, "K4A_IMAGE_FORMAT_IR16") == 0) {
		return K4A_IMAGE_FORMAT_IR16;
	}
	else if (strcmp(text, "K4A_IMAGE_FORMAT_CUSTOM8") == 0) {
		return K4A_IMAGE_FORMAT_CUSTOM8;
	}
	else if (strcmp(text, "K4A_IMAGE_FORMAT_CUSTOM16") == 0) {
		return K4A_IMAGE_FORMAT_CUSTOM16;
	}
	else if (strcmp(text, "K4A_IMAGE_FORMAT_CUSTOM") == 0) {
		return K4A_IMAGE_FORMAT_CUSTOM;
	}
	return K4A_IMAGE_FORMAT_COLOR_BGRA32;
}
k4a_color_resolution_t textToOBColorResolution(const char* text) {
	if (strcmp(text, "K4A_COLOR_RESOLUTION_OFF") == 0) {
		return K4A_COLOR_RESOLUTION_OFF;
	}
	else if (strcmp(text, "K4A_COLOR_RESOLUTION_720P") == 0) {
		return K4A_COLOR_RESOLUTION_720P;
	}
	else if (strcmp(text, "K4A_COLOR_RESOLUTION_1080P") == 0) {
		return K4A_COLOR_RESOLUTION_1080P;
	}
	else if (strcmp(text, "K4A_COLOR_RESOLUTION_1440P") == 0) {
		return K4A_COLOR_RESOLUTION_1440P;
	}
	else if (strcmp(text, "K4A_COLOR_RESOLUTION_1536P") == 0) {
		return K4A_COLOR_RESOLUTION_1536P;
	}
	else if (strcmp(text, "K4A_COLOR_RESOLUTION_2160P") == 0) {
		return K4A_COLOR_RESOLUTION_2160P;
	}
	else if (strcmp(text, "K4A_COLOR_RESOLUTION_3072P") == 0) {
		return K4A_COLOR_RESOLUTION_3072P;
	}
	return K4A_COLOR_RESOLUTION_720P;
}
k4a_fps_t textToOBFPS(const char* text) {
	if (strcmp(text, "K4A_FRAMES_PER_SECOND_5") == 0) {
		return K4A_FRAMES_PER_SECOND_5;
	}
	else if (strcmp(text, "K4A_FRAMES_PER_SECOND_15") == 0) {
		return K4A_FRAMES_PER_SECOND_15;
	}
	else if (strcmp(text, "K4A_FRAMES_PER_SECOND_30") == 0) {
		return K4A_FRAMES_PER_SECOND_30;
	}
	return K4A_FRAMES_PER_SECOND_15;
}
k4a_depth_mode_t textToDepthMode(const char* text) {
	if (strcmp(text, "K4A_DEPTH_MODE_OFF") == 0) {
		return K4A_DEPTH_MODE_OFF;
	}
	else if (strcmp(text, "K4A_DEPTH_MODE_NFOV_2X2BINNED") == 0) {
		return K4A_DEPTH_MODE_NFOV_2X2BINNED;
	}
	else if (strcmp(text, "K4A_DEPTH_MODE_NFOV_UNBINNED") == 0) {
		return K4A_DEPTH_MODE_NFOV_UNBINNED;
	}
	else if (strcmp(text, "K4A_DEPTH_MODE_WFOV_2X2BINNED") == 0) {
		return K4A_DEPTH_MODE_WFOV_2X2BINNED;
	}
	else if (strcmp(text, "K4A_DEPTH_MODE_WFOV_UNBINNED") == 0) {
		return K4A_DEPTH_MODE_WFOV_UNBINNED;
	}
	else if (strcmp(text, "K4A_DEPTH_MODE_PASSIVE_IR") == 0) {
		return K4A_DEPTH_MODE_PASSIVE_IR;
	}
	return K4A_DEPTH_MODE_OFF;
}

//cJSON *createIntrinsicJson(OBCameraDistortion d, OBCameraIntrinsic i) {
//  cJSON *intrinsic;
//  intrinsic = cJSON_CreateObject();
//  cJSON_AddItemToObject(intrinsic, "fx",
//                        cJSON_CreateString(std::to_string(i.fx).c_str()));
//  cJSON_AddItemToObject(intrinsic, "fy",
//                        cJSON_CreateString(std::to_string(i.fy).c_str()));
//  cJSON_AddItemToObject(intrinsic, "cx",
//                        cJSON_CreateString(std::to_string(i.cx).c_str()));
//  cJSON_AddItemToObject(intrinsic, "cy",
//                        cJSON_CreateString(std::to_string(i.cy).c_str()));
//  cJSON_AddItemToObject(intrinsic, "width",
//                        cJSON_CreateString(std::to_string(i.width).c_str()));
//  cJSON_AddItemToObject(intrinsic, "height",
//                        cJSON_CreateString(std::to_string(i.height).c_str()));
//  cJSON_AddItemToObject(intrinsic, "k1",
//                        cJSON_CreateString(std::to_string(d.k1).c_str()));
//  cJSON_AddItemToObject(intrinsic, "k2",
//                        cJSON_CreateString(std::to_string(d.k2).c_str()));
//  cJSON_AddItemToObject(intrinsic, "k3",
//                        cJSON_CreateString(std::to_string(d.k3).c_str()));
//  cJSON_AddItemToObject(intrinsic, "k4",
//                        cJSON_CreateString(std::to_string(d.k4).c_str()));
//  cJSON_AddItemToObject(intrinsic, "k5",
//                        cJSON_CreateString(std::to_string(d.k5).c_str()));
//  cJSON_AddItemToObject(intrinsic, "k6",
//                        cJSON_CreateString(std::to_string(d.k6).c_str()));
//  cJSON_AddItemToObject(intrinsic, "p1",
//                        cJSON_CreateString(std::to_string(d.p1).c_str()));
//  cJSON_AddItemToObject(intrinsic, "p2",
//                        cJSON_CreateString(std::to_string(d.p2).c_str()));
//  return intrinsic;
//}

