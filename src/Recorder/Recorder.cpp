#pragma comment(lib, "k4a.lib")
#pragma comment(lib, "opengl32.lib")
#pragma comment(lib, "Open3D.lib")
#define _SILENCE_CXX20_IS_POD_DEPRECATION_WARNING // Open3d has issues with C++20

constexpr auto ROOT = "./Records";
constexpr auto EXTRINSICS_PATH = "./jointBaseTransformations.json";
#include <k4a/k4a.h>
#include <stdio.h>
#include <stdlib.h>
#include <windows.h>
#include <vector>
#include "ConfigParser.h"
#include "types.h"
#include "utilities.h"
#include <future>
#include <windows.h>
#include "RecordManager.h"

#include "boost/filesystem.hpp"
#include "ImageViewer.h"
#include "camera.h"

// The program will crash silently if isInteractive is true, and generatePointCloud is false,
// because it leads to data.pcd to null i.e the following case
// bool isInteractive = true;
// bool isCallibrationCapture = false;
// bool generatePointCloud = false;


std::vector<std::unique_ptr<Camera>> cameras;
int64_t staleFrameCount;
int64_t goodFrameCount;
HANDLE Camera::semaphore; // Used to check that all cameras have new data.
const DWORD TIMEOUT_MS = 5000; // Set a timeout of 5000 milliseconds for the semaphore
bool isInteractive = false;
bool isCallibrationCapture = false;

bool generatePointCloud = false;


int main()
{
	// Lets start with setting up the directories
	std::string timestring = getTime();
	std::string outputDirectory = std::string(ROOT) + "/" + getTime();
	boost::filesystem::create_directories(outputDirectory.c_str());
	std::cout << "Log directory: " << outputDirectory << std::endl;

	// Set the console control handler to allow graceful exit.
	if (!SetConsoleCtrlHandler(consoleHandler, TRUE)) {
		std::cerr << "ERROR: Could not set control handler\n";
		return EXIT_FAILURE;
	}

	// Load the config list
	if (!loadConfigFile()) {
		std::cout << "load config failed" << std::endl;
		// Clean up the semaphore when done
		if (!CloseHandle(Camera::semaphore)) {
			std::cerr << "Failed to close semaphore handle: " << GetLastError() << std::endl;
		}
		return -1;
	}
	if (deviceConfigList.empty()) {
		std::cout << "DeviceConfigList is empty. please check config file: "
			<< CONFIG_FILE << std::endl;
		// Clean up the semaphore when done
		if (!CloseHandle(Camera::semaphore)) {
			std::cerr << "Failed to close semaphore handle: " << GetLastError() << std::endl;
		}
		return -1;
	}

	uint32_t count = k4a_device_get_installed_count();
	if (count == 0)
	{
		// Clean up the semaphore when done
		if (!CloseHandle(Camera::semaphore)) {
			std::cerr << "Failed to close semaphore handle: " << GetLastError() << std::endl;
		}
		std::cout << "No k4a devices attached!" << std::endl;
		return 1;
	}
	else {
		std::cout << "Found " << count << " devices." << std::endl;
	}

	// Setup the cameras
	int masterIndex = -1;
	for (uint32_t i = 0; i < count; i++) {
		if (deviceConfigList[i]->syncConfig.wired_sync_mode == K4A_WIRED_SYNC_MODE_MASTER) {
			masterIndex = i;
		}
		try {
			cameras.emplace_back(new Camera(i, deviceConfigList, isCallibrationCapture, generatePointCloud, std::string(EXTRINSICS_PATH)));
		}
		catch (const std::exception& e) {
			std::cerr << "Exception occurred: " << e.what() << "\n";
			return 1;
		}
	}
	std::cout << "Starting capture" << std::endl;
	// Now that the cameras have been setup, lets start streaming
	for (uint32_t i = 0; i < count; i++) {
		cameras[i]->startCapture();
	}
	// Start the cameras with the given configuration
	if (cameras.size() == count) {
		// Setup the recorder
		auto RM = RecordManager(outputDirectory, cameras, isCallibrationCapture);

		// Initialise the semaphore to monitor incoming data from the cameras
		Camera::semaphore = CreateSemaphore(NULL, 0, count, NULL);  // Assign the initialized semaphore to the Camera class
		if (Camera::semaphore == NULL) {
			//std::cerr << "CreateSemaphore error: " << GetLastError() << std::endl;
			//exit(EXIT_FAILURE);  // Handle errors appropriately
			//continue;
		}

		// Initialise the viewer
		ImageViewer viewerWindow;
		if (isInteractive) {
			viewerWindow = ImageViewer(1440, 900, count, false, cameras[0]->deviceConfig->syncConfig.depth_mode, cameras[0]->deviceConfig->syncConfig.color_resolution);
			std::cout << "Viewer started..." << std::endl;
		}
		std::cout << "Recording..." << std::endl;
		//while (keepRunning && viewerWindow.isOpen) { // or some exit condition
		while (keepRunning) { // or some exit condition
			bool allCamerasReady = true;

			// Query the semaphores to see if we have new frames.
			for (uint32_t i = 0; i < count; i++) {
				DWORD waitResult = WaitForSingleObject(Camera::semaphore, INFINITE); // or specify a timeout
				if (waitResult != WAIT_OBJECT_0) {
					std::cerr << "Failed to receive semaphore signal. ";
					if (waitResult == WAIT_TIMEOUT) {
						std::cerr << "Timeout occurred.";
					}
					else {
						std::cerr << "Wait error: " << GetLastError();
					}
					std::cerr << std::endl;

					allCamerasReady = false;
					break; // Break out of the for-loop
				}
			}
			if (allCamerasReady)
			{
				std::vector<CaptureData> frame(count);
				for (uint32_t i = 0; i < count; i++) {
					frame[i] = cameras[i]->getLatestCapture();
				}
				// Check if the color and depth images are synced.
				int syncedCount = 0;
				for (uint32_t i = 0; i < count; i++) {
					int64_t delta = std::abs((int64_t)frame[masterIndex].color_timestamp - (int64_t)frame[i].color_timestamp_adj);
					int64_t max_sync_delay = k4a_unittest_get_max_sync_delay_us(cameras[i]->deviceConfig->syncConfig.camera_fps);
					if (delta <= max_sync_delay) {
						syncedCount++;
					}
				}

				// Now process the frame
				if (syncedCount == count) {
					std::pair<std::vector<uint8_t*>, std::vector<uint8_t*>> imagePayload;
					std::vector<std::string> names;
					std::vector<std::shared_ptr<open3d::geometry::PointCloud>> pcds;
					for (uint32_t i = 0; i < count; i++) {
						k4a_image_t colorImage = frame[i].color_image.get();
						k4a_image_t depthImage = frame[i].depth_image.get();
						if (colorImage && depthImage) {
							// Process color and depth images
							RM.update(frame[i].deviceSN, colorImage, depthImage,frame[i].imu);

							if (isInteractive) {
								imagePayload.first.emplace_back(k4a_image_get_buffer(depthImage));
								imagePayload.second.emplace_back(k4a_image_get_buffer(colorImage));
								names.emplace_back(frame[i].deviceSN);
								pcds.emplace_back(frame[i].pcd);
							}
							// Release the frame data, this is not needed because the data is being rewriten in the same buffer area.
							// but lets be safe.
							//k4a_image_release(colorImage);
							//k4a_image_release(depthImage);
						}
						goodFrameCount++;
					}
					if (isInteractive) {
						viewerWindow.draw(imagePayload, names, pcds);
					}
				}
				else {
					staleFrameCount++;
					std::cout << "Frames were not synced. Consider adjusting depth_delay_off_color_usec. #Good frames:" << goodFrameCount << " #Stale frames:" << staleFrameCount << std::endl;
				}
				frame.clear();
			}
			else {
				std::cout << "Did not recieve the frames or they were unsynchronised. Check that the cameras are connected properly, or ping them." << std::endl;
			}
		}
		std::cout << "Loop exited" << std::endl;
		RM.~RecordManager();
		//std::cout << "Now closing master" << std::endl;
		while (cameras[masterIndex]->shouldRun == true) {
			cameras[masterIndex]->close();
		}
		cameras[masterIndex]->close();
		// NOw
		for (uint32_t i = 0; i < count; i++) {
			if (i != masterIndex) {
				cameras[i]->close();
			}
		}
		// exit gracefully
		cameras.clear();
		// Clean up the semaphore when done
		if (!CloseHandle(Camera::semaphore)) {
			std::cerr << "Failed to close semaphore handle: " << GetLastError() << std::endl;
		}
	}
	else {
		std::cerr << "Not all devices we properly initialised" << std::endl;
		// Clean up the semaphore when done
		if (!CloseHandle(Camera::semaphore)) {
			std::cerr << "Failed to close semaphore handle: " << GetLastError() << std::endl;
		}
	}

	// The camera class shuts downs and frees up the resources automatically.
	cameras.clear();
	return 0;
}