#pragma comment(lib, "k4a.lib")
constexpr auto ROOT = "Records";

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
#include "boost/filesystem.hpp"
#include <boost/range/iterator_range.hpp>
#include "decoder.h"

namespace fs = boost::filesystem;
int main()
{
	// Load the config list
	if (!loadConfigFile()) {
		std::cout << "load config failed" << std::endl;
		return -1;
	}


	// Lets start with setting up the directories
	if (fs::is_directory(ROOT)) {
		for (auto& entry : boost::make_iterator_range(fs::directory_iterator(ROOT), {})) {
			if (fs::is_directory(entry)) {
				// Check if mkv for all files are present in the directory
				int numDevices = 0;
				for (auto& dev : deviceConfigList) {
					fs::path cameraMKV = entry.path() / fs::path(dev->deviceSN + ".mkv");
					fs::path cameraJSON = entry.path() / fs::path(dev->deviceSN + ".json");
					if (fs::exists(cameraMKV) && fs::exists(cameraJSON)) {
						std::cout << "Processing directory:" << cameraMKV << std::endl;
						fs::path outputDirectory = entry.path() / fs::path(dev->deviceSN);
						fs::create_directories(outputDirectory / "color");
						fs::create_directories(outputDirectory / "depth");
						fs::create_directories(outputDirectory / "ir");
						// UNDISTORTION TYPE BILLINIEAR_DEPTH is the king!
						playback(cameraMKV.string(), outputDirectory.string(), true, 2);
						numDevices++;
					}
				}
				if (numDevices < deviceConfigList.size()) {
					std::cerr << "Warning: recordings were not found for some devices" << std::endl;
				}
			}
		}
	}
	return 0;
}