#pragma once
#pragma once
#include <k4a/k4a.h>
#include <k4arecord/record.h>
#include <iostream>
#include <cassert>
#include <sstream>
#include <vector>

// call k4a_device_close on every failed CHECK
#define CHECK(x, device)                                                                                               \
    {                                                                                                                  \
        auto retval = (x);                                                                                             \
        if (retval)                                                                                                    \
        {                                                                                                              \
            std::cerr << "Runtime error: " << #x << " returned " << retval << std::endl;                               \
            k4a_device_close(device);                                                                                  \
            return 1;                                                                                                  \
        }                                                                                                              \
    }

static const std::pair<k4a_depth_mode_t, std::string> depth_modes[] =
{ { K4A_DEPTH_MODE_NFOV_2X2BINNED, "NFOV_2X2BINNED" },
  { K4A_DEPTH_MODE_NFOV_UNBINNED, "NFOV_UNBINNED" },
  { K4A_DEPTH_MODE_WFOV_2X2BINNED, "WFOV_2X2BINNED" },
  { K4A_DEPTH_MODE_WFOV_UNBINNED, "WFOV_UNBINNED" },
  { K4A_DEPTH_MODE_PASSIVE_IR, "PASSIVE_IR" } };

inline static uint32_t k4a_convert_fps_to_uint(k4a_fps_t fps)
{
	uint32_t fps_int;
	switch (fps)
	{
	case K4A_FRAMES_PER_SECOND_5:
		fps_int = 5;
		break;
	case K4A_FRAMES_PER_SECOND_15:
		fps_int = 15;
		break;
	case K4A_FRAMES_PER_SECOND_30:
		fps_int = 30;
		break;
	default:
		fps_int = 0;
		break;
	}
	return fps_int;
}

inline static bool k4a_convert_resolution_to_width_height(k4a_color_resolution_t resolution,
	uint32_t* width_out,
	uint32_t* height_out)
{
	uint32_t width = 0;
	uint32_t height = 0;
	switch (resolution)
	{
	case K4A_COLOR_RESOLUTION_720P:
		width = 1280;
		height = 720;
		break;
	case K4A_COLOR_RESOLUTION_1080P:
		width = 1920;
		height = 1080;
		break;
	case K4A_COLOR_RESOLUTION_1440P:
		width = 2560;
		height = 1440;
		break;
	case K4A_COLOR_RESOLUTION_1536P:
		width = 2048;
		height = 1536;
		break;
	case K4A_COLOR_RESOLUTION_2160P:
		width = 3840;
		height = 2160;
		break;
	case K4A_COLOR_RESOLUTION_3072P:
		width = 4096;
		height = 3072;
		break;
	default:
		return false;
	}

	if (width_out != NULL)
		*width_out = width;
	if (height_out != NULL)
		*height_out = height;
	return true;
}

inline static bool k4a_convert_depth_mode_to_width_height(k4a_depth_mode_t mode,
	uint32_t* width_out,
	uint32_t* height_out)
{
	uint32_t width = 0;
	uint32_t height = 0;
	switch (mode)
	{
	case K4A_DEPTH_MODE_NFOV_2X2BINNED:
		width = 320;
		height = 288;
		break;
	case K4A_DEPTH_MODE_NFOV_UNBINNED:
		width = 640;
		height = 576;
		break;
	case K4A_DEPTH_MODE_WFOV_2X2BINNED:
		width = 512;
		height = 512;
		break;
	case K4A_DEPTH_MODE_WFOV_UNBINNED:
		width = 1024;
		height = 1024;
		break;
	case K4A_DEPTH_MODE_PASSIVE_IR:
		width = 1024;
		height = 1024;
		break;
	default:
		return false;
	}

	if (width_out != NULL)
		*width_out = width;
	if (height_out != NULL)
		*height_out = height;
	return true;
}

// C++11 Cross-platform implementation of countof()
template<typename T, size_t N> constexpr size_t arraysize(T const (&)[N]) noexcept
{
	return N;
}

// Struct matches https://docs.microsoft.com/en-us/windows/desktop/wmdm/-bitmapinfoheader
struct BITMAPINFOHEADER_C
{
	uint32_t biSize = sizeof(BITMAPINFOHEADER_C);
	uint32_t biWidth;
	uint32_t biHeight;
	uint16_t biPlanes = 1;
	uint16_t biBitCount;
	uint32_t biCompression;
	uint32_t biSizeImage;
	uint32_t biXPelsPerMeter = 0;
	uint32_t biYPelsPerMeter = 0;
	uint32_t biClrUsed = 0;
	uint32_t biClrImportant = 0;
};

k4a_result_t
populate_bitmap_info_header(BITMAPINFOHEADER_C* header, uint64_t width, uint64_t height, k4a_image_format_t format)
{
	assert(header != NULL); // K4A_RESULT_FAILED
	assert(width < UINT32_MAX); // K4A_RESULT_FAILED
	assert(height < UINT32_MAX); // K4A_RESULT_FAILED

	header->biWidth = static_cast<uint32_t>(width);
	header->biHeight = static_cast<uint32_t>(height);

	switch (format)
	{

	case K4A_IMAGE_FORMAT_COLOR_NV12:
		header->biBitCount = 12;
		header->biCompression = 0x3231564E; // NV12

		// NV12 uses 4:2:0 downsampling
		header->biSizeImage = sizeof(uint8_t) * header->biWidth * header->biHeight * 3 / 2;
		break;
	case K4A_IMAGE_FORMAT_COLOR_YUY2:
		header->biBitCount = 16;
		header->biCompression = 0x32595559; // YUY2

		// YUY2 uses 4:2:2 downsampling
		header->biSizeImage = sizeof(uint8_t) * header->biWidth * header->biHeight * 2;
		break;
	case K4A_IMAGE_FORMAT_COLOR_MJPG:
		header->biBitCount = 24;
		header->biCompression = 0x47504A4D; // MJPG

		header->biSizeImage = 0; // JPEG is variable size
		break;
	case K4A_IMAGE_FORMAT_DEPTH16:
	case K4A_IMAGE_FORMAT_IR16:
		// Store depth in b16g format, which is supported by ffmpeg.
		header->biBitCount = 16;
		header->biCompression = 0x67363162; // b16g (16 bit grayscale, big endian)
		header->biSizeImage = sizeof(uint8_t) * header->biWidth * header->biHeight * 2;
		break;
	case K4A_IMAGE_FORMAT_COLOR_BGRA32:
		header->biBitCount = 32;
		header->biCompression = 0x41524742; // BGRA
		header->biSizeImage = sizeof(uint8_t) * header->biWidth * header->biHeight * 4;
		break;
	default:
		std::cout << "Unsupported color format specified in recording: %d" << format << std::endl;
		return K4A_RESULT_FAILED;
	}

	return K4A_RESULT_SUCCEEDED;
}

int createTrack(k4a_device_t& device, k4a_record_t& recording, k4a_device_configuration_t device_config, uint32_t& depth_width, uint32_t& depth_height, uint32_t& color_width, uint32_t& color_height, uint32_t& camera_fps) {
	camera_fps = k4a_convert_fps_to_uint(device_config.camera_fps);
	if (camera_fps <= 0 || (device_config.color_resolution == K4A_COLOR_RESOLUTION_OFF &&
		device_config.depth_mode == K4A_DEPTH_MODE_OFF))
	{
		std::cerr << "Either the color or depth modes must be enabled to record." << std::endl;
		return 1;
	}
	// Add a custom video track to store processed depth images.
	// Read the depth resolution from the camera configuration so we can create our custom track with the same size.
	k4a_calibration_t sensor_calibration;
	CHECK(k4a_device_get_calibration(device, device_config.depth_mode, K4A_COLOR_RESOLUTION_OFF, &sensor_calibration), device);

	k4a_convert_depth_mode_to_width_height(device_config.depth_mode, &depth_width, &depth_height);

	k4a_convert_resolution_to_width_height(device_config.color_resolution, &color_width, &color_height);

	// Bitmap information for depth
	BITMAPINFOHEADER_C codec_info_depth = {};
	BITMAPINFOHEADER_C codec_info_color = {};
	BITMAPINFOHEADER_C codec_info_ir = {};
	populate_bitmap_info_header(&codec_info_depth, depth_width, depth_height, K4A_IMAGE_FORMAT_DEPTH16);
	populate_bitmap_info_header(&codec_info_color, color_width, color_height, device_config.color_format);
	populate_bitmap_info_header(&codec_info_ir, depth_width, depth_height, K4A_IMAGE_FORMAT_IR16);

	//codec_info_depth.biBitCount = 16;
	//codec_info_depth.biSizeImage = K4A_IMAGE_FORMAT_DEPTH16;
	//codec_info_ir.biBitCount = 16;
	//codec_info_ir.biSizeImage = sizeof(uint16_t) * depth_width * depth_height;

	// Video meta data
	k4a_record_video_settings_t video_settings_depth{};
	k4a_record_video_settings_t video_settings_color{};
	k4a_record_video_settings_t video_settings_ir{};
	video_settings_depth.width = depth_width;
	video_settings_color.width = color_width;
	video_settings_ir.width = depth_width;
	video_settings_depth.height = depth_height;
	video_settings_color.height = color_height;
	video_settings_ir.height = depth_height;
	video_settings_depth.frame_rate = camera_fps; // Should be the same rate as device_config.camera_fps
	video_settings_color.frame_rate = camera_fps; // Should be the same rate as device_config.camera_fps
	video_settings_ir.frame_rate = camera_fps; // Should be the same rate as device_config.camera_fps

	// Create tracks
	k4a_record_add_custom_video_track(
		recording, "COLOR", "V_MS/VFW/FOURCC", reinterpret_cast<uint8_t*>(&codec_info_color), sizeof(codec_info_color), &video_settings_color
	);
	k4a_record_add_custom_video_track(
		recording, "DEPTH", "V_MS/VFW/FOURCC", reinterpret_cast<uint8_t*>(&codec_info_depth), sizeof(codec_info_depth), &video_settings_depth
	);
	k4a_record_add_custom_video_track(
		recording, "DEPTH_COMP", "V_MS/VFW/FOURCC", reinterpret_cast<uint8_t*>(&codec_info_depth), sizeof(codec_info_depth), &video_settings_depth
	);
	k4a_record_add_custom_video_track(recording,
		"IR",
		"V_MS/VFW/FOURCC",
		reinterpret_cast<uint8_t*>(&codec_info_ir),
		sizeof(codec_info_ir),
		&video_settings_ir
	);

	k4a_record_add_imu_track(recording);

	// Tags
	std::ostringstream color_mode_str{};
	color_mode_str << "MJPG_" << color_height << "P";

	const char* depth_mode_str = "OFF";
	if (device_config.depth_mode != K4A_DEPTH_MODE_OFF)
	{
		for (size_t i = 0; i < arraysize(depth_modes); i++)
		{
			if (device_config.depth_mode == depth_modes[i].first)
			{
				if (!k4a_convert_depth_mode_to_width_height(depth_modes[i].first, &depth_width, &depth_height))
				{
					std::cout << "Unsupported depth_mode specified in recording: %d" << device_config.depth_mode << std::endl;
				}
				depth_mode_str = depth_modes[i].second.c_str();
				break;
			}
		}
		if (depth_width == 0 || depth_height == 0)
		{
			std::cout << "Unsupported depth_mode specified in recording: %d" << device_config.depth_mode << std::endl;
		}
	}
	k4a_record_add_tag(recording, "K4A_COLOR_MODE", color_mode_str.str().c_str());
	k4a_record_add_tag(recording, "K4A_DEPTH_MODE", depth_mode_str);
	k4a_record_add_tag(recording, "K4A_IR_MODE", device_config.depth_mode == K4A_DEPTH_MODE_PASSIVE_IR ? "PASSIVE" : "ACTIVE");

	if (device_config.color_resolution != K4A_COLOR_RESOLUTION_OFF &&
		device_config.depth_mode != K4A_DEPTH_MODE_OFF)
	{
		std::ostringstream delay_str;
		delay_str << device_config.depth_delay_off_color_usec * 1000;
		k4a_record_add_tag(recording, "K4A_DEPTH_DELAY_NS", delay_str.str().c_str());
	}

	switch (device_config.wired_sync_mode)
	{
	case K4A_WIRED_SYNC_MODE_STANDALONE:
		k4a_record_add_tag(recording, "K4A_WIRED_SYNC_MODE", "STANDALONE");
		break;
	case K4A_WIRED_SYNC_MODE_MASTER:
		k4a_record_add_tag(recording, "K4A_WIRED_SYNC_MODE", "MASTER");
		break;
	case K4A_WIRED_SYNC_MODE_SUBORDINATE:
		k4a_record_add_tag(recording, "K4A_WIRED_SYNC_MODE", "SUBORDINATE");

		std::ostringstream delay_str;
		delay_str << device_config.subordinate_delay_off_master_usec * 1000;
		k4a_record_add_tag(recording, "K4A_SUBORDINATE_DELAY_NS", delay_str.str().c_str());
		break;
	}


	if (device != NULL)
	{
		// Add the firmware version and device serial number to the recording
		k4a_hardware_version_t version_info;
		auto result = k4a_device_get_version(device, &version_info);
		std::ostringstream color_firmware_str;
		color_firmware_str << version_info.rgb.major << "." << version_info.rgb.minor << "."
			<< version_info.rgb.iteration;
		std::ostringstream depth_firmware_str;
		depth_firmware_str << version_info.depth.major << "." << version_info.depth.minor << "."
			<< version_info.depth.iteration;
		k4a_record_add_tag(recording, "K4A_COLOR_FIRMWARE_VERSION", color_firmware_str.str().c_str());
		k4a_record_add_tag(recording, "K4A_DEPTH_FIRMWARE_VERSION", depth_firmware_str.str().c_str());

		char serial_number_buffer[256];
		size_t serial_number_buffer_size = sizeof(serial_number_buffer);
		// If reading the device serial number fails, just log the error and continue. The recording is still valid.
		if (k4a_device_get_serialnum(device, serial_number_buffer, &serial_number_buffer_size) ==
			K4A_BUFFER_RESULT_SUCCEEDED)
		{
			k4a_record_add_tag(recording, "K4A_DEVICE_SERIAL_NUMBER", serial_number_buffer);
		}
	}

	// Add calibration.json to the recording
	size_t calibration_size = 0;
	k4a_buffer_result_t buffer_result = k4a_device_get_raw_calibration(device, NULL, &calibration_size);
	if (buffer_result == K4A_BUFFER_RESULT_TOO_SMALL)
	{
		std::vector<uint8_t> calibration_buffer = std::vector<uint8_t>(calibration_size);
		buffer_result = k4a_device_get_raw_calibration(device, calibration_buffer.data(), &calibration_size);
		if (buffer_result == K4A_BUFFER_RESULT_SUCCEEDED)
		{
			// Remove the null-terminated byte from the file before writing it.
			if (calibration_size > 0 && calibration_buffer[calibration_size - 1] == '\0')
			{
				calibration_size--;
			}
			k4a_record_add_attachment(recording,
				"calibration.json",
				reinterpret_cast<uint8_t*>(calibration_buffer.data()),
				calibration_size);
			k4a_record_add_tag(recording,
				"K4A_CALIBRATION_FILE",
				"calibration.json");
		}
	}
	return 0;
}