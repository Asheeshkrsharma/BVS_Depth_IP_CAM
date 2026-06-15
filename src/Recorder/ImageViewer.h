
#pragma once
#include <vector>
#include "types.h"
#include "k4adepthpixelcolorizer.h"
#include "k4apixel.h"
#include "k4astaticimageproperties.h"
#include "viewerwindow.h"
#include <iostream>
#include <glm/glm.hpp>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <Eigen/Dense>
#include <open3d/geometry/PointCloud.h>
//#include "rerunInterface.h"

// Template function to flatten a vector of Eigen vectors
template <typename T, typename VectorType>
std::vector<T> flatten(const std::vector<VectorType>& points, bool isColor) {
    std::vector<T> flattened_points;
    flattened_points.reserve(points.size() * points[0].size()); // Reserve enough space

    if (isColor) {
        for (const auto& point : points) {
            for (int i = 0; i < point.size(); ++i) {
                flattened_points.push_back(static_cast<T>(255. * point[i]));
            }
        }
    } else {
        for (const auto& point : points) {
            for (int i = 0; i < point.size(); ++i) {
                flattened_points.push_back(static_cast<T>(point[i]));
            }
        }
    }
    return flattened_points;
}

class ImageViewer {
private:
    std::vector<viewer::BgraPixel> depthTextureBuffer;
    std::vector<viewer::BgraPixel> colorTextureBuffer;
    ViewerWindow *window;
    //ViewerWindowRerun* window_rerun;
    k4a_depth_mode_t depth_mode;
    std::pair<int, int> depthDim, colorDim;
    int numDevices;

    void ColorizeDepthImage(const uint8_t* depthImage,
        viewer::DepthPixelVisualizationFunction visualizationFn,
        std::pair<uint16_t, uint16_t> expectedValueRange,
        std::vector<viewer::BgraPixel>& buffer,
        int offsetX, int offsetY, int fullWidth)
    {
        const int width = depthDim.first;
        const int height = depthDim.second;
        const uint16_t* depthData = reinterpret_cast<const uint16_t*>(depthImage);
        for (int h = 0; h < height; ++h) {
            for (int w = 0; w < width; ++w) {
                const size_t currentPixel = static_cast<size_t>(h * width + w);
                const size_t bufferPixel = static_cast<size_t>((h + offsetY) * fullWidth + (w + offsetX));
                buffer[bufferPixel] = visualizationFn(depthData[currentPixel],
                    expectedValueRange.first,
                    expectedValueRange.second);
            }
        }
    }

public:
    bool isOpen = true;
    ImageViewer() = default;
    ImageViewer(int width, int height, int deviceCount, int is3D, k4a_depth_mode_t depthMode, k4a_color_resolution_t resolution) {
        isOpen = true;
        numDevices = deviceCount;
        //window_rerun = &ViewerWindowRerun::Instance();
        //window = &ViewerWindow::Instance();
        //window_rerun->Initialise("BVSRecorder", 1140, 900);
        //window->Initialise("Renderer", 1440, 900);
        depthDim = viewer::GetDepthDimensions(depthMode);
        colorDim = viewer::GetColorDimensions(resolution);

        int totalDepthHeight = depthDim.second * numDevices;
        int totalColorHeight = colorDim.second * numDevices;

        depthTextureBuffer.resize(depthDim.first * totalDepthHeight);
        colorTextureBuffer.resize(colorDim.first * totalColorHeight);

        depth_mode = depthMode;
    }

    void draw(std::pair<std::vector<uint8_t*>, std::vector<uint8_t*>> imageFrame, std::vector<std::string> names, std::vector<std::shared_ptr
        <open3d::geometry::PointCloud>> pcdO3d) {
        isOpen = window->BeginFrame();

        // Prepare to flatten point cloud data
        std::vector<float> pointCloudVertices;
        std::vector<uint8_t> pointCloudColors;

        // Method 3:
        size_t totalPoints = 0;
        for (const auto& pcd : pcdO3d) {
            totalPoints += pcd->points_.size();
        }

        pointCloudVertices.reserve(totalPoints * 3);  // 3 floats per point
        pointCloudColors.reserve(totalPoints * 3);    // 3 uint8_t per color (RGB)

        for (const auto& pcd : pcdO3d) {
            for (const auto& point : pcd->points_) {
                pointCloudVertices.push_back(point.x());
                pointCloudVertices.push_back(point.y());
                pointCloudVertices.push_back(point.z());
            }
            for (const auto& color : pcd->colors_) {
                pointCloudColors.push_back(static_cast<uint8_t>(color.x() * 255));
                pointCloudColors.push_back(static_cast<uint8_t>(color.y() * 255));
                pointCloudColors.push_back(static_cast<uint8_t>(color.z() * 255));
            }
        }

        window->Render(pointCloudVertices, pointCloudColors, names);
        window->EndFrame();
    }

    ~ImageViewer() {}
};
