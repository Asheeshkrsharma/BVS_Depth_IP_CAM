////#pragma comment(lib, "rerun_sdk.lib")
////#pragma comment(lib, "arrow.lib")
////#pragma comment(lib, "rerun_c__win_x64.lib")
//#include <rerun.hpp>
//#include <iostream>
//#include <fstream>
//#include <sstream>
//#include <vector>
//#include <Eigen/Core>
//#include <Eigen/Dense>
//
//using namespace rerun;
//class ViewerWindowRerun
//{
//public:
//	static ViewerWindowRerun& Instance() {
//		static ViewerWindowRerun viewerWindow;
//		return viewerWindow;
//	};
//	void Initialise(const char* windowTitle, int width, int height) {
//		//std::cout << "Rerun SDK Version: " << rerun::version_string() << std::endl;
//		//const auto rec = RecordingStream(windowTitle);
//		//rec.spawn().exit_on_failure();
//	};
//	bool BeginFrame()
//	{
//		return true;
//	}
//
//	void Render(std::vector<float> points, std::vector<uint8_t> colors, std::vector<std::string> names) {
//	}
//
//	void EndFrame()
//	{
//	}
//
//	~ViewerWindowRerun() {
//	};
//
//private:
//	// Variables to be changed in the ImGUI window
//	bool drawTriangle = true;
//	bool useOrthographic = false;
//	float size = 1.5f;
//	float color[4] = { 0.8f, 0.3f, 0.02f, 1.0f };
//
//	// GLF window and opengl configuration
//	int defaultWidth, defaultHeight = 0;
//};