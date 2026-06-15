#include <iostream>
#include <fstream>
#include <sstream>
#include <k4a/k4a.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include "k4aimgui_all.h"
#include <vector>
#include "KHR/khrplatform.h"
#include "viewerInputControls.h"
#include "linmath.h"


class ViewerWindow
{
public:
	// ImGui's OpenGL/GLFW bindings use globals that make having multiple windows
	// not work properly, so the ViewerWindow is a singleton.
	static ViewerWindow& Instance() {
		static ViewerWindow viewerWindow;
		return viewerWindow;
	};
	void Initialise(const char* windowTitle, int width, int height) {
		defaultWidth = width;
		defaultHeight = height;

		// Initialise GLFW
		if (!glfwInit()) {
			std::cerr << "Failed to initialize GLFW" << std::endl;
			return;
		}

		glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
		glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
		// Tell GLFW we are using the CORE profile
		// So that means we only have the modern functions
		glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

		window = glfwCreateWindow(defaultWidth, defaultWidth, windowTitle, NULL, NULL);

		// Error check if the window fails to create
		if (window == NULL)
		{
			std::cout << "Failed to create GLFW window" << std::endl;
			glfwTerminate();
		}

		// Introduce the window into the current context
		glfwMakeContextCurrent(window);	
		glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_NORMAL);

		// Initialize GLEW
		glewExperimental = GL_TRUE;
		GLenum err = glewInit();
		if (err != GLEW_OK) {
			std::cerr << "Error: " << glewGetErrorString(err) << std::endl;
			return;
		}
		// Specify the viewport of OpenGL in the Window
		// In this case the viewport goes from x = 0, y = 0, to x = 800, y = 800
		glViewport(0, 0, (float)defaultWidth, (float)defaultWidth);
		// Create Vertex Shader Object and get its reference
		GLuint vertexShader = compileShader(vertexShaderSource, GL_VERTEX_SHADER);
		// Create Fragment Shader Object and get its reference
		GLuint fragmentShader = compileShader(fragmentShaderSource, GL_FRAGMENT_SHADER);

		// Create Shader Program Object and get its reference
		shaderProgram = glCreateProgram();
		// Attach the Vertex and Fragment Shaders to the Shader Program
		glAttachShader(shaderProgram, vertexShader);
		glAttachShader(shaderProgram, fragmentShader);
		// Wrap-up/Link all the shaders together into the Shader Program
		glLinkProgram(shaderProgram);

		// Delete the now useless Vertex and Fragment Shader objects
		glDeleteShader(vertexShader);
		glDeleteShader(fragmentShader);

		// Initialize ImGUI
		IMGUI_CHECKVERSION();
		ImGui::CreateContext();
		ImGuiIO& io = ImGui::GetIO(); (void)io;
		ImGui::StyleColorsDark();
		ImGui_ImplGlfw_InitForOpenGL(window, true);
		ImGui_ImplOpenGL3_Init("#version 330");
		SetupImGuiStyle();

		// Exporting variables to shaders
		glUseProgram(shaderProgram);
		glUniform1f(glGetUniformLocation(shaderProgram, "size"), size);
		glUniform4f(glGetUniformLocation(shaderProgram, "color"), color[0], color[1], color[2], color[3]);

		// Finally compute the initial view matrix
		computeMVP_Matrix();
	};
	bool BeginFrame()
	{
		if (window == nullptr)
		{
			// You need to call ViewerWindow::Initialize first.
			throw std::logic_error("Attempted to use uninitialized window!");
		}

		// glfwWindowShouldClose will start returning true when the user
		// clicks the close button on the title bar.
		if (glfwWindowShouldClose(window))
		{
			return false;
		}

		// Specify the color of the background
		glClearColor(0.07f, 0.13f, 0.17f, 1.0f);
		// Clean the back buffer and assign the new color to it
		glClear(GL_COLOR_BUFFER_BIT);

		// Tell OpenGL a new frame is about to begin
		ImGui_ImplOpenGL3_NewFrame();
		ImGui_ImplGlfw_NewFrame();
		ImGui::NewFrame();

		return true;
	}

	void Render(std::vector<float> points, std::vector<uint8_t> colors, std::vector<std::string> names) {
		const ImVec2 imageStartPos = ImGui::GetCursorScreenPos();

		// Load the buffers
		loadBuffers(points, colors);
		int positionNumberIndices = 3 * points.size();

		// Tell OpenGL which Shader Program we want to use
		glUseProgram(shaderProgram);
		// Set the point size
		glPointSize(size);
		// Bind the VAO so OpenGL knows to use it
		glBindVertexArray(VAO);

		// Only draw the triangle if the ImGUI checkbox is ticked
		if (drawTriangle)
			// Draw the triangle using the GL_TRIANGLES primitive
			glDrawArrays(GL_POINTS, 0, positionNumberIndices);

		// Update view matrix
		linmath::mat4x4 m_view, m_projection;
		mat4x4_identity(m_view);
		mat4x4_identity(m_projection);

		const linmath::vec2 displayDimensions{static_cast<float>(defaultWidth),
										   static_cast<float>(defaultHeight)};
		controller.GetPerspectiveMatrix(m_projection, displayDimensions);
		controller.GetViewMatrix(m_view);
		computeMVP_Matrix(m_projection, m_view);

		// ImGUI window creation
		ImGui::Begin("Controls");
		// Text that appears in the window
		ImGui::Text("Application average %.3f ms/frame (%.1f FPS)",
		1000.0 / float(ImGui::GetIO().Framerate), float(ImGui::GetIO().Framerate));

		for (int i=0; i<names.size(); i++) {
			if (ImGui::TreeNode(names[i].c_str())) {
				// Checkbox that appears in the window
				ImGui::Checkbox("Show point cloud", &drawTriangle);
				// Slider that appears in the window
				ImGui::SliderFloat("Size", &size, 0.5f, 2.0f);
				// Fancy color editor that appears in the window
				ImGui::ColorEdit4("Color", color);
				ImGui::TreePop();
			}
		}

		// Checkbox that appears in the window
		if (ImGui::Checkbox("Orthographic view", &useOrthographic)) {
			controller.toggleProjection(useOrthographic);
		}

		// Reset button
		if (ImGui::Button("Reset", ImVec2(78, 19))) {
			controller.ResetPosition();
		}

		// Ends the window
		ImGui::End();

		// Check for mouse and keyboard events
		processInput(imageStartPos, ImVec2(defaultWidth, defaultHeight));

		// Export variables to shader
		glUseProgram(shaderProgram);
		glUniform1f(glGetUniformLocation(shaderProgram, "size"), size);
		glUniform4f(glGetUniformLocation(shaderProgram, "color"), color[0], color[1], color[2], color[3]);
		unsigned int MatrixID = glGetUniformLocation(shaderProgram, "MVP");
		glUniformMatrix4fv(MatrixID, 1, GL_FALSE, &mvp[0][0]);
	}

	void EndFrame()
	{
		ImGui::Render();
		ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
		glfwSwapBuffers(window);
		glfwPollEvents();
	}

	~ViewerWindow() {
		// Deletes all ImGUI instances
		ImGui_ImplOpenGL3_Shutdown();
		ImGui_ImplGlfw_Shutdown();
		ImGui::DestroyContext();

		// Delete all the objects we've created
		glDeleteVertexArrays(1, &VAO);
		glDeleteBuffers(1, VBO);
		glDeleteProgram(shaderProgram);
		// Delete window before ending the program
		glfwDestroyWindow(window);
		// Terminate GLFW before ending the program
		glfwTerminate();
	};

private:
	// Variables to be changed in the ImGUI window
	bool drawTriangle = true;
	bool useOrthographic = false;
	float size = 1.5f;
	float color[4] = { 0.8f, 0.3f, 0.02f, 1.0f };

	// GLF window and opengl configuration
	int defaultWidth, defaultHeight = 0;
	// Create reference containers for the Vartex Array Object and the Vertex Buffer Object
	GLuint VAO, VBO[2], shaderProgram = GLuint(1);
	GLFWwindow* window;

	// Matrices for visualising the point cloud
	linmath::mat4x4 mvp{};
	linmath::mat4x4 Model{};
	bool isClockwise = false;

	// Controller
	ViewerInputControls controller;

	// Vertex Shader source code
	const char* vertexShaderSource = "#version 330 core\n"
		"layout(location = 0) in vec3 aPos;\n"
		"layout(location = 1) in vec3 acolor;\n"
		"uniform mat4 MVP;\n"
		"out vec3 vertexColor;\n"
		"void main()\n"
		"{\n"
		"   gl_Position = MVP * vec4(aPos.x, aPos.y, aPos.z, 1.0f);\n"
		"   vertexColor = acolor;\n"
		"}\0";

	//Fragment Shader source code
	//const char* fragmentShaderSource = "#version 330 core\n"
	//	"uniform vec4 color;\n"
	//	"out vec4 fs_color;\n"
	//	"void main()\n"
	//	"{\n"
	//	"	fs_color = color;\n"
	//	"}\n\0";

	const char* fragmentShaderSource = "#version 330 core\n"
		"in vec3 vertexColor;\n"
		"out vec4 fs_color;\n"
		"void main()\n"
		"{\n"
		"	fs_color = vec4(vertexColor, 1.0);\n"
		"}\n\0";

	ViewerWindow() = default;

	void processInput(ImVec2 imageStartPos, ImVec2 displayDimensions)
	{
		ImGuiIO& io = ImGui::GetIO();
		bool is_mouse_captured = io.WantCaptureMouse; // Do we need mouse for imgui?
		bool is_keyboard_captured = io.WantCaptureKeyboard;	// Do we need keyboard for imgui?

		// If the mouse is not in any of the imgui widgets
		if (!(is_mouse_captured || is_keyboard_captured)) {
			controller.ProcessMouseScroll(io.MouseWheel);
			MouseMovementType movementType = MouseMovementType::None;

			bool mouseDown = false;
			ImVec2 mouseDownPos(-1.f, -1.f);
			if (io.MouseDown[GLFW_MOUSE_BUTTON_1] && io.KeyShift) // Panning with 'shift' key pressed
			{
				mouseDownPos = io.MouseClickedPos[GLFW_MOUSE_BUTTON_1];
				movementType = MouseMovementType::Pan;
				mouseDown = true;
			}
			else if (io.MouseDown[GLFW_MOUSE_BUTTON_1])
			{
				mouseDownPos = io.MouseClickedPos[GLFW_MOUSE_BUTTON_1];
				movementType = MouseMovementType::Rotation;
				mouseDown = true;
			}
			else if (io.MouseDown[GLFW_MOUSE_BUTTON_2])
			{
				mouseDownPos = io.MouseClickedPos[GLFW_MOUSE_BUTTON_2];
				movementType = MouseMovementType::Translation;
				mouseDown = true;
			}

			if (mouseDown)
			{
				// Normalize to the image start coordinates
				//
				mouseDownPos.x -= imageStartPos.x;
				mouseDownPos.y -= imageStartPos.y;

				const linmath::vec2 mousePos{ io.MousePos.x - imageStartPos.x, io.MousePos.y - imageStartPos.y };

				// Only count drags if they originated on the image
				//
				if (mouseDownPos.x >= 0.f && mouseDownPos.x <= displayDimensions.x && mouseDownPos.y >= 0.f &&
					mouseDownPos.y <= displayDimensions.y)
				{
					const linmath::vec2 dimensions{ displayDimensions.x, displayDimensions.y };
					const linmath::vec2 mouseDelta{ io.MouseDelta.x, io.MouseDelta.y };
					controller.ProcessMouseMovement(dimensions, mousePos, mouseDelta, movementType);
				}
			}
		}
	}
	/* Compute the model view matrix projection Matrix */
	void computeMVP_Matrix()
	{
		auto projection = glm::perspective(glm::radians(90.f), (float)defaultWidth / defaultHeight, 0.1f, 150.f);
		auto view = glm::lookAt(
			glm::vec3(1.5f, 1.5f, 1.f), // Camera is at (4,3,3), in World Space
			glm::vec3(0, 0, 0), // and looks at the origin
			glm::vec3(0, 1, 0)  // Head is up (set to 0,-1,0 to look upside-down)
		);

		auto MVP = projection * view;
		for (int i = 0; i < 4; i++) {
			for (int j = 0; j < 4; j++) {
				mvp[i][j] = MVP[i][j];
			}
		}
	}

	/* Compute the model view matrix projection Matrix given view and projection matrix */
	void computeMVP_Matrix(mat4x4 m_projection, mat4x4 m_view)
	{
		glm::mat4 projection(1);
		glm::mat4 view(1);
		
		// Copy matrices
		for (int i = 0; i < 4; i++) {
			for (int j = 0; j < 4; j++) {
				projection[i][j] = m_projection[i][j];
				view[i][j] = m_view[i][j];
			}
		}

		// Update mvp
		auto MVP = projection * view;
		for (int i = 0; i < 4; i++) {
			for (int j = 0; j < 4; j++) {
				mvp[i][j] = MVP[i][j];
			}
		}
	}

	/* Prepare the OpenGL buffers, by binding data and attribing pointers */
	void loadBuffers(const std::vector<float>& vertex_position_data, const std::vector<uint8_t>& color_data) {
		if (VAO == 0)
		{
			// Generate the VAO and VBO with 2 objects
			glGenVertexArrays(1, &VAO);
			glGenBuffers(2, VBO);
		}

		// Make the VAO the current Vertex Array Object by binding it
		glBindVertexArray(VAO);

		// Bind the VBO for vertex positions
		glBindBuffer(GL_ARRAY_BUFFER, VBO[0]);
		// Introduce the vertices into the VBO
		glBufferData(GL_ARRAY_BUFFER, vertex_position_data.size() * sizeof(vertex_position_data[0]), &vertex_position_data[0], GL_STATIC_DRAW);
		// Configure the Vertex Attribute so that OpenGL knows how to read the VBO
		glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
		// Enable the Vertex Attribute so that OpenGL knows to use it
		glEnableVertexAttribArray(0);

		// Bind the VBO for color data
		glBindBuffer(GL_ARRAY_BUFFER, VBO[1]);
		// Introduce the colors into the VBO
		glBufferData(GL_ARRAY_BUFFER, color_data.size() * sizeof(color_data[0]), &color_data[0], GL_STATIC_DRAW);
		// Configure the Vertex Attribute so that OpenGL knows how to read the VBO for colors
		glVertexAttribPointer(1, 3, GL_UNSIGNED_BYTE, GL_TRUE, 3 * sizeof(uint8_t), (void*)0);
		// Enable the Vertex Attribute so that OpenGL knows to use it
		glEnableVertexAttribArray(1);

		// Bind both the VBO and VAO to 0 so that we don't accidentally modify the VAO and VBO we created
		glBindBuffer(GL_ARRAY_BUFFER, 0);
		glBindVertexArray(0);
	}

	// Utilities
	void SetupImGuiStyle()
	{
		// Comfy style by Giuseppe from ImThemes
		ImGuiStyle& style = ImGui::GetStyle();

		style.Alpha = 1.0f;
		style.DisabledAlpha = 0.1000000014901161f;
		style.WindowPadding = ImVec2(8.0f, 8.0f);
		style.WindowRounding = 10.0f;
		style.WindowBorderSize = 0.0f;
		style.WindowMinSize = ImVec2(30.0f, 30.0f);
		style.WindowTitleAlign = ImVec2(0.5f, 0.5f);
		style.WindowMenuButtonPosition = ImGuiDir_Right;
		style.ChildRounding = 5.0f;
		style.ChildBorderSize = 1.0f;
		style.PopupRounding = 10.0f;
		style.PopupBorderSize = 0.0f;
		style.FramePadding = ImVec2(5.0f, 3.5f);
		style.FrameRounding = 5.0f;
		style.FrameBorderSize = 0.0f;
		style.ItemSpacing = ImVec2(5.0f, 4.0f);
		style.ItemInnerSpacing = ImVec2(5.0f, 5.0f);
		style.CellPadding = ImVec2(4.0f, 2.0f);
		style.IndentSpacing = 5.0f;
		style.ColumnsMinSpacing = 5.0f;
		style.ScrollbarSize = 15.0f;
		style.ScrollbarRounding = 9.0f;
		style.GrabMinSize = 15.0f;
		style.GrabRounding = 5.0f;
		style.TabRounding = 5.0f;
		style.TabBorderSize = 0.0f;
		style.TabMinWidthForCloseButton = 0.0f;
		style.ColorButtonPosition = ImGuiDir_Right;
		style.ButtonTextAlign = ImVec2(0.5f, 0.5f);
		style.SelectableTextAlign = ImVec2(0.0f, 0.0f);

		style.Colors[ImGuiCol_Text] = ImVec4(1.0f, 1.0f, 1.0f, 1.0f);
		style.Colors[ImGuiCol_TextDisabled] = ImVec4(1.0f, 1.0f, 1.0f, 0.3605149984359741f);
		style.Colors[ImGuiCol_WindowBg] = ImVec4(0.09803921729326248f, 0.09803921729326248f, 0.09803921729326248f, 1.0f);
		style.Colors[ImGuiCol_ChildBg] = ImVec4(1.0f, 0.0f, 0.0f, 0.0f);
		style.Colors[ImGuiCol_PopupBg] = ImVec4(0.09803921729326248f, 0.09803921729326248f, 0.09803921729326248f, 1.0f);
		style.Colors[ImGuiCol_Border] = ImVec4(0.4235294163227081f, 0.3803921639919281f, 0.572549045085907f, 0.54935622215271f);
		style.Colors[ImGuiCol_BorderShadow] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
		style.Colors[ImGuiCol_FrameBg] = ImVec4(0.1568627506494522f, 0.1568627506494522f, 0.1568627506494522f, 1.0f);
		style.Colors[ImGuiCol_FrameBgHovered] = ImVec4(0.3803921639919281f, 0.4235294163227081f, 0.572549045085907f, 0.5490196347236633f);
		style.Colors[ImGuiCol_FrameBgActive] = ImVec4(0.6196078658103943f, 0.5764706134796143f, 0.7686274647712708f, 0.5490196347236633f);
		style.Colors[ImGuiCol_TitleBg] = ImVec4(0.09803921729326248f, 0.09803921729326248f, 0.09803921729326248f, 1.0f);
		style.Colors[ImGuiCol_TitleBgActive] = ImVec4(0.09803921729326248f, 0.09803921729326248f, 0.09803921729326248f, 1.0f);
		style.Colors[ImGuiCol_TitleBgCollapsed] = ImVec4(0.2588235437870026f, 0.2588235437870026f, 0.2588235437870026f, 0.0f);
		style.Colors[ImGuiCol_MenuBarBg] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
		style.Colors[ImGuiCol_ScrollbarBg] = ImVec4(0.1568627506494522f, 0.1568627506494522f, 0.1568627506494522f, 0.0f);
		style.Colors[ImGuiCol_ScrollbarGrab] = ImVec4(0.1568627506494522f, 0.1568627506494522f, 0.1568627506494522f, 1.0f);
		style.Colors[ImGuiCol_ScrollbarGrabHovered] = ImVec4(0.2352941185235977f, 0.2352941185235977f, 0.2352941185235977f, 1.0f);
		style.Colors[ImGuiCol_ScrollbarGrabActive] = ImVec4(0.294117659330368f, 0.294117659330368f, 0.294117659330368f, 1.0f);
		style.Colors[ImGuiCol_CheckMark] = ImVec4(0.294117659330368f, 0.294117659330368f, 0.294117659330368f, 1.0f);
		style.Colors[ImGuiCol_SliderGrab] = ImVec4(0.6196078658103943f, 0.5764706134796143f, 0.7686274647712708f, 0.5490196347236633f);
		style.Colors[ImGuiCol_SliderGrabActive] = ImVec4(0.8156862854957581f, 0.772549033164978f, 0.9647058844566345f, 0.5490196347236633f);
		style.Colors[ImGuiCol_Button] = ImVec4(0.6196078658103943f, 0.5764706134796143f, 0.7686274647712708f, 0.5490196347236633f);
		style.Colors[ImGuiCol_ButtonHovered] = ImVec4(0.7372549176216125f, 0.6941176652908325f, 0.886274516582489f, 0.5490196347236633f);
		style.Colors[ImGuiCol_ButtonActive] = ImVec4(0.8156862854957581f, 0.772549033164978f, 0.9647058844566345f, 0.5490196347236633f);
		style.Colors[ImGuiCol_Header] = ImVec4(0.6196078658103943f, 0.5764706134796143f, 0.7686274647712708f, 0.5490196347236633f);
		style.Colors[ImGuiCol_HeaderHovered] = ImVec4(0.7372549176216125f, 0.6941176652908325f, 0.886274516582489f, 0.5490196347236633f);
		style.Colors[ImGuiCol_HeaderActive] = ImVec4(0.8156862854957581f, 0.772549033164978f, 0.9647058844566345f, 0.5490196347236633f);
		style.Colors[ImGuiCol_Separator] = ImVec4(0.6196078658103943f, 0.5764706134796143f, 0.7686274647712708f, 0.5490196347236633f);
		style.Colors[ImGuiCol_SeparatorHovered] = ImVec4(0.7372549176216125f, 0.6941176652908325f, 0.886274516582489f, 0.5490196347236633f);
		style.Colors[ImGuiCol_SeparatorActive] = ImVec4(0.8156862854957581f, 0.772549033164978f, 0.9647058844566345f, 0.5490196347236633f);
		style.Colors[ImGuiCol_ResizeGrip] = ImVec4(0.6196078658103943f, 0.5764706134796143f, 0.7686274647712708f, 0.5490196347236633f);
		style.Colors[ImGuiCol_ResizeGripHovered] = ImVec4(0.7372549176216125f, 0.6941176652908325f, 0.886274516582489f, 0.5490196347236633f);
		style.Colors[ImGuiCol_ResizeGripActive] = ImVec4(0.8156862854957581f, 0.772549033164978f, 0.9647058844566345f, 0.5490196347236633f);
		style.Colors[ImGuiCol_Tab] = ImVec4(0.6196078658103943f, 0.5764706134796143f, 0.7686274647712708f, 0.5490196347236633f);
		style.Colors[ImGuiCol_TabHovered] = ImVec4(0.7372549176216125f, 0.6941176652908325f, 0.886274516582489f, 0.5490196347236633f);
		style.Colors[ImGuiCol_TabActive] = ImVec4(0.8156862854957581f, 0.772549033164978f, 0.9647058844566345f, 0.5490196347236633f);
		style.Colors[ImGuiCol_TabUnfocused] = ImVec4(0.0f, 0.4509803950786591f, 1.0f, 0.0f);
		style.Colors[ImGuiCol_TabUnfocusedActive] = ImVec4(0.1333333402872086f, 0.2588235437870026f, 0.4235294163227081f, 0.0f);
		style.Colors[ImGuiCol_PlotLines] = ImVec4(0.294117659330368f, 0.294117659330368f, 0.294117659330368f, 1.0f);
		style.Colors[ImGuiCol_PlotLinesHovered] = ImVec4(0.7372549176216125f, 0.6941176652908325f, 0.886274516582489f, 0.5490196347236633f);
		style.Colors[ImGuiCol_PlotHistogram] = ImVec4(0.6196078658103943f, 0.5764706134796143f, 0.7686274647712708f, 0.5490196347236633f);
		style.Colors[ImGuiCol_PlotHistogramHovered] = ImVec4(0.7372549176216125f, 0.6941176652908325f, 0.886274516582489f, 0.5490196347236633f);
		style.Colors[ImGuiCol_TableHeaderBg] = ImVec4(0.1882352977991104f, 0.1882352977991104f, 0.2000000029802322f, 1.0f);
		style.Colors[ImGuiCol_TableBorderStrong] = ImVec4(0.4235294163227081f, 0.3803921639919281f, 0.572549045085907f, 0.5490196347236633f);
		style.Colors[ImGuiCol_TableBorderLight] = ImVec4(0.4235294163227081f, 0.3803921639919281f, 0.572549045085907f, 0.2918455004692078f);
		style.Colors[ImGuiCol_TableRowBg] = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
		style.Colors[ImGuiCol_TableRowBgAlt] = ImVec4(1.0f, 1.0f, 1.0f, 0.03433477878570557f);
		style.Colors[ImGuiCol_TextSelectedBg] = ImVec4(0.7372549176216125f, 0.6941176652908325f, 0.886274516582489f, 0.5490196347236633f);
		style.Colors[ImGuiCol_DragDropTarget] = ImVec4(1.0f, 1.0f, 0.0f, 0.8999999761581421f);
		style.Colors[ImGuiCol_NavHighlight] = ImVec4(0.0f, 0.0f, 0.0f, 1.0f);
		style.Colors[ImGuiCol_NavWindowingHighlight] = ImVec4(1.0f, 1.0f, 1.0f, 0.699999988079071f);
		style.Colors[ImGuiCol_NavWindowingDimBg] = ImVec4(0.800000011920929f, 0.800000011920929f, 0.800000011920929f, 0.2000000029802322f);
		style.Colors[ImGuiCol_ModalWindowDimBg] = ImVec4(0.800000011920929f, 0.800000011920929f, 0.800000011920929f, 0.3499999940395355f);
	}
	GLuint compileShader(const char* shaderCodeCStr, GLenum shaderType) {
		GLuint shader = glCreateShader(shaderType);
		glShaderSource(shader, 1, &shaderCodeCStr, NULL);
		glCompileShader(shader);

		int success;
		char infoLog[512];
		glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
		if (!success) {
			glGetShaderInfoLog(shader, 512, NULL, infoLog);
			std::cerr << "ERROR::SHADER::COMPILATION_FAILED\n" << infoLog << std::endl;
			throw std::runtime_error("Shader compilation failed");
		}

		return shader;
	}
};