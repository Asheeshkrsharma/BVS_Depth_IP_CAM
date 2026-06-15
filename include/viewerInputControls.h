#define GLM_ENABLE_EXPERIMENTAL

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <vector>
#include <glm/gtx/string_cast.hpp>
#include "linmath.h"


constexpr float MinZoom = 1.0f;
constexpr float MaxZoom = 120.0f;
constexpr float DefaultZoom = 65.0f;
constexpr float ZoomSensitivity = 3.f;
constexpr float TranslationSensitivity = 0.01f;
constexpr float PanSensitivity = 0.01f;
constexpr float M_PI = 3.14159265358979323846264338327950288;

// The type of movement that a mouse movement should be interpreted as (if any)
//
enum class MouseMovementType
{
    None,
    Rotation,
    Translation,
    Pan
};

using namespace linmath;

inline float Radians(const float angle)
{
    constexpr float pi = 3.14159265358979323846f;
    return angle / 180.f * pi;
}

class ViewerInputControls
{
public:
	ViewerInputControls() : m_zoom(DefaultZoom)
    {
        ResetPosition();
    }

    // Returns the view matrix calculated using an arcball camera
    //
    void GetViewMatrix(linmath::mat4x4 viewMatrix) {
        mat4x4_identity(viewMatrix);

        // Move the center of the point cloud to (0, 0, 0) so we can rotate it
        //
        mat4x4 pointCloudMidpointTranslation;
        mat4x4_translate(pointCloudMidpointTranslation,
            PointCloudMidpoint[0],
            PointCloudMidpoint[1],
            PointCloudMidpoint[2]);

        // Move the point cloud to a point in front of the field of view
        //
        mat4x4 pointCloudFinalTranslation;
        mat4x4_translate(pointCloudFinalTranslation,
            m_pointCloudPosition[0],
            m_pointCloudPosition[1],
            m_pointCloudPosition[2]);

        // Rotate 180 degrees about the Y axis so the scene starts out facing toward the user
        //
        quat rotateQuat;
        vec3 rotateAxis{ 0.f, 1.f, 0.f };
        mat4x4 rotateMatrix;
        quat_rotate(rotateQuat, Radians(180), rotateAxis);
        mat4x4_from_quat(rotateMatrix, rotateQuat);

        // Multiplication order is reversed because we're moving the scene, not the camera
        //

        // Move the point cloud into the field of view
        //
        MatrixMultiply(viewMatrix, viewMatrix, pointCloudFinalTranslation);

        // Set up the point cloud
        //
        MatrixMultiply(viewMatrix, viewMatrix, m_userRotations);
        MatrixMultiply(viewMatrix, viewMatrix, rotateMatrix);
        MatrixMultiply(viewMatrix, viewMatrix, pointCloudMidpointTranslation);
    }

    // Gets a matrix representing the perspective transformation
    //
    void GetPerspectiveMatrix(linmath::mat4x4 perspectiveMatrix, const linmath::vec2 renderDimensions) const {
        if (useOrthographic) {
            //GetOrthographicMatrix(perspectiveMatrix, renderDimensions);
            float scale = Radians(m_zoom) * 0.1f; // Adjust scale factor based on zoom level
            float left = -renderDimensions[0] / 2.0f * scale;
            float right = renderDimensions[0] / 2.0f * scale;
            float bottom = -renderDimensions[1] / 2.0f * scale;
            float top = renderDimensions[1] / 2.0f * scale;
            mat4x4_ortho(perspectiveMatrix, left, right, bottom, top, -50.f, 50.f);
        }
        else {
            mat4x4_perspective(perspectiveMatrix, Radians(m_zoom), renderDimensions[0] / renderDimensions[1], 0.1f, 100.f);
        }
    }

    void toggleProjection(bool value) {
        useOrthographic = value;
    }

    // Processes input received from a mouse input system.
    // Mouse position is relative to the start of the point cloud display, not the window.
    //
    void ProcessMouseMovement(const linmath::vec2 displayDimensions,
        const linmath::vec2 mousePos,
        const linmath::vec2 mouseDelta,
        MouseMovementType movementType) {
        if (movementType == MouseMovementType::Rotation)
        {
            vec2 lastMousePos;
            vec2_copy(lastMousePos, mousePos);
            vec2_sub(lastMousePos, mousePos, mouseDelta);

            quat newRotationQuat;
            GetArcballRotation(newRotationQuat, displayDimensions, lastMousePos, mousePos);

            mat4x4 newRotationMtx;
            mat4x4_from_quat(newRotationMtx, newRotationQuat);
            
            MatrixMultiply(m_userRotations, newRotationMtx, m_userRotations);
        }
        else if (movementType == MouseMovementType::Translation)
        {
            m_pointCloudPosition[0] += mouseDelta[0] * TranslationSensitivity;
            m_pointCloudPosition[1] += mouseDelta[1] * TranslationSensitivity;
        } else if (movementType == MouseMovementType::Pan) {
            // Calculate the pan offsets
            float offsetX = mouseDelta[0] * PanSensitivity;
            float offsetY = mouseDelta[1] * PanSensitivity;

            // Update the point cloud position for panning
            m_pointCloudPosition[0] += offsetX;
            m_pointCloudPosition[1] -= offsetY; // Usually, Y-axis panning is inverted
        }
    }

    // Processes input received from a mouse scroll-wheel event. Only requires input on the vertical wheel-axis
    //
    void ProcessMouseScroll(float yoffset) {
        if (m_zoom >= MinZoom && m_zoom <= MaxZoom)
        {
            m_zoom -= yoffset * ZoomSensitivity;
            m_zoom = std::min(MaxZoom, std::max(MinZoom, m_zoom));
        }
    }

    // Reset camera view back to default position
    //
    void ResetPosition() {
        vec3_copy(m_pointCloudPosition, DefaultPointCloudPosition);
        m_zoom = DefaultZoom;
        mat4x4_identity(m_userRotations);
    }

private:
    bool useOrthographic = false;
    float m_zoom;
    linmath::mat4x4 m_userRotations;
    linmath::vec3 m_pointCloudPosition;

    // Version of mat4x4_mul that doesn't modify its non-result inputs (i.e. a, b)
    //
    void MatrixMultiply(mat4x4 out, mat4x4 a, mat4x4 b)
    {
        mat4x4 atmp;
        mat4x4 btmp;
        mat4x4_dup(atmp, a);
        mat4x4_dup(btmp, b);
        mat4x4_mul(out, a, b);
    }

    // Default point cloud position, chosen such that the entire point cloud
    // should be in the field of view
    //
    const vec3 DefaultPointCloudPosition{ 0.f, 0.f, -8.0f };

    // Approximate midpoint of a point cloud.  We need to translate
    // the point cloud by this much before we start applying rotations to the
    // point cloud in order to to get the rotation to be around the point
    // cloud's midpoint instead of its origin.
    //
    const vec3 PointCloudMidpoint{ 0.f, 1.f, -3.0f };

    // Map XY coordinates to a virtual sphere, which we use for rotation calculations
    //
    void MapToArcball(vec3 out, const vec2 displayDimensions, const vec2 mousePos)
    {
        // Scale coords to (-1, 1) to simplify some of the math
        //
        vec2 scaledMousePos;
        for (int i = 0; i < 2; ++i)
        {
            scaledMousePos[i] = mousePos[i] * (1.0f / ((displayDimensions[i] - 1.0f) * 0.5f)) - 1.0f;
        }

        float lenSquared = scaledMousePos[0] * scaledMousePos[0] + scaledMousePos[1] * scaledMousePos[1];

        // If the point is 'outside' our virtual sphere, we need to normalize to the sphere
        // This works because our sphere is of radius 1
        //
        if (lenSquared > 1.f)
        {
            const float normalizationFactor = 1.f / std::sqrt(lenSquared);

            // Return a point on the edge of the sphere
            //
            out[0] = scaledMousePos[0] * normalizationFactor;
            out[1] = scaledMousePos[1] * normalizationFactor;
            out[2] = 0.f;
        }
        else
        {
            // Return a point inside the sphere
            //
            out[0] = scaledMousePos[0];
            out[1] = scaledMousePos[1];
            out[2] = std::sqrt(1.f - lenSquared);
        }
    }

    // Imagine a virtual sphere of displayDimensions size were drawn on the screen.
    // Returns a quaternion representing the rotation that sphere would undergo if you took the point
    // on that sphere at startPos and rotated it to endPos (i.e. an "arcball" camera).
    //
    void GetArcballRotation(quat rotation, const vec2 displayDimensions, const vec2 startPos, const vec2 endPos)
    {
        vec3 startVector;
        MapToArcball(startVector, displayDimensions, startPos);

        vec3 endVector;
        MapToArcball(endVector, displayDimensions, endPos);

        vec3 cross;
        vec3_mul_cross(cross, startVector, endVector);

        constexpr float epsilon = 0.001f;
        if (vec3_len(cross) < epsilon)
        {
            // Smooth out floating point error if the user didn't move the mouse
            // enough that it should register
            //
            quat_identity(rotation);
        }
        else
        {
            // The first 3 elements of the quaternion are the unit vector perpendicular
            // to the rotation (i.e. the cross product); the last element is the magnitude
            // of the rotation
            //
            vec3_copy(rotation, cross);
            vec3_norm(cross, cross);
            rotation[3] = vec3_mul_inner(startVector, endVector);
        }
    }
};
