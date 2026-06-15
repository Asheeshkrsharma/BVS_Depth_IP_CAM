import cv2
import numpy
import os
import matplotlib.pyplot as plt
from pathlib import Path
import json
import open3d
import pandas
import random

# Create a class to store a body
class Body:
    def __init__(self, body):
        if body == None:
            self.joint_positions = None
            self.joint_positions_2D = None
            self.joint_positions_2D_distorted = None
            self.joint_confidences = None
            return
        self.joint_orientations = numpy.array(body["joint_orientations"])
        self.joint_positions = numpy.array(body["joint_positions"])
        self.joint_positions_2D = numpy.array(body["joint_positions_2D"])
        self.joint_positions_2D_distorted = numpy.array(
            body["joint_positions_2D_distorted"]
        )
        self.joint_confidences = numpy.array(body["joint_confidences"]).squeeze()

    #  Representation of the class
    def __repr__(self):
        return str(self.__dict__)


# Create a class to store a frame
class Frame:
    def __init__(self, frame):
        self.color_file = frame["color_file"]
        self.depth_file = frame["depth_file"]
        self.num_bodies = frame["num_bodies"]
        self.timestamp_usec = frame["timestamp_usec"]
        # for body in frame["bodies"]:
        if len(frame["bodies"]) == 0:
            self.body = Body(None)
        else:
            self.body = Body(frame["bodies"][-1])

    #  Representation of the class
    def __repr__(self):
        return str(self.__dict__)


class Intrinsic:
    def __init__(self, intrinsic):
        self.codx = intrinsic["codx"]
        self.cody = intrinsic["cody"]
        self.cx = intrinsic["cx"]
        self.cy = intrinsic["cy"]
        self.fx = intrinsic["fx"]
        self.fy = intrinsic["fy"]
        self.height = intrinsic["height"]
        self.k1 = intrinsic["k1"]
        self.k2 = intrinsic["k2"]
        self.k3 = intrinsic["k3"]
        self.k4 = intrinsic["k4"]
        self.k5 = intrinsic["k5"]
        self.k6 = intrinsic["k6"]
        self.metricradius = intrinsic["metricradius"]
        self.p1 = intrinsic["p1"]
        self.p2 = intrinsic["p2"]
        self.parameter_count = intrinsic["parameter_count"]
        self.type = intrinsic["type"]
        self.width = intrinsic["width"]

    def __str__(self):
        # create a intrinsic matrix
        intrinsic = (
            f"\n{numpy.mat([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1]])}"
        )
        # create a distortion matrix
        distortion = f"\n{self.k1} {self.k2} {self.p1} {self.p2} {self.k3} {self.k4} {self.k5} {self.k6} {self.metricradius}"
        # create a resolution matrix
        resolution = f"{self.width} {self.height}"
        # Misc parameters
        misc = f"{self.codx} {self.cody} {self.parameter_count} {self.type}"
        return f"{intrinsic}\nDistorion: {distortion},\n Resolution: {resolution},\n Misc: {misc}"

    def getDistortionCoeffs(self):
        return numpy.array([self.k1, self.k2, self.p1, self.p2, self.k3, self.k4, self.k5, self.k6], dtype=numpy.float32)

    def getIntrinsicMatrix(self):
        return numpy.mat([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1]])

    def getDistortionMatrixOpen3D(self):
        return open3d.camera.PinholeCameraIntrinsic(
            width=self.width,
            height=self.height,
            fx=self.fx,
            fy=self.fy,
            cx=self.cx,
            cy=self.cy,
        )

    # Representation of the class
    def __repr__(self):
        return self.__str__()

# Class to store and parse the camera data
class Camera:
    def __init__(self, jsonPath):
        self.path = os.path.dirname(jsonPath)
        with open(jsonPath) as f:
            self.data = json.load(f)
            # Sort the frames by timestamp
            self.data["frames"].sort(
                key=lambda x: int(x["timestamp_usec"]), reverse=False
            )
        self.frames = self.data["frames"]
        self.charucoBboxes = [None] * len(self.frames)

        self.intrinsicColor = Intrinsic(self.data["intrinsicColor"])
        self.intrinsicDepth = Intrinsic(self.data["intrinsicDepth"])
        self.joint_names = self.data["joint_names"]
        self.k4abt_sdk_version = self.data["k4abt_sdk_version"]
        self.source_file = self.data["source_file"]
        self.num_frames = len(self.frames)
        self.frames = [Frame(frame) for frame in self.frames]
        self.timestamps = [frame.timestamp_usec for frame in self.frames]
        self.colorFiles = [
            str(
                Path(self.path, "color", os.path.basename(frame.color_file))
                .resolve()
                .absolute().as_posix()
            )
            for frame in self.frames
        ]
        self.depthFiles = [
            str(
                Path(self.path, "depth", os.path.basename(frame.depth_file))
                .resolve()
                .absolute().as_posix()
            )
            for frame in self.frames
        ]
        self.bodies = [frame.body for frame in self.frames]
        self.bodyConfidence = [body.joint_confidences for body in self.bodies]

    def __str__(self):
        return f"Intrinsic Color: {self.intrinsicColor}\nIntrinsic Depth: {self.intrinsicDepth}\nJoint Names: {self.joint_names}\nK4ABT SDK Version: {self.k4abt_sdk_version}\nSource File: {self.source_file}\nNumber of Frames: {self.num_frames}"

    def getBody(self, index):
        return self.bodies[index]
        
    # Get position of a joints in 2D
    def getJoint2D(self, index):
        return self.bodies[index].joint_positions_2D

    def getJoint2DDistorted(self, index):
        return self.bodies[index].joint_positions_2D_distorted

    # Get position of a joints in 3D
    def getJoint3D(self, index):
        return self.bodies[index].joint_positions

    def getJointConfidence(self, index):
        return self.bodyConfidence[index]

    # Get color and depth image pair
    def getImages(self, index):
        color = cv2.imread(self.colorFiles[index])
        color = cv2.cvtColor(color, cv2.COLOR_BGR2RGB)
        depth = cv2.imread(self.depthFiles[index], cv2.IMREAD_ANYDEPTH).astype(
            numpy.uint16
        )
        return color, depth

    # Get RGBD open3D
    def getRGBD(self, index):
        color, depth = self.getImages(index)
        rgbd = open3d.geometry.RGBDImage.create_from_color_and_depth(
            open3d.geometry.Image(color), open3d.geometry.Image(depth),
            convert_rgb_to_intensity=False, depth_scale=1000., depth_trunc=10
        )
        return rgbd

    # Get point cloud
    def getPointCloud(self, index):
        rgbd = self.getRGBD(index)
        pcd = open3d.geometry.PointCloud.create_from_rgbd_image(
            rgbd, self.intrinsicColor.getDistortionMatrixOpen3D()
        )
        pcd.estimate_normals(
            search_param=open3d.geometry.KDTreeSearchParamHybrid(radius=0.1, max_nn=30)
        )
        return pcd

    def getCharucoBbox(self, index):
        # check if the index is valid
        if index < 0 or index >= len(self.charucoBboxes):
            return None
        return self.charucoBboxes[index]

    def setCharucoBbox(self, bbox, index):
        # Check if the index is valid
        if index < 0 or index >= len(self.charucoBboxes):
            raise ValueError("Index out of range")
        self.charucoBboxes[index] = bbox

    # Representation of the class
    def __repr__(self):
        return self.__str__()