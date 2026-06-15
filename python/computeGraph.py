import os
from helperClasses import Camera
from optimalgraph import optimiseTransformations, find_all_paths
from ransacForJoints import modelToMatrix
from ransacForJoints2 import computeModel2
from graphQuery import TransformationGraph

import pandas
import numpy
import networkx as nx
import json
import matplotlib.pyplot as plt

def golbalFrameAssociation(asscociations):
  lists = [set(asscociations[key]['master']) for key in asscociations]
  common = list(set.intersection(*map(set, lists)))
  common.sort()
  output = {}

  if common:
      for key in asscociations:
          output[key] = {
            'master': common,
            'slave': [None] * len(common)
          }
          for i in range(len(common)):
              # Get the index of i in the 'master'
              index = asscociations[key]['master'].index(common[i])
              # Get the corresponding value in the 'slave'
              value = asscociations[key]['slave'][index]
              # Set the value in the output
              output[key]['slave'][i] = value
  else:
      print("The 'common' list is empty.")
  return output, common

def associate(
    color_images: dict, depth_images: dict, offset: float, max_difference: float
) -> list:
    """
    Associates color and depth images
    :param color_images: (timestamp, path) KVP for color images
    :param depth_images: (timestamp, path) KVP for depth images
    :param offset: time offset added to the timestamps of the depth images
    :param max_difference: maximally allowed time difference for matching entries
    :return: best matches for color and depth images
    """
    first_keys = numpy.asarray(list(color_images.keys()))
    second_keys = numpy.asarray(list(depth_images.keys()))
    best_matches = list()
    for timestamp in first_keys:
        best_match = second_keys[numpy.argmin(numpy.abs(second_keys + offset - timestamp))]
        if abs(best_match + offset - timestamp) < max_difference:
            best_matches.append((timestamp, best_match))
    return sorted(best_matches)

if __name__ == '__main__':
    import argparse

    parser = argparse.ArgumentParser(description='Read in body tracking data and compute optimal graph that repsents optimal transformation between camera.')
    parser.add_argument('--folder', metavar='path', required=True,
                        help='path to the folder containing the body tracking data (track.json)')
    parser.add_argument('--timeOffset', metavar='path', required=True, default=0,
                        help='time offset added to the timestamps of the depth images')
    parser.add_argument('--maxTimeDifference', metavar='path', required=True, default=100,
                        help='maximally allowed time difference for matching entries (in microseconds)')

    args = parser.parse_args()
    
    print("Reading data from folder: " + args.folder)
    # List of all the folders in the parent folder folder
    folders = [f for f in os.listdir(args.folder) if os.path.isdir(os.path.join(args.folder, f))]
    print(f"Found {str(len(folders))} folders: {' '.join(folders)}")
    # Check all the reuired files are present
    for folder in folders:
        if not os.path.isfile(os.path.join(args.folder, folder, "track.json")):
            print(f"ERROR: {os.path.join(args.folder, folder, 'track.json')} not found")
            exit(1)
    # Check if the csv files are in the parent folder for every corresponding folder
    for folder in folders:
        if not os.path.isfile(os.path.join(args.folder, folder + ".csv")):
            print(f"ERROR: {os.path.join(args.folder, folder + '.csv')} not found")
            exit(1)
    # Finally check if the correspoinding folders have the depth and color folders with images in it
    for folder in folders:
        if not os.path.isdir(os.path.join(args.folder, folder, "depth")):
            print(f"ERROR: {os.path.join(args.folder, folder, 'depth')} not found")
            exit(1)
        if not os.path.isdir(os.path.join(args.folder, folder, "color")):
            print(f"ERROR: {os.path.join(args.folder, folder, 'color')} not found")
            exit(1)
    
    # Set the master camera to be the camera with 'm' in its name like 1m, 2m, 3m, 4m etc
    masterCameraName = [f for f in folders if 'm' in f][0]

    # Create the master camera object by parsing the track.json file in the folder
    masterCamera = Camera(os.path.join(args.folder, masterCameraName, "track.json"))
    print(f"Master camera {masterCameraName} Intrinsic color matrix:")
    print(masterCamera.intrinsicColor.getIntrinsicMatrix())
    print(f"Master camera {masterCameraName} depth matrix:")
    print(masterCamera.intrinsicDepth.getIntrinsicMatrix())
    print(f"Version {masterCamera.k4abt_sdk_version}, Number of frames {masterCamera.num_frames}")

    # For all the other cameras, create the camera object and store them in a dictionary
    cameras = {}
    for folder in folders:
        if folder != masterCameraName:
            print(f"Creating camera object for {folder}")
            cameras[folder] = Camera(os.path.join(args.folder, folder, "track.json"))
    
    # Now given the master Camera, read the csv files for aligning the frames using global timestamps
    masterCameraCSV = pandas.read_csv(os.path.join(args.folder, masterCameraName + ".csv"), sep=',', header=0)
    # Read the csv files for all the other cameras
    otherCamerasCSV = {}
    for folder in folders:
        if folder != masterCameraName:
            otherCamerasCSV[folder] = pandas.read_csv(os.path.join(args.folder, folder + ".csv"), sep=',', header=0)
    
    # For each camera, associate the frames based on the global timestamps from their csv files
    associations = {}
    for folder in folders:
        if folder != masterCameraName:
            print(f"Associating frames for {folder}")
            # The timestamps object stores the timestamps of the depth image in a particular frame
            # We can use this timestamp to the corresponding global timestamp
            timestampsSlave = otherCamerasCSV[folder]
            globalTimestampsSlave = [int(timestampsSlave[timestampsSlave['depth_ts_us'] == timestamp]['global_ts_us']) for timestamp in  cameras[folder].timestamps]
            globalTimestampsMaster = [int(masterCameraCSV[masterCameraCSV['depth_ts_us'] == timestamp]['global_ts_us']) for timestamp in  masterCamera.timestamps]
            # Create two arrays to containt the ideces of the frames that are to be used for the alignment
            slaveIndex = list(range(0, len(globalTimestampsSlave)))
            masterIndex = list(range(0, len(globalTimestampsMaster)))
            # Create a list of dictionaries to store the index and the associated global timestamp
            slaveDict = dict(zip(globalTimestampsSlave, slaveIndex))
            masterDict = dict(zip(globalTimestampsMaster, masterIndex))
            # Let's associate the frames from the slave camera to the master camera
            # The offset is the time difference between the two cameras, which is set to 0 when recording
            # The max_difference is the maximum time difference between the two frames that are to be associated
            # We have set it to 4000 microseconds.
            indexInMaster = [masterDict[b] for (a, b) in associate(slaveDict, masterDict, int(args.timeOffset), int(args.maxTimeDifference))]
            indexInSlave = [slaveDict[a] for (a, b) in associate(slaveDict, masterDict, int(args.timeOffset), int(args.maxTimeDifference))]
            # Print the average time difference between the two cameras
            averageTimeDiff = numpy.mean([abs(a-b) for (a, b) in associate(slaveDict, masterDict, int(args.timeOffset), int(args.maxTimeDifference))])
            print(f"Average time difference between {masterCameraName} and {folder} is {averageTimeDiff * 0.001} ms.")
            print(f"Number of timesync frames for {masterCameraName} and {folder} is {len(indexInMaster)}")

            # Store the index of the frames that are to be used for the alignment for the cameras and the master camera in a dictionary
            associations[folder] = {
                "master": indexInMaster,
                "slave": indexInSlave
            }
    
    print("Retrieving the global associations")
    globallyAssociatedFrames, commonsInMaster = golbalFrameAssociation(associations)

    # Using the global associations, get the associated 3D joint points for the master and the slave cameras
    correspondences = {}
    for i in range(len(commonsInMaster)):
        frame = {
          masterCameraName:masterCamera.getJoint3D(commonsInMaster[i]).tolist()
        }
        condidences = {
          masterCameraName:masterCamera.getJointConfidence(commonsInMaster[i]).tolist()
        }
        for folder in folders:
            if folder != masterCameraName:
                slaveJoints = cameras[folder].getJoint3D(globallyAssociatedFrames[folder]['slave'][i])
                frame[folder] = slaveJoints.tolist()
                condidences[folder] = cameras[folder].getJointConfidence(globallyAssociatedFrames[folder]['slave'][i]).tolist()
        
        correspondences[i] = {'data': frame, 'confidence': condidences}

    # Summarise the number of frames that are associated for each camera
    # Save the correspondeces object as json
    print("Saving the correspondences")
    with open(os.path.join(args.folder, "correspondences.json"), "w") as f:
        json.dump(correspondences, f)
    # Now find the optimal graph with cameras as nodes, and edges
    # as the transformation between the cameras with minimum reprojection error
    print("Finding the optimal graph")
    graph = optimiseTransformations(correspondences)

    print("Optimal graph:") 
    print(graph.edges(data=True))
    print(find_all_paths(graph))

    # Save the graph as a json file
    nx.write_graphml(graph, os.path.join(args.folder, "graph.xml"))

    # Get a path between the master camera and the other cameras
    pathGraph = TransformationGraph(find_all_paths(graph))
    allTransforms = {}
    for folder in folders:
        if folder != masterCameraName:
            paths = pathGraph.get_transformation(masterCameraName, folder)
            # if the path is a Tuple, then there exists a direct transformation
            if isinstance(paths, tuple):
                print(f"Transformation from {masterCameraName} to {folder} is {paths}")
                print(f"Computing transformation for {paths}")
                # model, rel_transforms, inlier_indeces_list = computeModel(correspondences, list(paths), max_iters=500, progressive_sample_size=5)
                model, rmse = computeModel2(correspondences, list(paths), max_iters=2000, inlier_thresh=50)
                allTransforms[paths] = modelToMatrix(model)
            else:
                # else, we need to multiply the transformations
                print(f"Transformation from {masterCameraName} to {folder} is {' * '.join([str(p) for p in paths])}")
                for path in paths:
                  # check if the path exists in the tranformations dictionary
                  if path not in allTransforms:
                    print(f"Computing transformation for {path}")
                    # model, rel_transforms, inlier_indeces_list = computeModel(correspondences, list(path), max_iters=500, progressive_sample_size=5)
                    model, rmse = computeModel2(correspondences, list(path), max_iters=2000, inlier_thresh=50)
                    allTransforms[path] = modelToMatrix(model)
                  else:
                    print(f"Transformation for {path} already exists, skipping...")
    
    # Save the transformations as a json file
    with open(os.path.join(args.folder, "jointBaseTransformations.json"), "w") as f:
        json.dump(({str(k):v.tolist() for k,v in allTransforms.items()}), f)
    pos = nx.spring_layout(graph)
    nx.draw(graph, pos, with_labels=True, connectionstyle='arc3, rad = 0.02')
    edge_labels=dict([((u,v,), round(d['weight'], 2))
              for u,v,d in graph.edges(data=True)])
    nx.draw_networkx_edge_labels(graph, pos, edge_labels=edge_labels, label_pos=0.4, font_size=7)             
    plt.draw()
    plt.show()



packages/opencvcontrib.3.1.0/build/native/lib/x64/v140/Release/opencv_viz310.lib