#!/usr/bin/env python
import argparse, time
import logging, coloredlogs
from mvbb import Quality
from inOut import InOut as inout
from Mtools import Quaternion

LOG_LEVEL = logging.DEBUG
logger = logging.getLogger('Quality Measures')
coloredlogs.install(level=LOG_LEVEL, logger=logger)

parser = argparse.ArgumentParser(description='Quality measures for transferring objects')
parser.add_argument('--firstGraspPointCloudPath', help='First grasp point cloud file path', required=True)
parser.add_argument('--secondGraspPointCloudPath', help='Second grasp point cloud file path', required=True)
parser.add_argument('--objectPointCloudPath', help='Object point cloud file path', required=True)
parser.add_argument('--transformationFilePath', help='Transformation point cloud file path', required=True)

if __name__ == "__main__":
    start_time = time.time()
    args = vars(parser.parse_args())

    firstGraspPointCloudPath = args['firstGraspPointCloudPath']
    secondGraspPointCloudPath = args['secondGraspPointCloudPath']
    objectPointCloudPath = args['objectPointCloudPath']
    transformationFile = args['transformationFilePath']
    qty = Quality(firstGraspPointCloudPath, secondGraspPointCloudPath, objectPointCloudPath, transformationFile)

    # Load object point cloud
    objectPointCloud = inout.loadPointCloud(objectPointCloudPath)

    # Load grasps point clouds
    firstGraspPointCloud = inout.loadPointCloud(firstGraspPointCloudPath)
    secondGraspPointCloud = inout.loadPointCloud(secondGraspPointCloudPath)

    # filteredObjectPointCloud = qty.filterPointCloud(objectPointCloud)
    # cm = qty.computeCenterPoint(filteredObjectPointCloud)
    # # pointCloudNormals = qty.computeNormals(filteredObjectPointCloud, cm)

    # graspNumber = qty.extractGraspNumber(firstGraspPointCloudPath)
    # transformation = qty.returnTransformation(transformationFile, graspNumber)
    # [transformedGraspPointCloud, bbox] = qty.getHandPCTransformation(graspPointCloud, transformation)
    # [graspConvexHull, objectCroppedPointCloud, QTpoints] = qty.computeQTpoints(transformedGraspPointCloud, filteredObjectPointCloud, bbox, graspNumber)
    # # qty.visualizeGraspVTK(filteredObjectPointCloud, transformedGraspPointCloud, objectCroppedPointCloud)
    # qty.visualiazeGraspO3D(transformedGraspPointCloud, filteredObjectPointCloud, objectCroppedPointCloud, bbox, graspConvexHull)
    # inout.writeQualityValues(QTpoints, graspNumber)

    # line_str = str(graspNumber)
    # logger.info("Time to compute qualities for grasp " + line_str + " took: --- %s seconds ---" % (time.time() - start_time))