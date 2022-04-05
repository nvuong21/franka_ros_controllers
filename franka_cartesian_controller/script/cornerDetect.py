import open3d as o3d
import visionUtilsV3 as v
import numpy as np
from sklearn.cluster import KMeans

def localPCLGenerator(inputPCD,localRadius,localXYZList):
    input_np = v.o3dPCLToNpArray(inputPCD)
    local_points_list = []
    for point in input_np:
        if (v.getPointToPointDistance(point,localXYZList)<=localRadius):
            local_points_list.append(point.tolist())
            print("len of local points list is: {}".format(len(local_points_list)))
            localPCD = v.npArrayToO3dPCL(np.array(local_points_list))
            return localPCD


v.openCamera(v.CAMERA_SERIAL)

pcd_raw = v.getCombinedPCL(5,v.CAMERA_SERIAL)
#pcd_raw = o3d.io.read_point_cloud("fullFlatTowel.pcd")
v.closeCamera()

pcd0 = v.denoisePCL(pcd_raw,downsample_k=20)

#v.savePCL(pcd,'denoisedcorners')

#pcd =o3d.io.read_point_cloud('denoisedcorners.pcd')
pcd1 = v.denoisePCL(pcd0,downsample_k=5)
pcd2 = v.npArrayToO3dPCL(v.pruneWorkspaceInDepthMap(v.o3dPCLToNpArray(pcd1),zMax=200))
plane_raw, towel_raw, planeModel = v.getPlaneAndTowelPCL(pcd2,towelHeightThreshold=1.5)
towel = v.denoisePCL(towel_raw,downsample_k=2)
v.displayPCL(towel)
numTowelPoints=(len(towel.points))

xTot, yTot, zTot = 0, 0, 0
towelArray = v.o3dPCLToNpArray(towel)
for i in towelArray:
    xTot+=i[0]
    yTot+=i[1]
    zTot+=i[2]
xAvg = xTot/numTowelPoints
yAvg = yTot/numTowelPoints
zAvg = zTot/numTowelPoints

centroid = [xAvg, yAvg, zAvg]

farthest = [-1,-1,-1]
farthestDist = -1
for j in towelArray:
    currDist = v.getPointToPointDistance(centroid[0:2].append(1),j[0:2].tolist().append(1))
    if currDist>farthestDist:
        farthest = j
        farthestDist = currDist

cornersThreshold = 0.71*farthestDist
cornerPoints = []
#cornerPoints1 = []
#cornerPoints2 = []
#cornerPoints3 = []
#cornerPoints4 = []
for k in towelArray:
    currDist = v.getPointToPointDistance(centroid[0:2].append(1),k[0:2].tolist().append(1))
    if currDist>cornersThreshold:
        cornerPoints.append(k.tolist())

kmeans = KMeans(n_clusters=4)
kmeans.fit(cornerPoints)

corners = kmeans.cluster_centers_

print(corners)

towelCornersPCL = v.npArrayToO3dPCL(np.array(cornerPoints))

v.displayPCL(towelCornersPCL)

corner1PCL = localPCLGenerator(pcd0,40,corners[0])
corner2PCL = localPCLGenerator(pcd0,40,corners[1])
corner3PCL = localPCLGenerator(pcd0,40,corners[2])
corner4PCL = localPCLGenerator(pcd0,40,corners[3])

v.displayPCL(corner1PCL)
v.displayPCL(corner2PCL)
v.displayPCL(corner3PCL)
v.displayPCL(corner4PCL)


#show one corner:
# corner1 = []
# corner2 = []
# corner3 = []
# corner4 = []
# labels = kmeans.predict(cornerPoints)
# print("label length == data length is {}".format(len(cornerPoints)==len(labels)))
# for index in range(len(labels)):
#     if labels[index]==1:
#         corner1.append(cornerPoints2[index])
#     elif:
#         corner2.append(cornerPoints3[index])
# corner1np = np.array(corner1)
# corner2np = np.array(corner2)
# v.displayPCL(v.npArrayToO3dPCL(corner1))
# v.displayPCL(v.npArrayToO3dPCL(corner2))
