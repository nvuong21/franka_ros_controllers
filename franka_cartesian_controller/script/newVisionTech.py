import visionUtils_V2 as v
import numpy as np
import open3d as o3d
import time
import argparse
import cv2

def get_perp_distance_from_plane(point_xyz_list,plane_coeffs_list):
	distance = ((point_xyz_list[0]*plane_coeffs_list[0])+(point_xyz_list[1]*plane_coeffs_list[1])+(point_xyz_list[2]*plane_coeffs_list[2])+(plane_coeffs_list[3]))/(((plane_coeffs_list[0]**2)+(plane_coeffs_list[1]**2)+(plane_coeffs_list[2]**2))**0.5)
	return distance

def get_dist_bet_points(point1,point2):
        dist = 0
        for i in range(3):
                dist+=abs((point1[i]**2)-(point2[i]**2))
        dist = dist**0.5
        return dist

def get_combined_pcd(num_pcds,cam_serial):
	#v.openCam(cam_serial)
	#v.captureImages(serial=cam_serial)
	#raw_npArray_depthMap = v.getDepthMap(serial=cam_serial)
	#npArray_depthMap = v.pruneWorkspaceInDepthMap(raw_npArray_depthMap,475,1100,-400,400,150,460)
	#v.displayPCloud(v.np_ArrayToO3d_PCloud((npArray_depthMap)))
	netPointsList = []
	for i in range(num_pcds):
		v.captureImages(serial=cam_serial)
		raw_npArray_depthMap = v.getDepthMap(serial=cam_serial)
		npArray_depthMap = v.pruneWorkspaceInDepthMap(raw_npArray_depthMap,170,770,-230,440,145,350)
		for j in  npArray_depthMap:
			netPointsList.append(j.tolist())
		#print('got pcl')
	netPointsNp = np.array(netPointsList)
	netPointsPCloud = v.np_ArrayToO3d_PCloud(netPointsNp)
	v.displayPCloud(netPointsPCloud)
	#v.closeCam()
	print('combi pcd done')
	#v.savePCloud(netPointsPCloud, "netPoints5beforeDenoise")
	return netPointsPCloud

def denoise_pCloud(pcl,nb_points_=16,nb_neighbors_=20,std_ratio_=0.75,radius_=50,downsample_k=5):
	#print('denoise start')
	noise_index_1, index_for_stat_denoise = pcl.remove_statistical_outlier(nb_neighbors=nb_neighbors_,std_ratio=std_ratio_)
	#print("st1")
	pcl_stat_denoised = pcl.select_by_index(index_for_stat_denoise)
	#print("st2")
	downsampled_pcl = pcl_stat_denoised.uniform_down_sample(downsample_k)
	#print("st3")
	noise_index_2, index_for_rad_denoise = downsampled_pcl.remove_radius_outlier(nb_points=nb_points_,radius=radius_)
	#print("st4")
	return_pcl = downsampled_pcl.select_by_index(index_for_rad_denoise)
	#print("st5")
	print("denoised")
	return return_pcl

def get_highest_point(inputPCD):
        planePCD, towelPCD, plane_eqn_coeffs = v.getPlane_and_towelPCloud(inputPCD)
        print("plane eqn coeffs are: {}".format(plane_eqn_coeffs))
        towelPCD_denoised = denoise_pCloud(pcl=towelPCD,downsample_k=5)
        highest_coords = []
        highest_z = -10000
        for i in v.o3d_PCloudToNp_array(towelPCD_denoised):
                point_to_plane_dist=get_perp_distance_from_plane(i,plane_eqn_coeffs)
                if point_to_plane_dist>highest_z:
                        highest_z = point_to_plane_dist
                        highest_coords = i.tolist()
        return highest_coords


def get_lowest_point_while_hanging(camera_serial):
	#v.openCam(camera_serial)
	#v.captureImages(camera_serial)
	#raw_points_capture_npArray = v.getDepthMap(camera_serial)
	#v.closeCam()
	#pruned_pcl_capture_noisy = v.pruneWorkspaceInDepthMap(raw_points_capture_npArray,290,1000,-450,350,100,900)
	#pruned_pCloud_noisy = v.np_ArrayToO3d_PCloud(pruned_pcl_capture_noisy)
	#pruned_pCloud_noisy = get_combined_pcd(5,camera_serial)
	#only_noise_1_index, indx_for_initial_denoising = pruned_pCloud_noisy.remove_statistical_outlier(nb_neighbors=20, std_ratio=0.75)
	#pruned_pCloud_half_denoised = pruned_pCloud_noisy.select_by_index(indx_for_initial_denoising)
	#only_noise_2_index, indx_for_second_denoising = pruned_pCloud_half_denoised.remove_radius_outlier(nb_points=50,radius=10)
	#pruned_pCloud = pruned_pCloud_half_denoised.select_by_index(indx_for_second_denoising)
	#print("getting combi, denoised, pruned pcl")
	pruned_pCloud = denoise_pCloud(pcl=get_combined_pcd(5,camera_serial))
	#print("got")
	planePCD, towelPCD, plane_eqn_coeffs = v.getPlane_and_towelPCloud(pruned_pCloud)
	#print("displaying plane pcd")
	#v.displayPCloud(planePCD)
	#print("displaying towel pcd")
	#v.displayPCloud(towelPCD)
	#print("plane coeffs are : {}".format(plane_eqn_coeffs))
	towelPCD_denoised = denoise_pCloud(pcl=towelPCD,downsample_k=3)
	plane_and_above_points_list = []
	heights_above_plane_list = []
	lowest_z = 100000
	for i in v.o3d_PCloudToNp_array(towelPCD_denoised):
		point_to_plane_dist=get_perp_distance_from_plane(i,plane_eqn_coeffs)
		if point_to_plane_dist>=20:
			plane_and_above_points_list.append(i.tolist())
			heights_above_plane_list.append(point_to_plane_dist)
			if point_to_plane_dist<lowest_z:
				lowest_z=point_to_plane_dist
				lowest_point_while_hanging = i.tolist()
	#print("lowest point while hanging is {}".format(lowest_point_while_hanging))
	#print("lowest height while hanging is {}".format(lowest_z))
	points_above_plane_npArray = np.array(plane_and_above_points_list)
	#print("plane ++")
	v.displayPCloud(v.np_ArrayToO3d_PCloud(points_above_plane_npArray))
	return(lowest_z, lowest_point_while_hanging, points_above_plane_npArray)

if __name__=="__main__":
	import sys
	parser = argparse.ArgumentParser()
	parser.add_argument("-s", "--serial", type=str, required=True,
                        help="The serial of the stereo camera, you want to open")
	args = parser.parse_args(sys.argv[1:])

	camera_serial = args.serial
	#lowest_h, lowest_coords, above_plane_npArray = get_lowest_point_while_hanging(camera_serial=camera_serial)
	#print("lowest h: {},\nlowest coords: {}".format(lowest_h,lowest_coords))
	v.openCam(camera_serial)
	point = get_highest_point(denoise_pCloud(get_combined_pcd(5,camera_serial)))
	v.closeCam()
