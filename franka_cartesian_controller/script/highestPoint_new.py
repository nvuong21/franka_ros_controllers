import visionUtils_V2 as v
import newVisionTech as nv
import movement_utils as m

serial = "150534"
v.openCam(serial)

offsets_mm = [0,-62,35]

highest_point_mm = nv.get_highest_point(nv.denoise_pCloud(nv.get_combined_pcd(5,serial)))

highest_point = [highest_point_mm[0]/1000,highest_point_mm[1]/1000,highest_point_mm[2]/1000]

highest_point_w_offset = [highest_point_mm[0]+(offsets_mm[0]/1000),highest_point_mm[1]+(offsets_mm[1]/1000),highest_point_mm[2]+(offsets_mm[2]/1000)]

robot.move_to_pose_request(target_pos=highest_point_w_offset,target_quat= [0,1,0,0.0],linear_speed=0.05,rotation_speed=0.5,max_duration=16,)

