from bagpy import bagreader
import bagpy
import pandas as pd
import seaborn as sea
import matplotlib.pyplot as plt
import datetime
import csv, os 

i=0

def main(i):
    basic_path = '/home/bingsong/code/rosrobot/catkin_ws/src/franka_controllers/franka_cartesian_controller/'
    bag_name = '2022-04-12-16-05-20.bag'
    bag = bagreader(basic_path+bag_name)
    name = 'trajectory_data'
    csv = bag.message_by_topic("/rl_control_trajectory_generator/"+name)
    print("------------finished reading-------------------")
    csv_temp = pd.read_csv(csv)
    save_path = os.path.join(basic_path, name+str(datetime.date.today())+"_"+str(i)+'.csv')
    csv_temp.to_csv(save_path)

    # tstart =None
    # tend = None

    # type_to_look ="franka_cartesian_controller/TrajectoryData"
    # table_rows = bagreader.topic_table[bagreader.topic_table['Types']==type_to_look]
    # topics_to_read = table_rows['Topics'].values
    # message_counts = table_rows['Message Count'].values
    

        
    # column_names = ["Time",\
    #                 "q[0]", "q[1]", "q[2]", "q[3]", "q[4]", "q[5]", "q[6]", \
    #                 "dq[0]", "dq[1]", "dq[2]", "dq[3]", "dq[4]", "dq[5]", "dq[6]", \
    #                 "dq_raw[0]", "dq_raw[1]", "dq_raw[2]", "dq_raw[3]", "dq_raw[4]", "dq_raw[5]", "dq_raw[6]",\
    #                 "force_raw[0]", "force_raw[1]", "force_raw[2]", "force_raw[3]", "force_raw[4]", "force_raw[5]", \
    #                 "force[0]", "force[1]", "force[2]", "force[3]", "force[4]", "force[5]", \
    #                 "pos[0]", "pos[1]", "pos[2]", "euler[0]","euler[1]","euler[2]",

    #                         "time_increment", 
    #                         "scan_time", 
    #                         "range_min", 
    #                         "range_max"]



if __name__ == "__main__":
    main(i)
