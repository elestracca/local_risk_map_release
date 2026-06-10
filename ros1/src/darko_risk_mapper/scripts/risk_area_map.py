#!/usr/bin/env python

import rospy
import numpy as np
from nav_msgs.msg import OccupancyGrid, MapMetaData
from geometry_msgs.msg import Point
from std_msgs.msg import String
import threading

def create_occupancy_grid(rectangle_points, resolution=0.1, width=100, height=100):
    x_coords = [point[0] for point in rectangle_points]
    y_coords = [point[1] for point in rectangle_points]

    min_x, max_x = min(x_coords), max(x_coords)
    min_y, max_y = min(y_coords), max(y_coords)

    grid = np.zeros((height, width), dtype=np.int8)

    min_x_idx = int(min_x / resolution)
    max_x_idx = int(max_x / resolution)
    min_y_idx = int(min_y / resolution)
    max_y_idx = int(max_y / resolution)

    grid[min_y_idx:max_y_idx + 1, min_x_idx:max_x_idx + 1] = 100

    return grid.flatten().tolist()

def compute_area_info(rectangle_points, label):
    x_coords = [point[0] for point in rectangle_points]
    y_coords = [point[1] for point in rectangle_points]

    center_x = (min(x_coords) + max(x_coords)) / 2.0
    center_y = (min(y_coords) + max(y_coords)) / 2.0
    width = max(x_coords) - min(x_coords)
    height = max(y_coords) - min(y_coords)

    return f"{label}: Center=({center_x:.2f}, {center_y:.2f}), Width={width:.2f}, Height={height:.2f}"

def publish_grid(topic_name, rectangle_points):
    pub = rospy.Publisher(topic_name, OccupancyGrid, queue_size=10)
    rate = rospy.Rate(1)  # 1 Hz
    
    while not rospy.is_shutdown():
        occupancy_grid_msg = OccupancyGrid()

        occupancy_grid_msg.header.frame_id = "darko/map"
        occupancy_grid_msg.header.stamp = rospy.Time.now()

        metadata = MapMetaData()
        metadata.resolution = 0.1
        metadata.width = 100
        metadata.height = 100
        metadata.origin.position = Point(0.0, 0.0, 0.0)
        metadata.origin.orientation.w = 1.0

        occupancy_grid_msg.info = metadata
        grid_data = create_occupancy_grid(rectangle_points)
        occupancy_grid_msg.data = grid_data

        pub.publish(occupancy_grid_msg)
        rate.sleep()

def publish_area_info():
    pub = rospy.Publisher('darko/area_info', String, queue_size=10)
    rate = rospy.Rate(0.5)  # 1 Hz

    risk_info = compute_area_info(risk_area_points, "Risk Area")
    energy_info = compute_area_info(energy_area_points, "Energy Area")

    while not rospy.is_shutdown():
        pub.publish(risk_info)
        pub.publish(energy_info)
        rate.sleep()

if __name__ == '__main__':
    try:
        rospy.init_node('multi_map_publisher', anonymous=True)
        
        # Coordinate delle mappe
        risk_area_points = [(2.5, 0.3), (5.0, 0.3), (5.0, 6.0), (2.5, 6.0)]
        energy_area_points = [(-7.5, -1.5), (-10.0, 2.0), (-10.0, -1.5), (-7.5, 2.0)]

        # Creazione dei thread per pubblicare su diversi topic
        risk_thread = threading.Thread(target=publish_grid, args=('darko/risk_area', risk_area_points))
        energy_thread = threading.Thread(target=publish_grid, args=('darko/energy_area', energy_area_points))
        area_info_thread = threading.Thread(target=publish_area_info)
        
        risk_thread.start()
        energy_thread.start()
        area_info_thread.start()

        risk_thread.join()
        energy_thread.join()
        area_info_thread.join()

    except rospy.ROSInterruptException:
        pass