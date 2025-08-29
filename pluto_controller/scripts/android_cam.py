#!/usr/bin/env python
import requests
import numpy as np
import cv2
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from sensor_msgs.msg import CameraInfo
import camera_info_manager


url = "http://192.168.43.1:8080/shot.jpg"
bridge = CvBridge()
rospy.init_node('android_image', anonymous=True)
img_publisher = rospy.Publisher('/camera/image_raw', Image, queue_size=10)
cam_info_publisher = rospy.Publisher('/camera/camera_info', CameraInfo, queue_size=10)


manager = camera_info_manager.CameraInfoManager(cname='android_cam')

manager.loadCameraInfo()

while True:
    img_resp = requests.get(url)
    img_arr = np.array(bytearray(img_resp.content), dtype=np.uint8)
    img = cv2.imdecode(img_arr, -1)

    pub_img = bridge.cv2_to_imgmsg(img, encoding="bgr8")
    img_publisher.publish(pub_img)

    cam_info = manager.getCameraInfo()
    cam_info.header.stamp = rospy.Time.now()

    print(cam_info)
    cam_info_publisher.publish(cam_info)

    cv2.imshow("Android cam", img)

    if cv2.waitKey(1) == 27:
        break
cv2.destroyAllWindows()
