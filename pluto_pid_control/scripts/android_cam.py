#!/usr/bin/env python
import cv2
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from sensor_msgs.msg import CameraInfo
import camera_info_manager


URL = "http://192.168.43.1:8080/video"
bridge = CvBridge()
rospy.init_node('android_image', anonymous=True)
img_publisher = rospy.Publisher('/usb_cam/image_raw', Image, queue_size=10)
cam_info_publisher = rospy.Publisher('/usb_cam/camera_info', CameraInfo, queue_size=10)

camera = cv2.VideoCapture(URL)

manager = camera_info_manager.CameraInfoManager(cname='android_cam')

manager.loadCameraInfo()

while True:
    _, img = camera.read()
    time = rospy.Time.now()
    pub_img = bridge.cv2_to_imgmsg(img, encoding="bgr8")
    pub_img.header.stamp = time
    img_publisher.publish(pub_img)

    cam_info = manager.getCameraInfo()
    cam_info.header.stamp = time

    print(cam_info)
    cam_info_publisher.publish(cam_info)

    cv2.imshow("Android cam", img)

    if cv2.waitKey(1) == 27:
        break
cv2.destroyAllWindows()
