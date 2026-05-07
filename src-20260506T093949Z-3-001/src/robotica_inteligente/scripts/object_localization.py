#!/usr/bin/env python

# This node (implemented in Python) computes the position (xyz) of the objects detected by an RGBD camera.
# The centroid of each individual detected object is obtained using the RGB to HSV color filtering.
# The xyz objects coordinates (with respect to the camera) are calculated considering the camera-object distance and the insitric parameters of the camera are previously known.

# A template with "TODO" statements is provided to ease the node implementation.

import rospy
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2
import numpy as np
from geometry_msgs.msg import PoseArray, Pose
from math import sqrt, pow


# -------------------------------------------------------------------------
# BLOCK 1: Global variables shared by the RGB, depth, and camera-info callbacks.
# These variables store publishers, centroids, depths, and detection flags.
# -------------------------------------------------------------------------

# Define global variables (publishers and flags)
filtered_obj_pub = None
filtered_blue_pub = None
pose_array_pub = None

centroide_obj = None
centroide_blue = None

depth_obj = None
depth_blue = None

obt_detec = False
robot_detec = False


def filter_img_objects(color_image, lower, upper):
    # Function to filter an RGB image to a given color in HSV range.
    # This function ouputs the filtered image, the object centroid in image coordinates, and a flag
    # indicating if an object was detected or not.

    # -------------------------------------------------------------------------
    # BLOCK 2: HSV conversion and mask creation.
    # This block supports either one HSV interval or several HSV intervals.
    # Red needs two HSV ranges because the hue value wraps around 0/179.
    # -------------------------------------------------------------------------

    # Convert the RGB image to HSV channel for the filtering
    hsv_image = cv2.cvtColor(color_image, cv2.COLOR_BGR2HSV)

    # Filter the image to get the mask
    if isinstance(lower, (list, tuple)) and isinstance(upper, (list, tuple)):
        mask = np.zeros(hsv_image.shape[:2], dtype=np.uint8)
        for lower_limit, upper_limit in zip(lower, upper):
            partial_mask = cv2.inRange(hsv_image, lower_limit, upper_limit)
            mask = cv2.bitwise_or(mask, partial_mask)
    else:
        mask = cv2.inRange(hsv_image, lower, upper)

    # Remove small noise regions from the binary mask.
    mask = cv2.medianBlur(mask, 5)

    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    filtered_image = cv2.bitwise_and(color_image, color_image, mask=mask)

    # Obtain the mask contours
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    # Save the coordinates of the object centroid in pixels, and a detected/not detected flag for the object.

    centroid = None  # (px,py)
    detection = False  # detected/not detected object flag

    #TODO
    # Calculate the mask centroid
    # Obtain the contour with the biggest area (cv2.contourArea) given the contours of the filtered object.
    # Obtaing the object centroid (px,py) using the image moments (cv2.moments)

    # -------------------------------------------------------------------------
    # BLOCK 3: Centroid calculation from image moments.
    # The largest contour is used to avoid selecting small noisy blobs.
    # -------------------------------------------------------------------------

    if contours:

        # Find the contour with the biggest area to obtain its contour
        largest_contour = max(contours, key=cv2.contourArea)
        largest_area = cv2.contourArea(largest_contour)

        # Ignore very small areas caused by noise.
        minimum_valid_area = 50.0

        if largest_area >= minimum_valid_area:
            # Obtain the image moments
            moments = cv2.moments(largest_contour)

            # Calculate the centroid coordinates
            if moments["m00"] != 0:
                centroid_x = int(moments["m10"] / moments["m00"])
                centroid_y = int(moments["m01"] / moments["m00"])
                centroid = (centroid_x, centroid_y)
                detection = True
            else:
                detection = False
        else:
            detection = False

    else:
        # flag to indicate that there was no object in the mask
        detection = False

    return filtered_image, centroid, detection


def img_xyz(centroid, depth, camera_matrix):

    # This function transforms a pixel (centroid) from a depth image to a XYZ coordinate using the intrinsic parameters of the camera (camera_matrix).
    # This function outputs the x,y,z of the detected object.

    # -------------------------------------------------------------------------
    # BLOCK 4: Intrinsic parameter extraction and pinhole projection.
    # The camera matrix K is stored in row-major order:
    # [fx, 0, cx, 0, fy, cy, 0, 0, 1]
    # -------------------------------------------------------------------------

    # TODO
    # Extract the intrinsic parameters of the camera_matrix variable given the following order:

    # fx 0  cx
    # 0  fy cy
    # 0  0  1

    fx = camera_matrix[0]
    cx = camera_matrix[2]
    fy = camera_matrix[4]
    cy = camera_matrix[5]

    # TODO
    # Calculate the x,y,z coordinates of the object given the intrinsic parameters of the camera (fx,fy,cx,cy) and
    # the object centroid (px,py).

    pixel_x, pixel_y = centroid

    z = depth
    x = (pixel_x - cx) * z / fx
    y = (pixel_y - cy) * z / fy

    return x, y, z


def color_image_callback(color_image_msg):

    # Callback function of the RGB image.
    # This function filters the RGB image and publish two messages with the filtered images of the
    # detected objects (red object and Blue robot)

    # Definition of global variables
    global filtered_obj_pub, filtered_blue_pub, centroide_obj, centroide_blue, obt_detec, robot_detec

    # -------------------------------------------------------------------------
    # BLOCK 5: RGB image conversion from ROS Image to OpenCV image.
    # -------------------------------------------------------------------------

    # Convert the image message from ROS type to OpenCV
    bridge = CvBridge()
    color_image = bridge.imgmsg_to_cv2(color_image_msg, desired_encoding="bgr8")

    # -------------------------------------------------------------------------
    # BLOCK 6: BLUE robot segmentation.
    # The HSV range follows the initial template provided by the practice.
    # -------------------------------------------------------------------------

    # Filter robot Blue
    lower_blue = np.array([100, 100, 100])
    upper_blue = np.array([120, 255, 255])
    filtered_blue, centroide_blue, robot_detec = filter_img_objects(color_image, lower_blue, upper_blue)

    # Publish the filtered image of the robot
    filtered_image_msg = bridge.cv2_to_imgmsg(filtered_blue, encoding="bgr8")
    filtered_blue_pub.publish(filtered_image_msg)

    #TODO
    # Filter the red color objects corresponding to the objects to manipulate in the scene,
    # based on the previous example of blue color filtering.

    # -------------------------------------------------------------------------
    # BLOCK 7: Red object segmentation.
    # Red is represented with two HSV intervals because red hue wraps around the HSV limits.
    # -------------------------------------------------------------------------

    # Filter red color object (HSV limits)
    lower_red = [
        np.array([0, 100, 80]),
        np.array([170, 100, 80])
    ]
    upper_red = [
        np.array([10, 255, 255]),
        np.array([179, 255, 255])
    ]

    filtered_obj, centroide_obj, obt_detec = filter_img_objects(color_image, lower_red, upper_red)

    # Publish the filtered image of the object
    filtered_image_msg = bridge.cv2_to_imgmsg(filtered_obj, encoding="bgr8")
    filtered_obj_pub.publish(filtered_image_msg)


def get_depth_value_in_meters(depth_image, centroid):
    # -------------------------------------------------------------------------
    # BLOCK 8: Robust depth extraction around the centroid.
    # The practical assignment states that depth is given in millimetres, so
    # millimetre values are converted to metres. The function also supports
    # already-metric float depth images to avoid breaking Gazebo configurations.
    # -------------------------------------------------------------------------

    if centroid is None:
        return None

    pixel_x, pixel_y = centroid

    image_height, image_width = depth_image.shape[:2]

    if pixel_x < 0 or pixel_x >= image_width or pixel_y < 0 or pixel_y >= image_height:
        return None

    window_radius = 2
    x_min = max(pixel_x - window_radius, 0)
    x_max = min(pixel_x + window_radius + 1, image_width)
    y_min = max(pixel_y - window_radius, 0)
    y_max = min(pixel_y + window_radius + 1, image_height)

    depth_window = depth_image[y_min:y_max, x_min:x_max].astype(np.float32)
    valid_depth_values = depth_window[np.isfinite(depth_window)]
    valid_depth_values = valid_depth_values[valid_depth_values > 0.0]

    if valid_depth_values.size == 0:
        return None

    depth_value = float(np.median(valid_depth_values))

    # Most uint16 depth images are expressed in millimetres.
    # If the value is large, it is treated as millimetres and converted to metres.
    if depth_value > 20.0:
        depth_value = depth_value / 1000.0

    return depth_value


def depth_image_callback(depth_image_msg):

    # Callback function of the depth image
    # This callback function obtains the depth of the pixel centroid (px,py) given the depth image.
    # If the centroid does not exist because an object is not detected, the depth is not calculated.

    # Definition of global variables
    global centroide_obj, centroide_blue, depth_obj, depth_blue, obt_detec, robot_detec

    # -------------------------------------------------------------------------
    # BLOCK 9: Depth image conversion from ROS Image to OpenCV image.
    # -------------------------------------------------------------------------

    # Transform the depth image message to a OpenCV image
    bridge = CvBridge()
    depth_image = bridge.imgmsg_to_cv2(depth_image_msg, desired_encoding="passthrough")

    # Obtain the data from the depth image given the centroid.
    # If the detected object or robot variables are False, then there is no depth.

    # TODO
    # Obtain the camera-object distance (depth) of the object and robot in the scene, given the previous description.
    # Note: The depth image data must be converted from millimeters to meters.

    # -------------------------------------------------------------------------
    # BLOCK 10: Camera-object and camera-robot distance extraction.
    # The median of a small window around the centroid is used to reduce noise.
    # -------------------------------------------------------------------------

    if obt_detec:
        depth_obj = get_depth_value_in_meters(depth_image, centroide_obj)

    if robot_detec:
        depth_blue = get_depth_value_in_meters(depth_image, centroide_blue)


def camera_info_callback(camera_info_msg):

    # Callback function of the camera information.
    # This callback obtains the intrinsic parameters of the camera.
    # Once the RGB and depth image data are obtained, the object is located with
    # respect to the camera.

    # Definition of global variables
    global centroide_obj, centroide_blue, depth_obj, depth_blue, pose_array_pub, obt_detec, robot_detec

    # -------------------------------------------------------------------------
    # BLOCK 11: 3D position computation and PoseArray publication.
    # If the object or robot is not detected, z=-1 is used as an invalid marker.
    # -------------------------------------------------------------------------

    # Obtain the object localization
    # Initialize xyz variables of each object.
    # If an object is not detected in the image, z=-1, x=0, y=0

    x_obj, y_obj, z_obj = 0, 0, -1
    x_blue, y_blue, z_blue = 0, 0, -1

    if obt_detec and depth_obj is not None:
        x_obj, y_obj, z_obj = img_xyz(centroide_obj, depth_obj, camera_info_msg.K)

    if robot_detec and depth_blue is not None:
        x_blue, y_blue, z_blue = img_xyz(centroide_blue, depth_blue, camera_info_msg.K)

    # Invert y axis so that it matches the global axis.
    y_obj, y_blue = -y_obj, -y_blue

    # Print the object localization
    print("XYZ object: {:.3f}, {:.3f}, {:.3f}".format(x_obj, y_obj, z_obj))
    print("XYZ robot : {:.3f}, {:.3f}, {:.3f}".format(x_blue, y_blue, z_blue))

    # Define a PoseArray message
    pose_array_msg = PoseArray()

    # Define the message header (timestamp and frame)
    pose_array_msg.header.stamp = rospy.Time.now()
    pose_array_msg.header.frame_id = "camera_link"

    # Object pose
    pose_obj = Pose()
    pose_obj.position.x = x_obj
    pose_obj.position.y = y_obj
    pose_obj.position.z = z_obj
    pose_obj.orientation.w = 1.0

    # Robot pose
    pose_blue = Pose()
    pose_blue.position.x = x_blue
    pose_blue.position.y = y_blue
    pose_blue.position.z = z_blue
    pose_blue.orientation.w = 1.0

    # Add the object pose to the PoseArray message
    pose_array_msg.poses.append(pose_obj)

    # Add the robot pose to the PoseArray message
    pose_array_msg.poses.append(pose_blue)

    # Publish the PoseArray message
    pose_array_pub.publish(pose_array_msg)


def ros_node():
    rospy.init_node('Object_localization', anonymous=True)

    # Subscribes to the following topics:
    # - RGB image from the camera
    # - Depth image from the camera
    # - Intrinsic parameters of the camera (fx,fy,cx,cy)

    # TODO
    # Add the topics to which the program needs to be subscribed. Follow the example of how to
    # subscribe to the "/camera/color/image_raw" topic to obtaing the RGB image.
    # The subscribers to obtain the depth image and the intrinsic parameters of the camera must be implemented.

    # -------------------------------------------------------------------------
    # BLOCK 12: ROS topic configuration.
    # The default topics match the simulated Realsense camera. They can also be
    # overridden from rosrun using private parameters.
    # -------------------------------------------------------------------------

    color_image_topic = rospy.get_param("~color_image_topic", "/camera/color/image_raw")
    depth_image_topic = rospy.get_param("~depth_image_topic", "/camera/depth/image_raw")
    camera_info_topic = rospy.get_param("~camera_info_topic", "/camera/color/camera_info")

    rospy.loginfo("Subscribing to RGB image topic: %s", color_image_topic)
    rospy.loginfo("Subscribing to depth image topic: %s", depth_image_topic)
    rospy.loginfo("Subscribing to camera info topic: %s", camera_info_topic)

    color_image_sub = rospy.Subscriber(color_image_topic, Image, color_image_callback)
    depth_image_sub = rospy.Subscriber(depth_image_topic, Image, depth_image_callback)  # Corresponding callback:  depth_image_callback
    camera_info_sub = rospy.Subscriber(camera_info_topic, CameraInfo, camera_info_callback)  # Corresponding callback:  camera_info_callback

    # global variables
    global filtered_obj_pub, filtered_blue_pub, pose_array_pub

    # -------------------------------------------------------------------------
    # BLOCK 13: ROS publishers.
    # These topics allow checking segmentation masks and object/robot 3D positions.
    # -------------------------------------------------------------------------

    # Define publishers (filtered images and objects poses)
    filtered_obj_pub = rospy.Publisher('/filtered_image/object', Image, queue_size=1)
    filtered_blue_pub = rospy.Publisher('/filtered_image/robot', Image, queue_size=1)
    pose_array_pub = rospy.Publisher('/pose_array', PoseArray, queue_size=10)

    rospy.spin()


if __name__ == '__main__':
    try:
        ros_node()
    except rospy.ROSInterruptException:
        pass