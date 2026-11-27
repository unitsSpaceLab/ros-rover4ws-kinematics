#!/usr/bin/env python3

"""
  @author Matteo Caruso
  @email matteo.caruso@phd.units.it
  @email matteo.caruso1993@gmail.com
"""


import rclpy
from rclpy.node import Node
import matplotlib.pyplot as plt
import math
import numpy as np
import quaternion
import re
import rclpy.parameter
from std_srvs.srv import Trigger
from geometry_msgs.msg import Twist
from std_msgs.msg import Header
from robot4ws_msgs.msg import DynamixelParameters1  # alternative to Actuators msg
from actuator_msgs.msg import Actuators             # alternative to DynamixelParameters1 msg
from robot4ws_msgs.srv import KinematicMode
from rover4ws_kinematics.src.modes.carLike import CarLike
from rover4ws_kinematics.src.modes.symmetricAckermann import SymmetricAckermann
from rover4ws_kinematics.src.modes.outerAckermann import OuterAckermann
from rover4ws_kinematics.src.modes.innerAckermann import InnerAckermann
from rover4ws_kinematics.src.modes.fullAckermann import FullAckermann
from rover4ws_kinematics.src.modes.parallel_steer_ackermann import ParallelAckermann
from rover4ws_kinematics.src.modes.parallelDrive import LateralDrive
from rover4ws_kinematics.src.modes.pureInplaceRotation import InplaceRotation
from robot4ws_kinematics.rviz_visualizer import RvizVisualizer



class RoverKinematicNode(Node):
    def __init__(self):
        self.valid_modes = ['car_like','symmetric_ackermann', 'outer_ackermann','inner_ackermann','full_ackermann','parallel_ackermann','lateral_drive','in_place_rotation']
        self.animation = False
        self.plot_trigger = False

        super().__init__('kinematic_node')
        self.declare_parameters(
            namespace='',
            parameters=[
                ('base_frame', 'Archimede_base_link'),
                ('wheel_frame', 'Archimede_fl_wheel'),
                ('drive_mode', 'symmetric_ackermann'),
                ('max_wheel_speed', 10.0),
                ('wheel_radius', 0.085),
                ('wheel_width', 0.01),
                ('angle_crit', math.pi/6),
                ('angle_max', math.pi/2),
                ('len_x_leg', 0.36574),
                ('len_y_leg', 0.2215),
                ('wheels_limits.fl_wheel', [-math.pi/2, +math.pi/6]),
                ('wheels_limits.bl_wheel', [-math.pi/6, +math.pi/2]),
                ('wheels_limits.fr_wheel', [-math.pi/6, +math.pi/2]),
                ('wheels_limits.br_wheel', [-math.pi/2, +math.pi/6]),
                ('use_dynamixel_msg', False),
            ],
        )

        # Get node parameters
        self._params = dict()
        self._getParameters()

        self.useDynamixelMsg = self._params['use_dynamixel_msg'] # use actuator_msgs/msg/Actuators (False) or robot4ws_msgs/msg/DynamixelParameters1 (True) message type

        # Reset kinematics controller
        self.reset()

        # Initialize publisher
        if self.useDynamixelMsg:
            self.cmd_publisher = self.create_publisher(DynamixelParameters1, 'cmd_vel_motors', 10)
            self.cmd_pub_msg = DynamixelParameters1()
        else:
            self.cmd_publisher = self.create_publisher(Actuators, 'cmd_vel_motors', 10)
            self.cmd_pub_msg = Actuators()
            self.cmd_pub_msg.velocity = [0.0] *4
            self.cmd_pub_msg.position = [0.0] *4

        self.cmd_pub_msg.header = Header()

        # Initialize subscriber
        self.cmd_subscriber = self.create_subscription(Twist, 'cmd_vel', self._cmd_sub_callback, 1)
        #self.reset_subscriber = self.create_subscription(Empty, 'kinematics_reset', self.reset)

        # Initialize service
        self.mode_change_service = self.create_service(KinematicMode, 'change_kinematic_mode', self.changeKinematicMode)
        self.animate_service = self.create_service(Trigger, 'plot_trigger', self._updatePlot)

        # Start listener for tf, NOT used in real rover, might remain unused
        # self.updateGeometry()

        self.get_logger().info('rover kinematic_node started')


    def updateGeometry(self):
        # NOT used in real rover, might remain unused
        base_frame = self._params["base_frame"]
        wheel_frame = self._params["wheel_frame"]
        # print("Updating geometry")
        link_states = rospy.wait_for_message("/gazebo/link_states", LinkStates) #TO DO: upgrade to ros2
        # print("Geometry updated")
        # print(link_states.name)
        counter = 0
        base_frame_ID = None
        wheel_frame_ID = None
        for n, item in enumerate(link_states.name):
            if base_frame in item:
                print("Found link [%s] in position [%d]"%(base_frame, n))
                base_frame_ID = n
                counter+=1
            elif wheel_frame in item:
                print("Found link [%s] in position [%d]"%(wheel_frame, n))
                wheel_frame_ID = n
                counter+=1

            if counter > 1:
                break

        # Get pose
        # print(link_states.pose[base_frame_ID])
        # print(link_states.pose[wheel_frame_ID])

        # Get orientation in Euler angles
        base_frame_quat = np.quaternion(link_states.pose[base_frame_ID].orientation.w, 
            link_states.pose[base_frame_ID].orientation.x, 
            link_states.pose[base_frame_ID].orientation.y, 
            link_states.pose[base_frame_ID].orientation.z)
        wheel_frame_quat = np.quaternion(link_states.pose[wheel_frame_ID].orientation.w, 
            link_states.pose[wheel_frame_ID].orientation.x, 
            link_states.pose[wheel_frame_ID].orientation.y, 
            link_states.pose[wheel_frame_ID].orientation.z)
        base_rotM = quaternion.as_rotation_matrix(base_frame_quat)
        wheel_rotM = quaternion.as_rotation_matrix(wheel_frame_quat)
        base_frame_x_rot = np.matmul(base_rotM, np.array([[1, 0, 0]]).T)
        base_frame_y_rot = np.matmul(base_rotM, np.array([[0, 1, 0]]).T)
        basePosition = np.array([[
            link_states.pose[base_frame_ID].position.x, 
            link_states.pose[base_frame_ID].position.y, 
            link_states.pose[base_frame_ID].position.z]]).T
        wheelPosition = np.array([[
            link_states.pose[wheel_frame_ID].position.x, 
            link_states.pose[wheel_frame_ID].position.y, 
            link_states.pose[wheel_frame_ID].position.z]]).T
        baseToWheelVector = wheelPosition - basePosition
        baseToWheelVector_proj_x = np.dot(baseToWheelVector.T, base_frame_x_rot)
        baseToWheelVector_proj_y = np.dot(baseToWheelVector.T, base_frame_y_rot)
        # print(baseToWheelVector_proj_x)
        # print(baseToWheelVector_proj_y)

        # Save to params
        self._params["len_x_leg"] = baseToWheelVector_proj_x[0,0]
        self._params["len_y_leg"] = baseToWheelVector_proj_y[0,0]


    def changeKinematicMode(self,req,resp):
        if req.requested_kinematic_mode not in self.valid_modes:
            self.get_logger().info('The selected kinematic mode: ('+req.requested_kinematic_mode+') is not valid. Skipping...')
            resp.flag = False
        else:
            # Reset currently in use kinematics controller
            self.get_logger().info('Kinematic mode changed to the requested mode (' + req.requested_kinematic_mode +') successfully')
            self.current_mode = req.requested_kinematic_mode
            new_mode = rclpy.parameter.Parameter('drive_mode',rclpy.Parameter.Type.STRING, req.requested_kinematic_mode)
            self.set_parameters([new_mode])
            resp.flag = True

        return resp


    def _getParameters(self):
        # Look for ROS parameters
        for par_name, par_obj in self.get_parameters_by_prefix('').items():
            if not (re.search('wheels_limits.+',par_name) or par_name == 'use_sim_time'):
                self._params[par_name] = par_obj.value

        self._params['wheels_limits'] = dict()
        for par_name, par_obj in self.get_parameters_by_prefix('wheels_limits').items():
            self._params['wheels_limits'][par_name] = par_obj.value


    def _updatePlot(self,req,resp):
        plt.close('all')

        if not self.animation: # 1st time call
            self.animation = True
            # TO DO (maybe): calling rviz directly from here
        else:
            self.plot_timer.destroy()
            self.visualizer = None

        self.visualizer = RvizVisualizer(self)
        self.plot_timer = self.create_timer(0.1, self.visualizer.run)
        resp.success = True
        return resp


    def reset(self):
        if self.useDynamixelMsg:
            self.cmd_pub_msg = DynamixelParameters1()
            self.last_cmd_pub_msg = DynamixelParameters1()
        else:
            self.cmd_pub_msg = Actuators()
            self.last_cmd_pub_msg = Actuators()

        self.last_cmd_vel_msg = Twist()
        self.current_mode = self._params['drive_mode']
        self.visualizer = None

        self.controller_map = {
            'car_like': CarLike(config_override=self._params),
            'symmetric_ackermann': SymmetricAckermann(config_override=self._params),
            'outer_ackermann': OuterAckermann(config_override=self._params),
            'inner_ackermann': InnerAckermann(config_override=self._params),
            'full_ackermann': FullAckermann(config_override=self._params),
            'parallel_ackermann': ParallelAckermann(config_override=self._params),
            'lateral_drive': LateralDrive(config_override=self._params),
            'in_place_rotation': InplaceRotation(config_override=self._params)
        }


    def _cmd_sub_callback(self, data):
        self.last_cmd_vel_msg = data
        vels = [data.linear.x, data.linear.y, data.angular.z]
        speeds, steers = self.controller_map[self.current_mode].kinematicsStep(vels, update_speeds=False, get_output=True)

        # Now we need to sort 
        self.cmd_pub_msg.header.stamp = self.get_clock().now().to_msg()
        if self.useDynamixelMsg:
            self.cmd_pub_msg.one_primary = speeds[3]
            self.cmd_pub_msg.two_primary = speeds[1]
            self.cmd_pub_msg.three_primary = speeds[2]
            self.cmd_pub_msg.four_primary = speeds[0]

            self.cmd_pub_msg.five_primary = steers[3]
            self.cmd_pub_msg.six_primary = steers[1]
            self.cmd_pub_msg.seven_primary = steers[2]
            self.cmd_pub_msg.eight_primary = steers[0]
        else:
            self.cmd_pub_msg.velocity[0] = speeds[3]
            self.cmd_pub_msg.velocity[1] = speeds[1]
            self.cmd_pub_msg.velocity[2] = speeds[2]
            self.cmd_pub_msg.velocity[3] = speeds[0]

            self.cmd_pub_msg.position[0] = steers[3]
            self.cmd_pub_msg.position[1] = steers[1]
            self.cmd_pub_msg.position[2] = steers[2]
            self.cmd_pub_msg.position[3] = steers[0]

        # Publish
        self.cmd_publisher.publish(self.cmd_pub_msg)

        self.last_cmd_pub_msg = self.cmd_pub_msg



def main() -> None:
    rclpy.init()
    node = RoverKinematicNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()



if __name__ == '__main__':
    main()
