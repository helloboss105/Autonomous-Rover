#!/usr/bin/env python3
import math,time,rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator,TaskResult
from rclpy.parameter import Parameter

def main():
    rclpy.init()
    nav=BasicNavigator()
    nav.set_parameters([Parameter('use_sim_time',value=True)])
    for x,y,yaw in [(6.,0.,0.),(13.,0.,0.),(20.,0.,0.)]:
        goal=PoseStamped()
        goal.header.frame_id='map'
        goal.header.stamp=nav.get_clock().now().to_msg()
        goal.pose.position.x,goal.pose.position.y=x,y
        goal.pose.orientation.z,goal.pose.orientation.w=math.sin(yaw/2),math.cos(yaw/2)
        if nav.goToPose(goal) is False:raise SystemExit('Goal rejected')
        start=time.monotonic()
        while not nav.isTaskComplete():
            if time.monotonic()-start>300:
                nav.cancelTask()
                raise SystemExit('Goal timeout')
        if nav.getResult()!=TaskResult.SUCCEEDED:raise SystemExit('Mission halted')
        print('Reached',x,y)
    rclpy.shutdown()
if __name__=='__main__':main()
