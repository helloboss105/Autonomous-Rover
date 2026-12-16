#!/usr/bin/env python3
import math, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as sensor
from geometry_msgs.msg import Twist,TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState,LaserScan,Image,CompressedImage,Imu
from tf2_ros import TransformBroadcaster
from cv_bridge import CvBridge

def velocity(left,right):
    return .075*(left+right)/2,.075*(right-left)/.506

class Motion(Node):
    def __init__(self):
        super().__init__('field_motion')
        self.auto=self.declare_parameter('mode','manual').value=='nav'
        self.last=None
        self.x=self.y=self.h=0.
        self.cmd=Twist()
        self.when=self.scan_time=self.imu_time=-100.
        self.clear=False
        self.tf=TransformBroadcaster(self)
        self.odom=self.create_publisher(Odometry,'/odom',10)
        self.drive=self.create_publisher(Twist,'/rover/drive',1)
        self.jpeg=self.create_publisher(CompressedImage,'/mission/jpeg',sensor)
        self.bridge=CvBridge()
        for cls,topic,cb in [(Twist,'/cmd_vel' if self.auto else '/teleop',self.command),(JointState,'/joint_states',self.joints),(LaserScan,'/scan',self.scan),(Image,'/front/image_raw',self.video),(Imu,'/imu',self.imu)]:
            self.create_subscription(cls,topic,cb,sensor)
        self.create_timer(.05,self.tick)

    def video(self,m):
        out=self.bridge.cv2_to_compressed_imgmsg(self.bridge.imgmsg_to_cv2(m,'bgr8'),dst_format='jpg')
        out.header=m.header
        self.jpeg.publish(out)

    def command(self,m):
        self.cmd=m
        self.when=time.monotonic()

    def imu(self,m):
        q=m.orientation
        self.level=1-2*(q.x*q.x+q.y*q.y)>math.cos(math.radians(22))
        self.imu_time=time.monotonic()

    def scan(self,m):
        valid=[v for v in m.ranges if v>=m.range_min]
        self.clear=bool(valid) and min(valid)>.56
        self.scan_time=time.monotonic()

    def tick(self):
        t=time.monotonic()
        out=Twist()
        ok=not self.auto or (t-self.scan_time<.6 and t-self.imu_time<.6 and self.level and self.clear)
        v,w=self.cmd.linear.x,self.cmd.angular.z
        if ok and t-self.when<.55 and math.isfinite(v) and math.isfinite(w):
            out.linear.x=max(-.32,min(.32,v))
            w=max(-.55,min(.55,w))
            if abs(v)<.01:
                out.linear.x=0.
                out.angular.y=-w
            else:
                out.angular.z=w
        self.drive.publish(out)

    def joints(self,m):
        speeds=dict(zip(m.name,m.velocity))
        try:
            v,w=velocity(*(speeds['middle_wheel_joint_'+i] for i in ['left','right']))
        except KeyError:
            return
        stamp=m.header.stamp
        t=stamp.sec+stamp.nanosec*1e-9
        dt=0 if self.last is None else t-self.last
        self.last=t
        if not (0<=dt<.5 and math.isfinite(v+w)):return
        self.x+=v*dt*math.cos(self.h+w*dt/2)
        self.y+=v*dt*math.sin(self.h+w*dt/2)
        self.h+=w*dt
        o=Odometry()
        o.header.stamp=stamp
        o.header.frame_id='odom'
        o.child_frame_id='base_footprint'
        p=o.pose.pose
        p.position.x,p.position.y=self.x,self.y
        p.orientation.z,p.orientation.w=math.sin(self.h/2),math.cos(self.h/2)
        o.twist.twist.linear.x,o.twist.twist.angular.z=v,w
        self.odom.publish(o)
        tr=TransformStamped()
        tr.header=o.header
        tr.child_frame_id=o.child_frame_id
        tr.transform.translation.x,tr.transform.translation.y=self.x,self.y
        tr.transform.rotation=p.orientation
        self.tf.sendTransform(tr)

if __name__=='__main__':
    rclpy.init()
    node=Motion()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():
            node.drive.publish(Twist())
            rclpy.shutdown()
