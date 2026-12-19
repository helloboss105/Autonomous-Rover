#!/usr/bin/env python3
"""GPS-free ROS 2 planning node. Motion output is opt-in for the OSR simulator."""
import argparse,time,math
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data as sensor,QoSProfile,DurabilityPolicy
from geometry_msgs.msg import PoseStamped,Twist,PointStamped
from nav_msgs.msg import Path as Route,OccupancyGrid
from sensor_msgs.msg import LaserScan,CompressedImage,Imu
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer,TransformListener,TransformException
from planner import Grid,select,wrap,CrossingGuard
from mission import read
from vision import features,warning

def seconds(stamp):
    return stamp.sec+stamp.nanosec*1e-9

def pose2(t):
    p,q=t.transform.translation,t.transform.rotation
    return np.array([p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))])

class Rover(Node):
    def __init__(self,a):
        super().__init__('osr_rl')
        self.args=a
        self.model=np.load(Path(__file__).with_name('policy.npy'),allow_pickle=False)
        mission=read(a.mission)
        self.grid=Grid(a.map,mission['hazards'])
        self.goals=list(mission['goals'])
        self.tf=Buffer()
        self.listener=TransformListener(self.tf,self)
        self.pool=ThreadPoolExecutor(max_workers=1)
        self.future=None
        self.route=None
        self.retry=0.
        self.last_plan=-100.
        self.data={}
        self.ref=None
        self.armed=False
        self.state=''
        self.fault=None
        self.progress=None
        self.points=np.empty((0,2))
        self.clouds=[]
        self.scans=[]
        self.guard=CrossingGuard()
        self.mask=0
        self.path_pub=self.create_publisher(Route,'/rl/global_path',1)
        self.arc_pub=self.create_publisher(Route,'/rl/local_path',1)
        self.status_pub=self.create_publisher(String,'/rl/status',1)
        self.pub=self.create_publisher(Twist,'/teleop' if a.drive_sim else '/rl/preview_cmd',1)
        latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub=self.create_publisher(OccupancyGrid,'/rl/prior',latched)
        for topic,typ in [('/scan',LaserScan),('/imu',Imu),('/mission/jpeg',CompressedImage)]:
            self.create_subscription(typ,topic,lambda m,k=topic:self.receive(k,m),sensor)
        self.create_subscription(PointStamped,'/clicked_point',self.append,10)
        for name in ('arm','stop','calibrate','clear'):
            self.create_service(Trigger,'/rl/'+name,getattr(self,name))
        self.create_timer(.10,self.tick)
        self.create_timer(2.,self.show_map)
        self.get_logger().info('Simulator /teleop enabled' if a.drive_sim else 'Preview only')

    def receive(self,k,m):
        self.data[k]=(time.monotonic(),m)
        if k=='/scan':self.scans=(self.scans+[m])[-6:]

    def show_map(self):
        m=OccupancyGrid()
        m.header.frame_id='map';m.header.stamp=self.get_clock().now().to_msg()
        m.info.width=self.grid.w;m.info.height=self.grid.h;m.info.resolution=self.grid.r
        m.info.origin.position.x,m.info.origin.position.y=map(float,self.grid.origin)
        m.info.origin.orientation.w=1.
        m.data=(self.grid.block.astype(np.int8)*100).ravel().tolist()
        self.map_pub.publish(m)

    def append(self,m):
        if m.header.frame_id!='map' or self.armed:
            self.get_logger().warn('Stop first and use map frame')
            return
        xy=[m.point.x,m.point.y]
        if np.isfinite(xy).all() and self.grid.valid(self.grid.static,np.array([xy])):
            self.goals.append(xy);self.get_logger().info(f'Queued {xy}')
        else:self.get_logger().warn('Rejected uncleared goal')

    def stop(self,req,res):
        self.armed=False;self.fault=None;self.pub.publish(Twist())
        self.route=None;self.future=None;self.progress=None
        self.path_pub.publish(self.path([]))
        res.success=True;res.message='Stopped'
        return res

    def clear(self,req,res):
        self.stop(req,res);self.goals.clear();res.message='Stopped and queue cleared'
        return res

    def calibrate(self,req,res):
        self.stop(req,res)
        try:
            self.ref=features(bytes(self.fresh('/mission/jpeg').data))
            res.success=True;res.message='Reference recorded. Check ground before arming.'
        except Exception as exc:res.message=str(exc)
        return res

    def arm(self,req,res):
        if self.ref is None or not self.goals:
            res.message='Calibrate on clear ground and queue a goal first';return res
        if self.args.drive_sim and (not self.get_parameter('use_sim_time').value or self.count_publishers('/teleop')!=1):
            res.message='Requires simulation time and exclusive /teleop';return res
        self.armed=True;self.progress=None;self.fault=None
        res.success=True;res.message='Armed with sensor checks'
        return res

    def fresh(self,topic):
        if topic not in self.data:raise ValueError('Waiting '+topic)
        received,m=self.data[topic]
        age=self.get_clock().now().nanoseconds*1e-9-seconds(m.header.stamp)
        if time.monotonic()-received>.65 or not -.1<=age<.65:raise ValueError('Stale '+topic)
        return m

    def path(self,pts):
        msg=Route();msg.header.frame_id='map';msg.header.stamp=self.get_clock().now().to_msg()
        for x,y in pts:
            p=PoseStamped();p.header=msg.header
            p.pose.position.x=float(x);p.pose.position.y=float(y);p.pose.orientation.w=1.
            msg.poses.append(p)
        return msg

    def sensors(self):
        scan=self.fresh('/scan')
        imu=self.fresh('/imu')
        img=self.fresh('/mission/jpeg')
        q=imu.orientation
        if not .9<q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z<1.1 or 1-2*(q.x*q.x+q.y*q.y)<.96:
            raise ValueError('IMU invalid or tilted')
        self.mask=warning(features(bytes(img.data)),self.ref)
        tf=self.tf.lookup_transform('map','base_footprint',Time())
        if not -.7<self.get_clock().now().nanoseconds*1e-9-seconds(tf.header.stamp)<.6:
            raise ValueError('Stale pose')
        pose=pose2(tf)
        for candidate in reversed(self.scans):
            if self.get_clock().now().nanoseconds*1e-9-seconds(candidate.header.stamp)>.42:break
            try:
                laser=pose2(self.tf.lookup_transform('map',candidate.header.frame_id,Time.from_msg(candidate.header.stamp)))
                scan=candidate
                break
            except TransformException:continue
        else:raise ValueError('Waiting for time-aligned laser transform')
        r=np.asarray(scan.ranges)
        if len(r)<90 or abs(scan.angle_increment)*len(r)<6 or np.mean(r>=scan.range_min)<.85:
            raise ValueError('Need valid 360-degree scan')
        angles=laser[2]+scan.angle_min+np.arange(len(r))*scan.angle_increment
        ok=(r>=scan.range_min)&(r<min(5.,scan.range_max-.025))
        pts=laser[:2]+r[ok,None]*np.stack([np.cos(angles[ok]),np.sin(angles[ok])],axis=1)
        t=seconds(scan.header.stamp)
        self.clouds=[(s,p) for s,p in self.clouds if 0<t-s<.45]
        self.clouds.append((t,pts))
        self.points=np.vstack([p for _,p in self.clouds])
        if self.guard.hold(t,pts,pose):raise ValueError("Yielding to crossing object")
        if not np.isfinite(pose).all():raise ValueError('Invalid pose')
        if len(self.points) and np.min(np.linalg.norm(self.points-pose[:2],axis=1))<.73:
            raise ValueError('Proximity stop')
        return pose

    def solve(self,start,goal,pts):
        blocked=self.grid.overlay(pts)
        return self.grid.route(start,goal,blocked),blocked

    def step(self):
        if not self.armed:raise ValueError(self.fault or 'Stopped')
        if self.args.drive_sim and self.count_publishers('/teleop')!=1:
            self.armed=False;raise ValueError('Second command publisher')
        pose=self.sensors()
        if self.mask&2:
            self.armed=False
            raise ValueError('Central image anomaly. Inspect, mark exclusion, then replan.')
        goal=self.goals[0]
        if np.linalg.norm(pose[:2]-goal)<.24:
            self.goals.pop(0);self.route=None;self.future=None;self.progress=None
            self.path_pub.publish(self.path([]))
            if not self.goals:self.armed=False
            raise ValueError('Goal reached. Remaining '+str(len(self.goals)))
        now=self.get_clock().now().nanoseconds*1e-9
        if self.future is not None:
            if not self.future.done():raise ValueError('Planning')
            fut,self.future=self.future,None
            self.retry=now+.6
            self.route,self.blocked=fut.result()
            self.path_pub.publish(self.path(self.route))
            self.last_plan=now
        if self.route is not None and now-self.last_plan>1.:
            self.path_pub.publish(self.path(self.route))
            self.last_plan=now
        if self.route is not None and len(self.points):
            from scipy.spatial import cKDTree
            near=int(np.linalg.norm(self.route-pose[:2],axis=1).argmin())
            if cKDTree(self.points).query(self.route[near:])[0].min()<.64:
                self.route=None
        if self.route is None:
            if now>=self.retry:
                self.future=self.pool.submit(self.solve,pose[:2].copy(),goal,self.points.copy())
                self.path_pub.publish(self.path([]))
            raise ValueError('Replanning')
        if self.progress is None or np.linalg.norm(self.progress[1]-pose[:2])>.13:
            self.progress=(now,pose[:2].copy())
        if now-self.progress[0]>12:
            self.armed=False;raise ValueError('Stalled, inspect route')
        try:
            action,arc,state=select(self.model,self.grid,self.blocked,pose,self.route,self.points,self.mask)
        except ValueError:
            self.route=None;raise
        self.arc_pub.publish(self.path(arc))
        cmd=Twist();cmd.linear.x,cmd.angular.z=map(float,action)
        return cmd,'Tracking '+str(goal)+' visual mask '+str(state[2])

    def tick(self):
        try:cmd,status=self.step()
        except Exception as exc:
            cmd=Twist();status=str(exc)
            self.arc_pub.publish(self.path([]))
            if not isinstance(exc,(ValueError,TransformException)):self.armed=False
        if not self.armed:self.fault=status
        self.pub.publish(cmd)
        if self.state!=status:
            self.state=status;self.get_logger().info(status)
        self.status_pub.publish(String(data=status))

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('map');parser.add_argument('mission')
    parser.add_argument('--drive-sim',action='store_true')
    args,rosargs=parser.parse_known_args()
    rclpy.init(args=rosargs)
    node=Rover(args)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():node.pub.publish(Twist())
        node.pool.shutdown(wait=False,cancel_futures=True)
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
