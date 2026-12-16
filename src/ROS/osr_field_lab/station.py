#!/usr/bin/env python3
"""Shadow-mode Q-learning experiment. No drive publisher."""
import math, random
import numpy as np

def train(seed=17):
    rng=random.Random(seed)
    q=np.zeros((7,8,8,5))
    for _ in range(100000):
        b,laser,vision=rng.randrange(7),rng.randrange(8),rng.randrange(8)
        a=rng.randrange(5)
        k=min(2,max(0,a-1))
        blocked=a in (1,2,3) and laser&(1<<k)
        rough=a in (1,2,3) and vision&(1<<k)
        nxt=max(0,min(6,b-(a-2)))
        reward=-8 if blocked else (1.4 if 1<=a<=3 else -.3)-.65*abs(nxt-3)-(1.8 if rough else 0)
        future=0 if blocked else .65*q[nxt,rng.randrange(8),rng.randrange(8)].max()
        q[b,laser,vision,a]+=.15*(reward+future-q[b,laser,vision,a])
    return q

def terrain(img):
    patches=np.array_split(img[len(img)//2:].astype(float),3,axis=1)
    return sum(1<<i for i,p in enumerate(reversed(patches)) if np.mean(abs(p-p[-12:].mean((0,1))))>35)

def main():
    import cv2,rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data as sensor
    from nav_msgs.msg import Path
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import CompressedImage,LaserScan
    from tf2_ros import Buffer,TransformListener,TransformException
    q=train()
    rclpy.init()
    node=Node('station')
    tf=Buffer()
    listener=TransformListener(tf,node)
    latest={}
    pub=node.create_publisher(Path,'/suggested_arc',1)
    def frame(m):
        img=cv2.imdecode(np.frombuffer(m.data,np.uint8),1)
        if img is None:return
        mask=terrain(img)
        arc=Path()
        arc.header=m.header
        arc.header.frame_id='base_footprint'
        label='Waiting for scan and route'
        try:
            scan=latest['scan']
            path=latest['path']
            now=node.get_clock().now().nanoseconds/1e9
            def fresh(h,limit):return 0<=now-h.stamp.sec-h.stamp.nanosec/1e9<limit
            if not (fresh(m.header,.5) and fresh(scan.header,.5) and fresh(path.header,3.)):raise ValueError()
            trans=tf.lookup_transform('base_footprint',path.header.frame_id,rclpy.time.Time()).transform
            rot=trans.rotation
            angle=2*math.atan2(rot.z,rot.w)
            def local(p):
                x,y=p.pose.position.x,p.pose.position.y
                return (x*math.cos(angle)-y*math.sin(angle)+trans.translation.x,x*math.sin(angle)+y*math.cos(angle)+trans.translation.y)
            pts=[local(p) for p in path.poses]
            start=min(range(len(pts)),key=lambda i:math.hypot(*pts[i]))
            x,y=next((p for p in pts[start:] if math.hypot(*p)>1.),pts[-1])
            b=max(0,min(6,3+round(math.atan2(y,x)/.35)))
            sectors=[[],[],[]]
            for i,r in enumerate(scan.ranges):
                a=scan.angle_min+i*scan.angle_increment
                if abs(a)<1.05 and r>=scan.range_min:sectors[int(a>.3)+int(a>-.3)].append(r)
            laser=sum(1<<j for j,s in enumerate(sectors) if not s or min(s)<1.15)
            a=next(int(j) for j in np.argsort(-q[b,laser,mask]) if j in (0,4) or not laser&(1<<(int(j)-1)))
            v,w=[(0.,-.45),(.25,-.34),(.25,0.),(.25,.34),(0.,.45)][a]
            label=f'SHADOW  v {v:.2f}  yaw {w:.2f}  image {mask}  laser {laser}'
            x=y=h=0.
            for _ in range(20):
                h+=.1*w
                x+=.1*v*math.cos(h)
                y+=.1*v*math.sin(h)
                p=PoseStamped()
                p.header=arc.header
                p.pose.position.x,p.pose.position.y=x,y
                p.pose.orientation.z,p.pose.orientation.w=math.sin(h/2),math.cos(h/2)
                arc.poses.append(p)
        except (KeyError,ValueError,TransformException):pass
        pub.publish(arc)
        cv2.putText(img,label,(8,26),cv2.FONT_HERSHEY_SIMPLEX,.53,(0,255,255),2)
        cv2.imshow('OSR station',img)
        cv2.waitKey(1)
    node.create_subscription(CompressedImage,'/mission/jpeg',frame,sensor)
    node.create_subscription(LaserScan,'/scan',lambda m:latest.update(scan=m),sensor)
    node.create_subscription(Path,'/plan',lambda m:latest.update(path=m),sensor)
    rclpy.spin(node)

if __name__=='__main__':main()
