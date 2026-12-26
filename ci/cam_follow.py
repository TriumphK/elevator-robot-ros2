#!/usr/bin/env python3
# 让 Gazebo 界面的相机跟着机器人所在的高度走，截图用
import math,subprocess,sys,rclpy,time,threading
from rclpy.node import Node
from nav_msgs.msg import Odometry
X,Y,DZ,PITCH,YAW=map(float,sys.argv[1:6])
z=[0.0]
rclpy.init();n=Node('cam_follow');n.create_subscription(Odometry,'/sim/odom',lambda m:z.__setitem__(0,m.pose.pose.position.z),10)
threading.Thread(target=lambda:rclpy.spin(n),daemon=True).start()
def quat(p,y):
    cy,sy,cp,sp=math.cos(y/2),math.sin(y/2),math.cos(p/2),math.sin(p/2)
    return (-sp*sy,sp*cy,cp*sy,cp*cy)
last=None
while True:
    if last is None or abs(z[0]-last)>0.05:
        last=z[0];q=quat(PITCH,YAW)
        r=subprocess.run(['gz','service','-s','/gui/move_to/pose','--reqtype','gz.msgs.GUICamera','--reptype','gz.msgs.Boolean','--timeout','2000','--req',
          f'pose: {{position: {{x: {X}, y: {Y}, z: {last+DZ}}}, orientation: {{x: {q[0]}, y: {q[1]}, z: {q[2]}, w: {q[3]}}}}}'],capture_output=True,text=True)
        print(time.strftime('%T'),round(last,2),r.stdout.strip(),r.stderr.strip()[:200],flush=True)
    time.sleep(0.3)
