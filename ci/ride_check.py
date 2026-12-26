# 机器人停在轿厢里，按楼层上下，记录 IMU、气压、位置、激光、门
import math,sys,time,threading,os,io,base64,lzma
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu,FluidPressure,LaserScan,Image,PointCloud2
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32,Empty
from geometry_msgs.msg import Twist
from ros_gz_interfaces.msg import Float32Array
from rosgraph_msgs.msg import Clock
rclpy.init(); n=Node('ride_check',parameter_overrides=[Parameter('use_sim_time',value=True)])
S=lambda h:h.stamp.sec+h.stamp.nanosec*1e-9
imu=[];bar=[];odo=[];st=[];scans=[];clk=[0.0]; cnt={}
def c(k): cnt[k]=cnt.get(k,0)+1
n.create_subscription(Clock,'/clock',lambda m:clk.__setitem__(0,m.clock.sec+m.clock.nanosec*1e-9),Q)
n.create_subscription(Imu,'/imu',lambda m:(c('imu'),imu.append((S(m.header),m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z,m.angular_velocity.z))),Q)
n.create_subscription(FluidPressure,'/air_pressure',lambda m:(c('bar'),bar.append((S(m.header),m.fluid_pressure))),Q)
n.create_subscription(Odometry,'/sim/odom',lambda m:(c('odom'),odo.append((S(m.header),m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z,2*math.atan2(m.pose.pose.orientation.z,m.pose.pose.orientation.w)))),Q)
wod=[]
n.create_subscription(Odometry,'/odom',lambda m:(c('wheel'),wod.append((S(m.header),m.pose.pose.position.x,m.pose.pose.position.y))),Q)
n.create_subscription(Float32Array,'/elevator_sim/state',lambda m:(c('state'),st.append((clk[0],*m.data))),10)
n.create_subscription(LaserScan,'/scan_front',lambda m:(c('scan'),scans.append((S(m.header),np.array(m.ranges),m.angle_min,m.angle_increment))),Q)
n.create_subscription(PointCloud2,'/vlp_points',lambda m:c('vlp'),Q)
if os.environ.get('CAM'): n.create_subscription(Image,'/camera_front/image',lambda m:c('image'),Q); n.create_subscription(Image,'/camera_front/depth/image',lambda m:c('depth'),Q)
press=n.create_publisher(Int32,'/elevator_sim/press',10); opn=n.create_publisher(Empty,'/elevator_sim/open_door',10); vel=n.create_publisher(Twist,'/cmd_vel',5)
threading.Thread(target=lambda:rclpy.spin(n),daemon=True).start()
t0=time.time()
while (len(st)<5 or len(imu)<5 or len(scans)<2) and time.time()-t0<150: time.sleep(.2)
if not(odo and st and imu): print('没有数据',cnt); os._exit(1)
print('开始收到数据用时 %.0f s'%(time.time()-t0),cnt, 'odom',odo[-1] if odo else None,'state',st[-1] if st else None,flush=True)
def wait(sec):
    a=clk[0]; w=time.time()
    while clk[0]-a<sec and time.time()-w<sec*8+30: time.sleep(.02)
def until(f,sec):
    a=clk[0]; w=time.time()
    while clk[0]-a<sec and time.time()-w<sec*8+30:
        if f(): return clk[0]-a
        time.sleep(.02)
    return -1
N=['IDLE','OPENING','OPEN','CLOSING','STARTING','MOVING','STOPPING']
def front(): # 正前方 ±10° 的最近距离
    t,r,a,d=scans[-1]; i=int((-0.17-a)/d); j=int((0.17-a)/d); return float(np.min(r[i:j]))
wall=time.time(); s0=clk[0]
wait(5)
for f in (0,1,2):
    i0=len(imu); b0=np.mean([b[1] for b in bar[-20:]]); o0=odo[-1]
    press.publish(Int32(data=f)); t=until(lambda:st[-1][5]==5,20); a=until(lambda:st[-1][5]==2 and st[-1][4]==f,60)
    wait(1.0); seg=np.array([i for i in imu[i0:]]); z=seg[:,3]; b1=np.mean([b[1] for b in bar[-15:]])
    k=np.convolve(z,np.ones(5)/5,'same')[5:-5]
    print(f'到第 {f} 层: 起步 {t:.1f}s 到站开门 {a:.1f}s 高度 {st[-1][1]:.3f} 门 {st[-1][3]:.2f} | IMU az 平均 {z.mean():.3f} 最小 {z.min():.2f} 最大 {z.max():.2f} 平滑后 {k.min():.2f}~{k.max():.2f} | 气压变化 {b1-b0:.1f} Pa | 机器人平移 {math.hypot(odo[-1][1]-o0[1],odo[-1][2]-o0[2]):.4f} 转 {math.degrees(odo[-1][4]-o0[4]):.2f}° z {odo[-1][3]:.3f} | 前方 {front():.2f} m',flush=True)
    c0=until(lambda:st[-1][5] in(0,),20); wait(.3); print('   关门后前方 %.2f m, 关门用时 %.1f'%(front(),c0),flush=True)
print('实时率 %.2f'%((clk[0]-s0)/(time.time()-wall)),cnt,flush=True)
# 开出去：开门、前进
press.publish(Int32(data=2)); until(lambda:st[-1][3]>0.98,15)
m=Twist(); m.linear.x=0.4; a=clk[0]
while clk[0]-a<5.5: vel.publish(m); opn.publish(Empty()); time.sleep(.05)
vel.publish(Twist()); wait(1); print('出门以后 真实',[round(v,3) for v in odo[-1][1:]],'轮式',[round(v,3) for v in wod[-1][1:]],'门口被挡',st[-1][6] if len(st[-1])>6 else None,flush=True)
m.linear.x=-0.4; a=clk[0]
while clk[0]-a<5.5: vel.publish(m); opn.publish(Empty()); time.sleep(.05)
vel.publish(Twist()); wait(1); print('退回来 真实',[round(v,3) for v in odo[-1][1:]],'轮式',[round(v,3) for v in wod[-1][1:]],flush=True)
np.savez_compressed(os.environ['OUT']+'/ride.npz',imu=np.array(imu),bar=np.array(bar),odo=np.array(odo),st=np.array([s[:7] for s in st]),scan=np.array([s[1] for s in scans[::10]],dtype=np.float32),scant=np.array([s[0] for s in scans[::10]]),wod=np.array(wod))
os._exit(0)
