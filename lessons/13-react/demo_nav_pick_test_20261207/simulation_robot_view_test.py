"""SIMULATION ONLY visual marker driven by mock odometry; no motion/action publisher."""
import os,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from nav2_sim_port import simulation_environment,verify_supervisor
simulation_environment();verify_supervisor(os.environ)
import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker
rclpy.init();n=rclpy.create_node('simulation_visual_only');pub=n.create_publisher(Marker,'/demo_visual/robot',10)
def on_odom(m):
    a=Marker();a.header=m.header;a.ns='SIMULATION_NOT_PHYSICAL';a.id=1;a.type=Marker.CUBE;a.action=Marker.ADD
    a.pose=m.pose.pose;a.pose.position.z=.09;a.scale.x=.33;a.scale.y=.32;a.scale.z=.18
    a.color.r=.9;a.color.g=.2;a.color.b=.15;a.color.a=1.;pub.publish(a)
n.create_subscription(Odometry,'/odom',on_odom,qos_profile_sensor_data)
try:rclpy.spin(n)
except KeyboardInterrupt:pass
finally:n.destroy_node();rclpy.shutdown()
