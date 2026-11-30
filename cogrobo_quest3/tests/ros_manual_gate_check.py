"""Opt-in integration check. Run with ROS_DOMAIN_ID=119 to isolate it from the simulation."""
import json
import base64
import os
from pathlib import Path
import socket
import ssl
import subprocess
import tempfile
import threading
import time

if os.environ.get('ROS_DOMAIN_ID') != '119':
    raise SystemExit('This synthetic check must use isolated ROS_DOMAIN_ID=119.')
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped
from trajectory_msgs.msg import JointTrajectory

root=Path(__file__).resolve().parents[1]
frames=json.loads((Path.home()/'cogrobo_proj/strawberry_sim_ws/src/strawberry_greenhouse_sim/config/vr_visual_frames.json').read_text())
rclpy.init()

class Fixture(Node):
    def __init__(self):
        super().__init__('quest_synthetic_fixture')
        self.mode='manual'; self.commands=[]; self.automatic_enabled=False
        self.clock=self.create_publisher(Clock,'/clock',10)
        self.tf=self.create_publisher(TFMessage,'/tf',100)
        self.joints=self.create_publisher(JointState,'/joint_states',10)
        self.mode_pub=self.create_publisher(String,'/strawberry/control_mode',10)
        self.description=self.create_publisher(String,'/robot_description',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.description.publish(String(data='<robot name="fixture"><joint name="head_1_joint"><limit lower="-1.3" upper="1.3" velocity="3" /></joint><joint name="head_2_joint"><limit lower="-.9" upper=".6" velocity="3" /></joint></robot>'))
        self.create_subscription(JointTrajectory,'/head_controller/joint_trajectory',lambda m:self.commands.append(m),10)
        self.create_timer(.04,self.tick)
    def tick(self):
        stamp=self.get_clock().now().to_msg()
        self.clock.publish(Clock(clock=stamp))
        transforms=[]
        for name in frames:
            tf=TransformStamped(); tf.header.stamp=stamp; tf.header.frame_id='gazebo_world'; tf.child_frame_id=name
            tf.transform.rotation.w=1.; transforms.append(tf)
        self.tf.publish(TFMessage(transforms=transforms))
        self.joints.publish(JointState(name=['head_1_joint','head_2_joint'],position=[.1,-.3]))
        self.mode_pub.publish(String(data=json.dumps({'mode':self.mode,'pending':'','automaticEnabled':self.automatic_enabled})))

fixture=Fixture()
executor=SingleThreadedExecutor()
executor.add_node(fixture)
spinner=threading.Thread(target=executor.spin,daemon=True); spinner.start()
process=None
renderer=None
render_done=threading.Event()
render_thread=None
try:
    with tempfile.TemporaryDirectory(prefix='quest-gate-check-') as temporary:
        identity=Path(temporary)
        process=subprocess.Popen(['python3',str(root/'host/quest_bridge.py'),'--port','15111',
                                  '--identity',str(identity),'--allow-head-control'],
                                 stdout=subprocess.DEVNULL,stderr=subprocess.PIPE)
        end=time.monotonic()+15
        while not (identity/'quest-connection.json').exists() and time.monotonic()<end: time.sleep(.1)
        config=json.loads((identity/'quest-connection.json').read_text())
        context=ssl.create_default_context(cafile=str(identity/'server.crt')); context.check_hostname=False
        time.sleep(2)
        # A live PC video stream is required before head control can be enabled.
        import cv2
        import numpy as np
        image=base64.b64encode(cv2.imencode('.jpg',np.zeros((2,4,3),dtype=np.uint8))[1]).decode()
        renderer=context.wrap_socket(socket.create_connection(('127.0.0.1',15111),timeout=10),server_hostname='Cogrobo Quest bridge')
        renderer.sendall((json.dumps({'token':config['token'],'role':'renderer'})+'\n').encode())
        renderer.settimeout(.03)
        renderer_states=[]
        def render():
            pending=b''; seq=0
            try:
                while not render_done.is_set():
                    try: pending+=renderer.recv(65536)
                    except socket.timeout: pass
                    while b'\n' in pending:
                        line,pending=pending.split(b'\n',1); renderer_states.append(json.loads(line))
                    seq+=1
                    renderer.sendall((json.dumps({'type':'video','version':1,'sequence':seq,'width':4,'height':2,'jpeg':image})+'\n').encode())
                    time.sleep(.02)
            except OSError: pass
        render_thread=threading.Thread(target=render,daemon=True); render_thread.start()
        raw=socket.create_connection(('127.0.0.1',15111),timeout=10)
        client=context.wrap_socket(raw,server_hostname='Cogrobo Quest bridge')
        client.sendall((json.dumps({'token':config['token']})+'\n').encode())
        latest={}; done=threading.Event(); received_video=[]
        def read():
            try:
                with client.makefile('rb') as stream:
                    while not done.is_set():
                        line=stream.readline()
                        if not line: break
                        packet=json.loads(line)
                        if packet.get('type')=='video': received_video.append((time.monotonic(),packet['sequence']))
                        else: latest.clear(); latest.update(packet)
            except OSError: pass
        reader=threading.Thread(target=read,daemon=True); reader.start()
        end=time.monotonic()+10
        while not latest.get('headControlAvailable') and time.monotonic()<end: time.sleep(.05)
        assert latest.get('headControlAvailable'), 'Manual gate never became ready'
        assert 'frames' not in latest, 'Headset received geometry transforms'
        assert 'headJoints' not in latest, 'Headset received robot joint poses'
        assert any(len(s.get('frames',[]))==37 for s in renderer_states), 'PC renderer did not receive transforms'
        sequence=0
        def drive(enabled, duration, yaw=0., pitch=0.):
            global sequence
            end=time.monotonic()+duration
            while time.monotonic()<end:
                sequence+=1
                client.sendall((json.dumps({'type':'head','sequence':sequence,'stateSequence':latest.get('sequence',-1),
                                'enabled':enabled,'tracked':True,'yaw':yaw,'pitch':pitch})+'\n').encode())
                time.sleep(.05)
        drive(False,.15); drive(True,.15); drive(True,.3,.4,-.2)
        assert latest.get('headControlActive'), 'Manual command did not activate'
        assert any(m.points[0].positions[0] < .1 for m in fixture.commands), 'No bounded pan command'
        for m in fixture.commands:
            point=m.points[0]
            duration=point.time_from_start.sec+point.time_from_start.nanosec/1e9
            assert duration>=.04
            assert all(abs(t-a)/duration<=2.800001 for t,a in zip(point.positions,[.1,-.3]))
        before=len(received_video)
        fixture.mode='assisted'; drive(True,.4,.4,-.2)
        assert not latest.get('headControlActive'), 'Assisted mode accepted head motion'
        assert latest.get('mode')=='assisted' and len(received_video)>before, 'Video stopped in Assisted mode'
        before=len(received_video)
        fixture.mode='autonomous'; drive(True,.3,.4,-.2)
        assert not latest.get('headControlActive'), 'Autonomous mode accepted head motion'
        assert latest.get('mode')=='autonomous' and len(received_video)>before, 'Video stopped in Autonomous mode'
        before=len(received_video)
        fixture.automatic_enabled=True; drive(True,.3,.4,-.2)
        assert latest.get('mode')=='autonomous' and len(received_video)>before, 'Active Autonomous mode hid mode or stopped video'
        assert not latest.get('headControlActive'), 'Active autonomous run accepted head motion'
        fixture.automatic_enabled=False
        fixture.mode='manual'; drive(True,.3,.4,-.2)
        assert not latest.get('headControlActive'), 'Manual return resumed without release'
        drive(False,.15); drive(True,.3,.4,-.2)
        assert latest.get('headControlActive'), 'Explicit re-enable failed'
        # No commands: receiver wall-clock watchdog must hold measured head position.
        time.sleep(.4)
        assert not latest.get('headControlActive'), 'Input watchdog failed'
        assert all(abs(a-b)<1e-6 for a,b in zip(fixture.commands[-1].points[0].positions,[.1,-.3]))
        # Video loss must also disable head input even if ROS state remains fresh.
        render_done.set(); render_thread.join(timeout=2); renderer.close(); renderer=None
        drive(False,.1); drive(True,.2); time.sleep(.8)
        assert not latest.get('headControlAvailable'), 'Video-loss gate failed'
        for topic in ('/key_vel','/strawberry/hand_twist','/arm_controller/joint_trajectory'):
            assert not fixture.get_publishers_info_by_topic(topic), 'Unexpected base/arm publisher'
        done.set(); client.shutdown(socket.SHUT_RDWR); client.close()
        print('ROS_STREAM_GATE_PASSED: continuous video in Manual/Assisted/Autonomous, including active autonomous; Manual-only head output; mode, input watchdog and video-loss stopping; no base/arm publishers')
finally:
    render_done.set()
    if renderer: renderer.close()
    if render_thread: render_thread.join(timeout=2)
    if process:
        process.terminate()
        try: process.wait(timeout=5)
        except subprocess.TimeoutExpired: process.kill()
    executor.shutdown(timeout_sec=3)
    spinner.join(timeout=3)
    fixture.destroy_node()
    rclpy.shutdown()
