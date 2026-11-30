"""Isolated, force-free test of the real gateway and Assisted controller."""
import json
import math
import os
from pathlib import Path
import socket
import sys
import tempfile
import threading
import time

if os.environ.get('ROS_DOMAIN_ID')!='121':
    raise SystemExit('This fixture requires isolated ROS_DOMAIN_ID=121.')

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'haptic'))
sys.path.insert(0,str(Path.home()/'cogrobo_proj/strawberry_sim_ws/src/strawberry_greenhouse_sim/scripts'))
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import TransformStamped,Twist
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool,String
from tf2_msgs.msg import TFMessage
from flower_assisted_controller import AssistedController
from vr_state_bridge import VrStateBridge
from assisted_protocol import decode_command
from bridge import HapticBridge
from policy import cylinder_control_radius


class Fixture(Node):
    def __init__(self):
        super().__init__('touchx_fixture')
        self.mode='assisted';self.tip=.15;self.lateral=.08;self.target_stamp=12.
        self.aligned=False
        self.diameter=.04;self.standoff=.15
        self.prepare_request=None;self.preparation_phase='planning_positioning'
        self.preparation_complete=False;self.preparation_owns=True;self.servo_enabled=True
        self.pose_age=0.
        self.create_subscription(String,'/strawberry/haptic_prepare_request',self.on_prepare,10)
        self.clock=self.create_publisher(Clock,'/clock',10)
        self.tf=self.create_publisher(TFMessage,'/tf',100)
        self.mode_pub=self.create_publisher(String,'/strawberry/control_mode',10)
        self.motion=self.create_publisher(String,'/strawberry/flower_motion_state',10)
        self.scene=self.create_publisher(Bool,'/strawberry/flower_scene_ready',10)
        self.servo=self.create_publisher(Bool,'/strawberry/servo_ready',10)
        self.commands=[];self.assistance={};self.base=[]
        self.create_subscription(String,'/strawberry/assisted_command',lambda m:self.commands.append(json.loads(m.data)),100)
        self.create_subscription(String,'/strawberry/assisted_state',lambda m:self.assistance.update(json.loads(m.data)),10)
        self.create_subscription(Twist,'/key_vel',self.base.append,10)
        self.create_timer(.02,self.tick)

    def on_prepare(self,message):
        self.prepare_request=json.loads(message.data)

    def tick(self):
        stamp=self.get_clock().now().to_msg()
        self.clock.publish(Clock(clock=stamp))
        frames=[]
        for parent,child,position in [('gazebo_world','base_link',(0.,0.,0.)),
                                      ('gazebo_world','arm_tool_link',(self.tip-.24,self.lateral,0.)),
                                      ('arm_tool_link','flower_contact_tip',(.24,0.,0.))]:
            tf=TransformStamped();tf.header.stamp=stamp;tf.header.frame_id=parent;tf.child_frame_id=child
            tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z=position
            tf.transform.rotation.w=1.;frames.append(tf)
            if child=='arm_tool_link' and self.aligned:
                tf.transform.rotation.z=1.;tf.transform.rotation.w=0.
                tf.transform.translation.x=self.tip+.24
        self.tf.publish(TFMessage(transforms=frames))
        self.mode_pub.publish(String(data=json.dumps({'mode':self.mode,'pending':'','automaticEnabled':False})))
        preparing=bool(self.prepare_request and self.prepare_request['enabled'])
        self.motion.publish(String(data=json.dumps({'phase':self.preparation_phase if preparing else 'ready',
            'trajectoryActive':preparing and self.preparation_owns,
            'hapticPreparationSession':self.prepare_request['session'] if preparing else '',
            'hapticPrepared':preparing and self.preparation_complete,
            'poseStamp':stamp.sec+stamp.nanosec/1e9-self.pose_age,'tipPosition':[self.tip,self.lateral,0.],
            'toolRotation':[0.,0.,1.,0.] if self.aligned else [0.,0.,0.,1.],
            'baseRotation':[0.,0.,0.,1.],
            'target':{'id':7,'lastSeen':self.target_stamp,'locked':True,'position':[0.,0.,0.],
                      'normal':[1.,0.,0.],'standoff':[self.standoff,0.,0.],'diameter':self.diameter}})))
        self.scene.publish(Bool(data=True));self.servo.publish(Bool(data=self.servo_enabled))


class Device:
    def __init__(self,bridge):
        self.position=[0.,0.,0.];self.velocity=[0.,0.,0.];self.force=[0.,0.,0.];self.buttons=0;self.calibrated=True;self.send=True
        self.engaged=None
        self.sample_age_ms=0.
        self.latest={};self.done=threading.Event();self.sequence=0
        self.socket=socket.create_connection(bridge.server.getsockname());self.socket.settimeout(.003)
        self.socket.sendall((json.dumps({'type':'hello','session':'fixture','token':bridge.token})+'\n').encode())
        self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()
    def run(self):
        pending=b''
        try:
            while not self.done.is_set():
                if self.send:
                    self.sequence+=1
                    packet={'type':'touchx_sample','version':1,'session':'fixture','seq':self.sequence,
                            'position_m':self.position,'velocity_m_s':self.velocity,
                            'buttons':self.buttons,'calibrated':self.calibrated,'clutch_armed':True,'commanded_force_N':self.force}
                    packet['sample_age_ms']=self.sample_age_ms
                    if self.engaged is not None:packet['engaged']=self.engaged
                    self.socket.sendall((json.dumps(packet)+'\n').encode())
                try:
                    data=self.socket.recv(8192)
                    if not data:break
                    pending+=data
                except socket.timeout:pass
                while b'\n' in pending:
                    line,pending=pending.split(b'\n',1);self.latest=json.loads(line)
                time.sleep(.007)
        except OSError:pass
    def close(self):
        self.done.set();self.socket.close();self.thread.join(1)


rclpy.init(args=['--ros-args','-p','line_tolerance:=0.019'])
fixture=Fixture();controller=AssistedController()
controller.set_parameters([Parameter('use_sim_time',value=True)])
gateway=VrStateBridge(('127.0.0.1',15075),20,control_port=0)
gateway.create_timer(.02,gateway.poll_commands)
executor=SingleThreadedExecutor()
nodes=[fixture,controller,gateway]
device=None;adapter=None
def spin(seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:executor.spin_once(timeout_sec=.01)
def wait(predicate,seconds=5):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        spin(.03)
        if predicate():return True
    return False

try:
    with tempfile.TemporaryDirectory(prefix='touchx-ros-check-') as runtime:
        adapter=HapticBridge(0,.5,.03,False,gateway.control_port,runtime)
        nodes.append(adapter)
        for node in nodes:executor.add_node(node)
        device=Device(adapter)
        assert wait(lambda:device.latest.get('ready'),10),device.latest
        assert adapter.limits['line_tolerance']==.019,'Adapter did not read the actual controller parameters'
        device.buttons=1
        assert wait(lambda:device.latest.get('enabled')), (device.latest,fixture.assistance)
        assert device.latest['geometry']['line_tolerance']==.038
        assert device.latest['geometry']['contact_margin']==.004
        assert device.latest['guide_to_normal'] is False
        assert adapter.guidance.phase=='positioning'
        assert adapter.observed['alignNormal'] is False
        assert any(c['enabled'] and c['kind']=='twist' and c['values'][1]<-.001 for c in fixture.commands)
        fixture.lateral=.003
        assert wait(lambda:adapter.guidance.phase=='free'),'No handover after marker arrival and alignment'
        assert abs(adapter.submitted['planeTarget'][1]-.003)<1e-6,'Handover jumped back to the old cursor'
        spin(.2)
        accepted=0
        for index in range(20):
            device.position=[.002*index,.01,-.02-.001*index]
            spin(.03)
            accepted+=bool(device.latest.get('enabled'))
        assert accepted>=18,('Fast moving targets lost ownership acknowledgements',accepted)
        assert adapter.guidance.phase=='free','Free haptic movement unexpectedly re-enabled acquisition'
        assert device.latest['geometry'].get('hard_cylinder') is True,'Device did not receive cylinder wall geometry'
        assert abs(device.latest['geometry']['line_tolerance']-cylinder_control_radius(.019)/.5)<1e-10,'Device wall did not match the buffered robot cylinder'
        assert adapter.observed.get('cylinderConstraint') is True,'Gateway dropped the cylinder constraint'
        for _,sent in adapter.command_history:
            delta=sent['planeTarget']
            assert math.hypot(delta[1],delta[2])<=.019000001,'Touch X goal escaped the parameter-derived cylinder'
        device.position=[.03,.02,-.04]
        assert wait(lambda: any(c['enabled'] and c['kind']=='twist' and c['values'][0]<-.001 for c in fixture.commands)),fixture.commands[-2:]
        for command in fixture.commands:
            if command['enabled']:
                parsed=decode_command(json.dumps(command),command['generatedAt'])
                assert math.hypot(*parsed['values'][:3])<=.06000001,'Bypassed existing Assisted speed bound'
        fixture.mode='manual'
        assert wait(lambda:not device.latest.get('ready'))
        fixture.mode='autonomous';spin(.3)
        assert not device.latest.get('enabled'),'Autonomous mode enabled haptic forces'
        fixture.mode='assisted';spin(.4)
        assert not device.latest.get('enabled'),'Returned to Assisted without releasing clutch'
        device.buttons=0;spin(.2);device.buttons=1
        assert wait(lambda:device.latest.get('enabled'))
        fixture.target_stamp=13.;spin(.4)
        assert not device.latest.get('enabled'),'A changed target resumed a held clutch'
        device.buttons=0;spin(.2);device.buttons=1
        assert wait(lambda:device.latest.get('enabled'))
        device.calibrated=False;spin(.3)
        assert not device.latest.get('enabled'),'Calibration loss left feedback enabled'
        device.calibrated=True;spin(.2)
        assert not device.latest.get('enabled'),'Calibration recovery auto-resumed a held clutch'
        device.buttons=0;spin(.2);device.buttons=1
        assert wait(lambda:device.latest.get('enabled'))
        device.send=False;spin(.4)
        assert not device.latest.get('ready'),'Device timeout left feedback ready'
        assert not fixture.assistance.get('active'),'Device timeout left robot input active'
        device.send=True;device.buttons=0;device.position=[0.,0.,0.];fixture.tip=.002;spin(.5)
        device.buttons=1;spin(.25);device.position=[0.,0.,-.10];spin(.4)
        recent=fixture.commands[-4:]
        assert all(not c['enabled'] or c['kind']!='twist' or c['values'][0]>=-1e-8 for c in recent),'Existing contact plane was bypassed'
        assert not any(abs(m.linear.x)+abs(m.angular.z)>1e-12 for m in fixture.base),'Haptics drove the base'
        published=adapter.get_publisher_names_and_types_by_node(adapter.get_name(),adapter.get_namespace())
        assert not any(topic in ('/key_vel','/arm_controller/joint_trajectory','/head_controller/joint_trajectory') for topic,_ in published)
        # Exercise production orientation acquisition through the real gateway.
        # No arm model is supplied here: this fixture only checks the protocol
        # and measured-pose handover, not the existing posture solver itself.
        device.buttons=0;spin(.2)
        fixture.lateral=.08;spin(.2)
        adapter.align=True;adapter.guidance.reset();device.buttons=1
        assert wait(lambda:adapter.observed and adapter.observed.get('postureOnly') is True)
        assert adapter.observed['alignNormal'] is False,'Positioning prematurely requested normal alignment'
        assert wait(lambda:fixture.commands[-1]['kind']=='joint'),'Positioning did not use the existing posture solver'
        fixture.lateral=.003
        assert wait(lambda:adapter.observed and adapter.observed.get('alignNormal') is True)
        assert adapter.observed.get('postureOnly') is False
        assert adapter.observed['mouseActive'] is False,'Alignment did not engage the original tip-hold behavior'
        spin(.3)
        assert adapter.guidance.phase=='aligning','Unaligned pose released translation'
        held=adapter.submitted['planeTarget'][:]
        device.position=[.02,.01,0.];spin(.2)
        assert adapter.submitted['planeTarget']==held,'Stylus translation moved acquisition goal'
        fixture.aligned=True
        assert wait(lambda:adapter.guidance.phase=='free'),'Measured normal orientation did not release translation'
        device.position=[.03,.02,0.];spin(.3)
        assert adapter.observed['alignNormal'] is True,'Free translation disabled normal alignment'
        assert adapter.observed['mouseActive'] is True
        assert adapter.submitted['planeTarget']!=held,'Free translation did not follow stylus'
        device.engaged=True;device.buttons=0;spin(.3)
        assert device.latest.get('enabled'),'Physical button release cancelled toggle activation'
        device.engaged=False;device.buttons=1
        assert wait(lambda:not device.latest.get('enabled')),'Second press did not deactivate input'
        assert wait(lambda:not fixture.assistance.get('active')),'Toggle-off left robot control active'
        device.close();adapter.close();executor.remove_node(adapter);nodes.remove(adapter);adapter.destroy_node()
        adapter=HapticBridge(0,.5,.03,True,gateway.control_port,runtime,planned=True)
        nodes.append(adapter);executor.add_node(adapter);device=Device(adapter);device.engaged=False
        assert adapter.buffer is None and adapter.listener is None,'Production adapter duplicated the robot TF stream'
        assert wait(lambda:device.latest.get('ready'),10)
        # Exercise planner ownership with a simulated planner endpoint. TF,
        # gateway, adapter and Assisted controller are real isolated ROS nodes.
        fixture.tip=.15;fixture.lateral=.08;fixture.aligned=False
        device.position=[0.,0.,0.];device.buttons=0
        adapter.planned=True;adapter.guidance.reset();spin(.3)
        device.engaged=True
        assert wait(lambda:fixture.prepare_request and fixture.prepare_request['enabled'])
        activation=fixture.prepare_request['session']
        fixture.servo_enabled=False;spin(.3)
        assert adapter.prepare_session==activation,'Servo pause cancelled planner ownership'
        assert not device.latest.get('enabled'),'Preparation enabled haptic forces'
        assert device.latest.get('preparing') is True,'Force-free preparation lease was not identified'
        assert adapter.submitted is None,'Preparation bypassed exclusive trajectory ownership'
        device.position=[.2,.1,0.];spin(.3)
        assert adapter.prepare_session==activation,'Ignored stylus motion cancelled preparation'
        fixture.preparation_phase='prepared';fixture.preparation_complete=True
        fixture.preparation_owns=False;fixture.lateral=.003
        spin(.3)
        assert adapter.guidance.phase!='free','Unaligned tool bypassed normal acquisition'
        fixture.aligned=True;spin(.3)
        assert adapter.guidance.phase!='free','Paused Servo permitted handover'
        fixture.servo_enabled=True
        assert wait(lambda:adapter.guidance.phase=='free'),'Prepared measured pose did not hand over to stylus'
        assert wait(lambda:device.latest.get('enabled')),'Free stage failed to reacquire existing gateway'
        assert device.latest.get('preparing') is False,'Free control retained the preparation lease'
        assert abs(adapter.submitted['planeTarget'][1]-.003)<1e-6,'Planner handover jumped to pre-preparation anchor'
        fixture.pose_age=1.
        assert wait(lambda:not device.latest.get('ready')),'Stale authoritative pose left control ready'
        assert wait(lambda:fixture.prepare_request and not fixture.prepare_request['enabled']),'Stale pose failed to cancel preparation'
        fixture.pose_age=0.;spin(.3)
        assert not device.latest.get('enabled'),'Fresh data automatically resumed an active toggle after a fault'
        device.engaged=False;spin(.2);device.engaged=True
        assert wait(lambda:adapter.guidance.phase=='free')
        assert wait(lambda:device.latest.get('enabled'))
        activation=adapter.prepare_session
        device.engaged=False
        assert wait(lambda:fixture.prepare_request and not fixture.prepare_request['enabled'])
        assert fixture.prepare_request['session']==activation,'Toggle-off cancelled the wrong preparation'
        assert wait(lambda:adapter.prepare_session is None and not device.latest.get('enabled'))
        device.sample_age_ms=250.
        assert wait(lambda:adapter.sample is None and adapter.connection is None),'Fresh TCP traffic accepted stale hardware samples'
        device.close();adapter.close();executor.remove_node(adapter);nodes.remove(adapter);adapter.destroy_node()
        saved=[.02,-.01,.03]
        adapter=HapticBridge(0,1.5,.03,True,gateway.control_port,runtime,planned=True,
                            handover_config={'version':1,'position_m':saved})
        nodes.append(adapter);executor.add_node(adapter);device=Device(adapter);device.engaged=False
        fixture.tip=.15;fixture.lateral=.003;fixture.aligned=True
        fixture.preparation_phase='prepared';fixture.preparation_complete=True
        fixture.preparation_owns=False;fixture.servo_enabled=True
        assert wait(lambda:device.latest.get('ready'),10)
        device.engaged=True
        assert wait(lambda:device.latest.get('centering_target_m')==saved),'Fixed handover was not requested'
        assert wait(lambda:device.latest.get('enabled')),'Valid centering did not grant bounded native force'
        assert not device.latest.get('preparing'),'Centering was confused with force-free robot planning'
        spin(.4)
        assert not adapter.handover.complete,'An arbitrary initial device position completed handover'
        assert adapter.submitted is None,'Stylus centering commanded robot motion'
        assert not fixture.assistance.get('active'),'Robot input remained active during centering'
        device.position=saved[:]
        assert wait(lambda:adapter.handover.complete),'Saved device position did not settle'
        assert wait(lambda:device.latest.get('enabled') and device.latest.get('centering_target_m') is None)
        assert abs(adapter.submitted['planeTarget'][1]-.003)<1e-6,'Fixed handover jumped the tool reference'
        device.engaged=False
        assert wait(lambda:not device.latest.get('enabled'))
        assert not adapter.handover.complete,'Toggle-off did not reset fixed handover'
        adapter.wall_slide.enabled=True;device.position=saved[:];spin(.2);device.engaged=True
        assert wait(lambda:adapter.handover.complete)
        assert wait(lambda:device.latest.get('enabled'))
        device.position=[saved[0]+.05,saved[1],saved[2]]
        assert wait(lambda:device.latest.get('wall_sliding')),'Cylinder contact did not enable wall sliding'
        assert adapter.submitted['advance']>0,'Wall sliding did not request inward approach'
        assert abs(adapter.submitted['planeTarget'][1])<1e-6,'Wall sliding did not guide toward flower axis'
        assert adapter.submitted['cylinderConstraint'],'Wall sliding disabled the cylinder'
        assert adapter.submitted['alignNormal'],'Wall sliding disabled normal alignment'
        device.position[2]+=.003
        assert wait(lambda:not adapter.wall_slide.active),'Pull-back did not cancel wall sliding'
        assert abs(adapter.submitted['planeTarget'][1]-.003)<1e-6,'Wall-slide exit jumped the tool reference'
        device.position[0]+=.04;device.position[2]-=.02
        assert wait(lambda:device.latest.get('wall_sliding'))
        device.position[0]-=.04
        assert wait(lambda:not adapter.wall_slide.active)
        assert adapter.submitted['advance']>0,'Wall release discarded the existing forward stroke'
        assert adapter.submitted['planeTarget'][0]<fixture.tip-.02,'Wall release consumed forward device travel'
        assert abs(adapter.submitted['planeTarget'][1]-.003)<1e-6,'Wall release introduced a sideways jump'
        activation=adapter.prepare_session
        device.position=[saved[0],saved[1],saved[2]-.08];spin(.6)
        assert adapter.handover.complete and device.engaged,'A quick stroke interrupted the existing activation'
        assert device.latest.get('centering_target_m') is None,'Free movement unexpectedly restarted stylus centering'
        assert adapter.prepare_session==activation,'Free movement restarted robot planning'
        device.engaged=False
        assert wait(lambda:not device.latest.get('enabled'))
        device.close();adapter.close();executor.remove_node(adapter);nodes.remove(adapter);adapter.destroy_node()
        adapter=HapticBridge(0,.5,3.0,True,gateway.control_port,runtime,planned=True,hemisphere=True,wall_slide=True,speed_follow=True,axis_signs=(1.,1.,1.))
        nodes.append(adapter);executor.add_node(adapter);device=Device(adapter);device.engaged=False
        fixture.tip=.15;fixture.lateral=0.;fixture.aligned=True;fixture.standoff=.15
        fixture.preparation_phase='positioning';fixture.preparation_complete=False;fixture.preparation_owns=True
        assert wait(lambda:device.latest.get('ready'),10)
        assert wait(lambda:(gateway.flower_state().get('workspace') or {}).get('visible')),'Hemisphere did not appear before activation'
        device.engaged=True
        assert wait(lambda:fixture.prepare_request and fixture.prepare_request.get('hemisphereConstraint') is True)
        assert not device.latest.get('enabled'),'Outside preparation enabled physical feedback'
        assert not adapter.workspace_entered,'Preview incorrectly granted measured entry'
        fixture.preparation_phase='prepared';fixture.preparation_complete=True;fixture.preparation_owns=False
        spin(.4)
        assert adapter.guidance.phase!='free','Claimed success released control while measured tip was outside'
        assert not adapter.workspace_entered,'Claimed success granted an unreached entry'
        from workspace import entry_point,entry_ready
        target=adapter.motion['target'];point=entry_point(target,.002)
        fixture.tip=fixture.standoff=point[0]
        assert wait(lambda:adapter.guidance.phase=='free' and device.latest.get('enabled'))
        assert adapter.workspace_entered
        assert wait(lambda:(gateway.flower_state().get('workspace') or {}).get('visible'))
        assert gateway.flower_state()['workspace']['radius']==fixture.diameter
        assert abs(device.latest['geometry']['hemisphere_radius']*.5-(fixture.diameter-.0015))<1e-8
        assert not device.latest['geometry'].get('hard_cylinder')
        device.force=[1.75,0.,0.];spin(.4)
        assert device.latest.get('enabled') and adapter.connection is not None,'Valid continuous-rated wall feedback disconnected the activation'
        assert adapter.sample['commanded_force_N']==device.force
        device.force=[0.,0.,0.]
        device.velocity=[.02,0.,0.];device.position=[.005,0.,0.]
        assert wait(lambda:adapter.observed and adapter.observed.get('feedForwardVelocity',[0.,0.,0.])[1]>.0075),'Gateway dropped or reversed operator velocity'
        assert wait(lambda:fixture.assistance.get('speedFollowing') is True),'Controller ignored operator velocity'
        assert fixture.assistance['maximumSpeed']==3.0 and fixture.assistance['responseScale']==20.
        assert abs(adapter.submitted['planeTarget'][1]-.0025)<1e-8,'Production mapping lost 2:1 haptic-to-robot scaling'
        device.velocity=[0.,0.,0.]
        assert wait(lambda:math.hypot(*adapter.submitted['feedForwardVelocity'])<.001),'Stopped stylus retained feed-forward velocity'
        device.position=[.06,.04,.08];spin(.4)
        assert adapter.submitted['hemisphereConstraint'] and not adapter.submitted['cylinderConstraint']
        assert entry_ready(adapter.motion['target'],adapter.submitted['planeTarget'],.002),'Goal escaped the hemisphere'
        fixture.mode='manual'
        assert wait(lambda:not device.latest.get('ready'))
        assert wait(lambda:gateway.flower_state().get('workspace') is None),'Invalid mode retained the visible constraint'
        fixture.mode='assisted';device.engaged=False;device.position=[0.,0.,0.];spin(.3)
        fixture.diameter=0.;fixture.target_stamp+=1.
        assert wait(lambda:'diameter' in device.latest.get('reason',''))
        assert not device.latest.get('ready'),'Missing size enabled an arbitrary workspace'
        print('HAPTIC_ROS_CHECK_PASSED: gateway/controller, limits/interlocks, fixed handover without repeated returns, hemisphere measured entry, diameter sizing, constraint visibility, boundary projection, mode/size loss, wall sliding, no base/head commands')
finally:
    if device:device.close()
    if adapter:adapter.close()
    executor.shutdown()
    for node in reversed(nodes):node.destroy_node()
    gateway.commands.close();gateway.socket.close()
    if rclpy.ok():rclpy.shutdown()
