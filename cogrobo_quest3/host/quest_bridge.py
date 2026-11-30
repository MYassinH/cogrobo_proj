#!/usr/bin/env python3
"""Independent TLS Quest bridge; only optional head-joint output, never base/arm."""
import argparse
import base64
from collections import OrderedDict
import hashlib
import hmac
import json
import os
from pathlib import Path
import secrets
import signal
import socket
import ssl
import subprocess
import threading
import time
import xml.etree.ElementTree as ET

from head_policy import HeadPolicy


def identity(folder, host, port):
    folder.mkdir(parents=True, exist_ok=True, mode=0o700)
    key, cert = folder/'server.key', folder/'server.crt'
    if not key.exists() or not cert.exists():
        subprocess.run(['openssl','req','-x509','-newkey','ec','-pkeyopt','ec_paramgen_curve:P-256',
                        '-nodes','-keyout',str(key),'-out',str(cert),'-days','3650',
                        '-subj','/CN=Cogrobo Quest bridge'], check=True, stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL)
        key.chmod(0o600)
    token_file = folder/'pairing-token'
    if not token_file.exists():
        token_file.write_text(secrets.token_hex(32))
        token_file.chmod(0o600)
    token = token_file.read_text().strip()
    der = ssl.PEM_cert_to_DER_cert(cert.read_text())
    config = {'host':host, 'port':port, 'certificateSha256':hashlib.sha256(der).hexdigest(), 'token':token}
    pairing = folder/'quest-connection.json'
    pairing.write_text(json.dumps(config, indent=2))
    pairing.chmod(0o600)
    return key, cert, token


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bind', default='127.0.0.1')
    parser.add_argument('--advertise', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=15110)
    parser.add_argument('--allow-head-control', action='store_true')
    parser.add_argument('--identity', type=Path, default=Path.home()/'.config/cogrobo-quest3')
    parser.add_argument('--source', type=Path, default=Path.home()/'cogrobo_proj/strawberry_sim_ws')
    args = parser.parse_args()
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from tf2_ros import Buffer, TransformListener
    from rclpy.time import Time
    from rclpy.parameter import Parameter
    from rclpy.clock import Clock, ClockType
    from rclpy.signals import SignalHandlerOptions

    key, cert, token = identity(args.identity, args.advertise, args.port)
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.minimum_version = ssl.TLSVersion.TLSv1_2
    context.load_cert_chain(cert, key)
    listener = socket.create_server((args.bind,args.port), backlog=1)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    def stop_signal(signum, frame): raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop_signal)

    class Bridge(Node):
        def __init__(self):
            super().__init__('quest3_head_bridge', parameter_overrides=[Parameter('use_sim_time', value=True)])
            self.lock = threading.RLock()
            self.policy = HeadPolicy()
            self.frame_names = json.loads((args.source/'src/strawberry_greenhouse_sim/config/vr_visual_frames.json').read_text())
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.snapshot = None
            self.sequence = 0
            self.recent = OrderedDict()
            self.stopping = threading.Event()
            self.active = None
            self.pending = None
            self.video = None
            self.video_at = -100.0
            self.video_sequence = 0
            self.preview_at = -100.0
            self.roles = {}
            self.slots = threading.BoundedSemaphore(4)
            self.was_active = False
            self.last_input_flags = None
            self.last_input_values = None
            self.last_tick = time.monotonic()
            self.last_health_log = 0.
            self.display_mode = ''
            self.publisher = self.create_publisher(JointTrajectory, '/head_controller/joint_trajectory', 10) if args.allow_head_control else None
            self.create_subscription(JointState, '/joint_states', self.joints, 10)
            self.create_subscription(String, '/strawberry/control_mode', self.mode, 10)
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String, '/robot_description', self.description, qos)
            self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

        def joints(self, msg):
            try:
                values = dict(zip(msg.name, msg.position))
                actual = [values['head_1_joint'], values['head_2_joint']]
                if not all(__import__('math').isfinite(v) for v in actual): return
                with self.lock:
                    self.policy.actual = actual
                    self.policy.joints_at = time.monotonic()
            except KeyError: pass

        def mode(self, msg):
            try:
                value = json.loads(msg.data)
                display_mode = value.get('mode', '')
                mode = value.get('mode', '') if not value.get('pending') and not value.get('automaticEnabled') else ''
                with self.lock:
                    self.display_mode = display_mode if display_mode in ('manual','assisted','autonomous') else ''
                    if mode != self.policy.mode: self.policy.reset()
                    self.policy.mode = mode
                    self.policy.mode_at = time.monotonic()
            except (ValueError, AttributeError): pass

        def description(self, msg):
            try:
                root = ET.fromstring(msg.data)
                bounds = []
                velocities = []
                for name in ('head_1_joint', 'head_2_joint'):
                    joint = root.find(f"joint[@name='{name}']")
                    limit = joint.find('limit')
                    soft = joint.find('safety_controller')
                    lo, hi = float(limit.get('lower'))+.03, float(limit.get('upper'))-.03
                    if soft is not None:
                        lo, hi = max(lo,float(soft.get('soft_lower_limit'))), min(hi,float(soft.get('soft_upper_limit')))
                    bounds.append((lo,hi))
                    velocities.append(float(limit.get('velocity'))*.95)
                with self.lock:
                    self.policy.lower = [max(x,y[0]) for x,y in zip(self.policy.lower,bounds)]
                    self.policy.upper = [min(x,y[1]) for x,y in zip(self.policy.upper,bounds)]
                    self.policy.velocity = [min(x,y) for x,y in zip(self.policy.velocity,velocities)]
                    self.policy.limits_ready = (all(a<b for a,b in zip(self.policy.lower,self.policy.upper))
                                                and all(__import__('math').isfinite(v) and v>0 for v in self.policy.velocity))
            except (ET.ParseError, AttributeError, TypeError, ValueError): pass

        def tick(self):
            now = time.monotonic()
            dt, self.last_tick = now-self.last_tick, now
            frames = []
            stale_frames = []
            fresh = True
            ros_now = self.get_clock().now().nanoseconds/1e9
            for name in self.frame_names:
                try:
                    tf = self.buffer.lookup_transform('gazebo_world', name, Time())
                    age = ros_now-(tf.header.stamp.sec+tf.header.stamp.nanosec/1e9)
                    if not -.1 <= age <= .5:
                        fresh = False
                        stale_frames.append(name+':age='+str(round(age,3)))
                    t, q = tf.transform.translation, tf.transform.rotation
                    frames.append({'name':name,'position':[t.x,t.y,t.z],'rotation':[q.x,q.y,q.z,q.w]})
                except Exception as error:
                    fresh = False
                    stale_frames.append(name+':'+type(error).__name__)
            with self.lock:
                fresh = fresh and now-self.policy.joints_at < .5
                video_fresh = self.video is not None and now-self.video_at < .75
                control_fresh = fresh and video_fresh
                self.policy.update(now, control_fresh)
                if self.pending is not None:
                    packet, self.pending = self.pending, None
                    self.policy.receive(packet, now, control_fresh, self.recent)
                active = self.policy.armed and args.allow_head_control
                if active != self.was_active:
                    print('Quest head control active:',active,'mode:',self.policy.mode,'reason:',self.policy.reason,
                          'health:',{'modeAge':round(now-self.policy.mode_at,3),'jointAge':round(now-self.policy.joints_at,3),
                          'inputAge':round(now-self.policy.last_input,3),'videoAge':round(now-self.video_at,3),'staleFrames':stale_frames[:3]},flush=True)
                if now-self.last_health_log>=(.1 if active else 5):
                    self.last_health_log=now
                    print('QUEST_HEALTH:',json.dumps({'time':round(now,2),'fresh':fresh,'mode':self.display_mode,'active':active,
                          'inputAge':round(now-self.policy.last_input,3),'videoAge':round(now-self.video_at,3),
                          'staleFrames':stale_frames[:3],'actual':self.policy.actual,'target':self.policy.target,
                          'input':self.last_input_values}),flush=True)
                if active:
                    target,duration = self.policy.trajectory()
                    self.publish_head(target,duration)
                elif self.was_active and now-self.policy.joints_at < .5:
                    self.publish_head(self.policy.actual)
                self.was_active = active
                self.sequence += 1
                self.recent[self.sequence] = now
                while len(self.recent)>12: self.recent.popitem(last=False)
                self.snapshot = {'version':1,'sequence':self.sequence,'demo':False,'frames':frames,
                                 'fresh':fresh,'mode':self.display_mode,
                                 'videoFresh':video_fresh,
                                 'headControlAvailable':args.allow_head_control and self.policy.ready(now,control_fresh),
                                 'headControlActive':active,'reason':self.policy.reason,
                                 'headJoints':self.policy.actual}

        def publish_head(self, target, duration=.04):
            if self.publisher is None: return
            msg = JointTrajectory()
            msg.joint_names = ['head_1_joint','head_2_joint']
            point = JointTrajectoryPoint()
            point.positions = list(target)
            nanoseconds = int(__import__('math').ceil(duration*1e9))
            point.time_from_start.sec,point.time_from_start.nanosec = divmod(nanoseconds,1000000000)
            msg.points = [point]
            self.publisher.publish(msg)

        def serve(self):
            with listener:
                listener.settimeout(.5)
                print(f'Quest TLS bridge listening on {args.bind}:{args.port}; head output {"ENABLED, MANUAL ONLY" if args.allow_head_control else "OFF (read-only)"}', flush=True)
                print('Pairing file:', args.identity/'quest-connection.json', flush=True)
                while not self.stopping.is_set():
                    try: raw, _ = listener.accept()
                    except socket.timeout: continue
                    if not self.slots.acquire(blocking=False): raw.close(); continue
                    threading.Thread(target=self.client_session,args=(raw,),daemon=True).start()

        def client_session(self, raw):
            role = None
            owner = object()
            try:
                raw.settimeout(3)
                with context.wrap_socket(raw,server_side=True) as client:
                    client.settimeout(.03)
                    data, last_sent, last_video = b'', 0, -1
                    accepted_at = time.monotonic()
                    while not self.stopping.is_set():
                        if role is None and time.monotonic()-accepted_at>3: break
                        try:
                            chunk=client.recv(65536)
                            if not chunk: break
                            data+=chunk
                        except socket.timeout: pass
                        if len(data)>(2097152 if role=='renderer' else 8192): break
                        while b'\n' in data:
                            line,data=data.split(b'\n',1)
                            packet=json.loads(line)
                            if not isinstance(packet,dict): raise ValueError('Object required')
                            if role is None:
                                requested=packet.get('role','headset')
                                if requested not in ('headset','renderer') or not hmac.compare_digest(str(packet.get('token','')),token):
                                    raise ValueError('Pairing rejected')
                                with self.lock:
                                    if requested in self.roles: raise ValueError('Role already connected')
                                    role=requested; self.roles[role]=owner
                                    if role=='headset': self.policy.reset()
                                print('Quest stream connected:',role,flush=True)
                            elif role=='headset' and packet.get('type')=='head':
                                with self.lock:
                                    self.pending=packet
                                    self.last_input_values=[packet.get('yaw'),packet.get('pitch')]
                                    flags=(packet.get('enabled'),packet.get('tracked'))
                                    if flags!=self.last_input_flags:
                                        print('Quest input enabled/tracked:',flags,flush=True)
                                        self.last_input_flags=flags
                            elif role=='renderer' and packet.get('type')=='video':
                                width,height,jpeg=packet.get('width'),packet.get('height'),packet.get('jpeg')
                                if type(width) is not int or type(height) is not int or not 4<=width<=2048 or width%2 or not 1<=height<=1024:
                                    raise ValueError('Invalid image dimensions')
                                if not isinstance(jpeg,str) or len(jpeg)>1800000: raise ValueError('Invalid video')
                                image=base64.b64decode(jpeg,validate=True)
                                if not image.startswith(b'\xff\xd8') or not image.endswith(b'\xff\xd9'): raise ValueError('JPEG required')
                                if time.monotonic()-self.preview_at>=5:
                                    preview=Path(__file__).resolve().parents[1]/'logs/latest-pc-video.jpg'
                                    preview.parent.mkdir(exist_ok=True)
                                    preview.write_bytes(image)
                                    self.preview_at=time.monotonic()
                                with self.lock:
                                    self.video_sequence+=1
                                    packet={'type':'video','version':1,'sequence':self.video_sequence,'width':width,'height':height,'jpeg':jpeg}
                                    self.video=(json.dumps(packet,separators=(',',':'))+'\n').encode()
                                    self.video_at=time.monotonic()
                        with self.lock:
                            state=self.snapshot
                            video=self.video
                            video_id=self.video_sequence
                        if role and state and state['sequence']!=last_sent:
                            # Geometry/TF data goes only to the computer renderer.
                            headset_fields={'version','sequence','fresh','mode','videoFresh','headControlAvailable','headControlActive','reason'}
                            outgoing=state if role=='renderer' else {k:v for k,v in state.items() if k in headset_fields}
                            client.settimeout(.5)
                            client.sendall((json.dumps(outgoing,separators=(',',':'))+'\n').encode())
                            client.settimeout(.03)
                            last_sent=state['sequence']
                        if role=='headset' and video and video_id!=last_video:
                            client.settimeout(.5)
                            client.sendall(video); last_video=video_id
                            client.settimeout(.03)
            except (OSError,ValueError,ssl.SSLError) as error:
                print('Quest connection ended:',role,type(error).__name__,flush=True)
            finally:
                raw.close()
                with self.lock:
                    if role and self.roles.get(role) is owner:
                        del self.roles[role]
                        if role=='headset': self.pending=None; self.policy.reset()
                        else: self.video=None; self.video_at=-100.
                self.slots.release()

    node = Bridge()
    worker = threading.Thread(target=node.serve, daemon=True)
    worker.start()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.stopping.set()
        with node.lock:
            if node.was_active and time.monotonic()-node.policy.joints_at < .5:
                node.publish_head(node.policy.actual)
                time.sleep(.05)
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
