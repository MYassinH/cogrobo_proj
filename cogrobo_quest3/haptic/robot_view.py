"""Device XYZ basis matching the rendered robot camera, without another TF stream."""
import math
import xml.etree.ElementTree as ET
import numpy as np
from flower_geometry import rotate
from flower_posture import joint_origin,rotation


def unit(value):
    value=np.asarray(value,dtype=float)
    if value.shape!=(3,) or not np.all(np.isfinite(value)) or np.linalg.norm(value)<1e-9:
        raise ValueError('Invalid robot-view direction')
    return value/np.linalg.norm(value)


class RobotView:
    def __init__(self,urdf,mount,root_frame='base_footprint'):
        root=ET.fromstring(urdf);parents={j.find('child').get('link'):j for j in root.findall('joint')}
        self.root_frame=root_frame;self.link=mount['link']
        self.forward=unit(mount['forward']);self.up=unit(mount['up'])
        if abs(float(self.forward@self.up))>.001:raise ValueError('Robot camera axes are not orthogonal')
        chain=[];link=self.link;seen=set()
        while link!=root_frame:
            if link in seen or link not in parents:raise ValueError('Robot camera is not attached to '+root_frame)
            seen.add(link);joint=parents[link];kind=joint.get('type')
            axis=joint.find('axis');axis=np.fromstring(axis.get('xyz','1 0 0'),sep=' ') if axis is not None else np.array([1.,0.,0.])
            if kind not in ('fixed','prismatic','revolute','continuous'):raise ValueError('Unsupported camera joint')
            chain.append((joint.get('name'),kind,joint_origin(joint.find('origin'))[:3,:3],axis))
            link=joint.find('parent').get('link')
        self.chain=tuple(reversed(chain))
        self.joint_names=tuple(name for name,kind,_,_ in self.chain if kind in ('revolute','continuous'))

    def axes(self,positions,world_from_base):
        matrix=np.eye(3)
        for name,kind,origin,axis in self.chain:
            matrix=matrix@origin
            if kind in ('revolute','continuous'):
                angle=float(positions[name])
                if not math.isfinite(angle):raise ValueError('Invalid robot camera joint state')
                matrix=matrix@rotation(axis,angle)
        forward=unit(rotate(world_from_base,matrix@self.forward))
        up=unit(rotate(world_from_base,matrix@self.up))
        right=unit(np.cross(forward,up));up=unit(np.cross(right,forward));back=-forward
        # SDK +X is right, +Y is up, and +Z is toward the operator.
        return tuple(tuple(float(v) for v in axis) for axis in (right,up,back))
