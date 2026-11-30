"""Explicit simulator-ground-truth targets for planner-only checks.

These are not camera detections. The measured blossom mesh coordinates are
transformed by a fresh GetEntityState response for their actual Gazebo plant.
"""
import csv
from pathlib import Path
import xml.etree.ElementTree as ET
from scipy.spatial.transform import Rotation
from strawberry_vision_msgs.msg import FlowerDetection,FlowerDetectionArray
from flower_geometry import Transform,compose,inverse,rotate
from flower_transform import from_pose

WS=Path.home()/'cogrobo_proj/strawberry_sim_ws'
TRUTH=WS/'src/strawberry_flower_vision/data/flower_ground_truth_mesh.csv'
WORLD=WS/'src/strawberry_greenhouse_sim/worlds/strawberry_greenhouse.world'


def target_spec(name):
    rows=list(csv.DictReader(TRUTH.open()))
    for index,row in enumerate(rows):
        if row['name']!=name:continue
        _,side,plant,blossom=name.split('_');model=f'strawberry_{side}_{plant}'
        for include in ET.parse(WORLD).findall('.//include'):
            if include.findtext('name')==model:
                values=[float(v) for v in include.findtext('pose').split()]
                initial=Transform(tuple(values[:3]),tuple(Rotation.from_euler('xyz',values[3:]).as_quat()))
                contact=Transform(tuple(float(row[k]) for k in ('x','y','z')),tuple(float(row[k]) for k in ('qx','qy','qz','qw')))
                return {'id':100000+index,'name':name,'model':model,'initial':initial,
                        'local_contact':compose(inverse(initial),contact),'diameter':float(row['diameter'])}
    raise ValueError('Unknown actual simulator flower: '+name)


def from_entity_state(spec,response):
    if not response.success:raise ValueError('Simulator plant state was not available')
    stamp=response.header.stamp.sec+response.header.stamp.nanosec/1e9
    if stamp<=0.:raise ValueError('Simulator entity state has no measurement timestamp')
    current=from_pose(response.state.pose);contact=compose(current,spec['local_contact'])
    normal=rotate(contact.rotation,(0.,0.,1.))
    flower=FlowerDetection();flower.header.frame_id='gazebo_world';flower.header.stamp=response.header.stamp
    flower.id=spec['id'];flower.stage='open';flower.hits=10
    # Exact known simulation geometry, explicitly identified on the test array.
    flower.confidence=1.;flower.pose_quality=1.;flower.last_seen=stamp
    flower.standoff_distance=.15;flower.diameter=spec['diameter'];flower.reachable=-1
    flower.contact_pose.position.x,flower.contact_pose.position.y,flower.contact_pose.position.z=contact.translation
    flower.contact_pose.orientation.x,flower.contact_pose.orientation.y,flower.contact_pose.orientation.z,flower.contact_pose.orientation.w=contact.rotation
    flower.standoff_pose.position.x,flower.standoff_pose.position.y,flower.standoff_pose.position.z=tuple(p+.15*n for p,n in zip(contact.translation,normal))
    flower.standoff_pose.orientation=flower.contact_pose.orientation
    flower.approach_direction.x,flower.approach_direction.y,flower.approach_direction.z=tuple(-v for v in normal)
    array=FlowerDetectionArray();array.header=flower.header;array.camera_frame='SIMULATOR_GROUND_TRUTH_TEST';array.flowers=[flower]
    info={'kind':'simulator_ground_truth','flower_name':spec['name'],'plant_model':spec['model'],
          'entity_measurement_stamp':stamp,'mesh_measurements':str(TRUTH),'position':list(contact.translation),'normal':list(normal)}
    return array,info
