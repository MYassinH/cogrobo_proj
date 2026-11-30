"""Atomic assisted-source selection; every command carries its original deadline."""
import json
import math

JOINT_NAMES=tuple(f'arm_{i}_joint' for i in range(1,8))
MAX_JOINT_SPEED=.4
HAPTIC_MAX_JOINT_SPEED=2.35  # Largest arm-joint URDF rate; the solver/Servo apply each joint's limit.


def decode_command(data,now):
    value=json.loads(data)
    if not isinstance(value,dict) or type(value.get('enabled')) is not bool:raise ValueError('Invalid enabled flag')
    kind=value.get('kind')
    if kind not in ('stop','twist','joint'):raise ValueError('Invalid assisted command kind')
    received=float(value['receivedAt']);generated=float(value['generatedAt'])
    if not all(math.isfinite(t) for t in (received,generated)):raise ValueError('Invalid timestamp')
    if not -.05<=now-generated<=.20 or (value['enabled'] and not -.05<=now-received<=.20):raise ValueError('Expired command')
    values=value.get('values',[])
    size={'stop':0,'twist':6,'joint':7}[kind]
    if not isinstance(values,list) or len(values)!=size:raise ValueError('Invalid command dimensions')
    if any(type(v) not in (int,float) or not math.isfinite(v) for v in values):raise ValueError('Invalid command values')
    hemisphere=value.get('hemisphereConstraint',False)
    if type(hemisphere) is not bool:raise ValueError('Invalid hemisphere flag')
    limit=HAPTIC_MAX_JOINT_SPEED if hemisphere else MAX_JOINT_SPEED
    if kind=='joint' and any(abs(v)>limit for v in values):raise ValueError('Joint speed exceeds bound')
    return dict(kind=kind,enabled=value['enabled'] and kind!='stop',values=values,
                receivedAt=received,generatedAt=generated,hemisphereConstraint=hemisphere)
