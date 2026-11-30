"""Flower-sized hemisphere geometry shared with the ROS constraint controller.

The hemisphere is centred on the blossom and faces its outward surface normal.
Its diameter is twice the measured flower diameter, so its radius equals that
measurement. The flower-plane contact guard remains independent.
"""
import math


def normalised(values):
    v=tuple(float(x) for x in values)
    if len(v)!=3 or not all(math.isfinite(x) for x in v):raise ValueError('Invalid workspace vector')
    length=math.hypot(*v)
    if length<1e-9:raise ValueError('Invalid flower normal')
    return tuple(x/length for x in v)


def dot(a,b):return sum(x*y for x,y in zip(a,b))


def flower_radius(target):
    diameter=target.get('diameter')
    if type(diameter) not in (int,float) or not math.isfinite(diameter) or not .006<=diameter<=.20:
        raise ValueError('A valid measured flower diameter is required for the hemisphere')
    return float(diameter)


def control_radius(radius):
    if not math.isfinite(radius) or radius<=0.:raise ValueError('Invalid hemisphere radius')
    return radius-min(.0015,.06*radius)


def coordinates(point,center,normal):
    n=normalised(normal);d=tuple(float(p)-float(c) for p,c in zip(point,center))
    if len(d)!=3 or not all(math.isfinite(x) for x in d):raise ValueError('Invalid workspace point')
    h=dot(d,n);radial=tuple(v-h*a for v,a in zip(d,n))
    return n,d,h,radial


def contains(point,center,normal,radius,margin=0.,tolerance=1e-9):
    _,d,h,_=coordinates(point,center,normal)
    return h>=margin-tolerance and math.hypot(*d)<=radius+tolerance


def project(point,center,normal,radius,margin=0.):
    """Project onto the convex intersection of a ball and the contact half-space."""
    if not 0.<=margin<radius:raise ValueError('Flower hemisphere is smaller than its contact margin')
    n,d,h,radial=coordinates(point,center,normal)
    h=max(margin,h);rho=math.hypot(*radial);length=math.hypot(rho,h)
    if length>radius:
        factor=radius/length;h*=factor;radial=tuple(v*factor for v in radial)
        if h<margin:
            h=margin;bound=math.sqrt(max(0.,radius*radius-margin*margin))
            factor=bound/max(math.hypot(*radial),1e-12)
            radial=tuple(v*min(1.,factor) for v in radial)
    return tuple(float(c)+h*a+r for c,a,r in zip(center,n,radial))


def entry_point(target,margin):
    r=control_radius(flower_radius(target))
    if margin>=r:raise ValueError('Flower hemisphere has no safe entry volume')
    h=margin+.65*(r-margin);n=normalised(target['normal'])
    return tuple(c+h*a for c,a in zip(target['position'],n))


def entry_ready(target,point,margin):
    return contains(point,target['position'],target['normal'],control_radius(flower_radius(target)),margin)


def command_inside(command,target,margin,tip=None):
    goal=project(command['planeTarget'],target['position'],target['normal'],control_radius(flower_radius(target)),margin)
    advance=command['advance'];n=normalised(target['normal'])
    if tip is not None and abs(dot(tuple(g-p for g,p in zip(goal,command['planeTarget'])),n))>1e-10:
        capped=max(-1.,min(1.,dot(tuple(p-g for p,g in zip(tip,goal)),n)/.02))
        advance=min(advance,max(0.,capped)) if advance>0. else max(advance,min(0.,capped))
    return dict(command,planeTarget=list(goal),advance=advance,cylinderConstraint=False,hemisphereConstraint=True)


def velocity_inside(tip,center,normal,velocity,radius,margin,horizon=.25):
    horizon=max(.05,horizon)
    predicted=tuple(p+horizon*v for p,v in zip(tip,velocity))
    bound=radius-min(.0005,.02*radius)
    goal=project(predicted,center,normal,bound,margin)
    return tuple((g-p)/horizon for g,p in zip(goal,tip))
