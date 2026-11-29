"""Dual-bay decisions. No ROS publishers, actuator or fabricated observations."""
from dataclasses import dataclass
import math
import numpy as np
from washbot_mapping.online_coverage import inside, segment_distance


def wrap(yaw):
    return math.atan2(math.sin(yaw), math.cos(yaw))


def transform(pose, reference):
    x, y, yaw = reference
    c, s = math.cos(yaw), math.sin(yaw)
    return (x+c*pose[0]-s*pose[1], y+s*pose[0]+c*pose[1],
            yaw+(pose[2] if len(pose)>2 else 0))


def inverse(pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (-c*x-s*y, s*x-c*y, -yaw)


class FullTurn:
    """Verify continuous measured yaw, using segments smaller than pi."""
    def __init__(self, yaw):
        self.last, self.accumulated = yaw, 0.

    def update(self, yaw):
        delta = wrap(yaw-self.last)
        if abs(delta) > .5:
            raise ValueError('yaw_feedback_discontinuity')
        self.accumulated += delta
        self.last = yaw
        return self.accumulated >= 2*math.pi-.04


class CameraFrames:
    """Reject transition/queued frames by *acquisition* time and generation.

    The timer provides a conservative exclusion interval, not encoder feedback.
    Full base->optical transforms are independently calibrated for each detent.
    """
    def __init__(self, calibration, settle_s):
        self.calibration, self.settle_s = calibration, settle_s
        self.pose, self.generation, self.resume_ns = None, 0, 2**63-1
        self.reason = 'not_started'

    def request(self, pose, acquisition_now_ns):
        self.generation += 1
        self.pose, self.resume_ns = pose, 2**63-1
        self.request_ns = acquisition_now_ns
        self.reason = 'servo_transition_no_measured_angle_feedback'

    def stable(self, now_ns, echoed_target, state):
        ext = self.calibration.get(self.pose)
        if not isinstance(ext, dict) or not ext.get('source'):
            self.reason = 'missing_calibration_'+str(self.pose)
            return False
        values = ext.get('translation', [])+ext.get('quaternion', [])
        if len(values)!=7 or not all(math.isfinite(x) for x in values):
            raise ValueError('invalid_full_camera_extrinsics')
        if abs(sum(x*x for x in ext['quaternion'])-1)>.001:
            raise ValueError('camera_quaternion_not_unit')
        if echoed_target!=self.pose or state not in ('READY','ACCEPTED_UNVERIFIED'):
            return False
        if now_ns-self.request_ns < self.settle_s*1e9:
            return False
        self.resume_ns = now_ns
        self.reason = 'timed_exclusion_with_echo; mechanical_arrival_NOT_MEASURED'
        return True

    def accept(self, stamps_ns, generation, now_ns):
        return (generation==self.generation and len(set(stamps_ns))==1 and
                self.resume_ns<stamps_ns[0]<=now_ns and now_ns-stamps_ns[0]<=500_000_000)


@dataclass
class Observation:
    stamp_ns: int
    bay: str
    identity: str
    confidence: float
    position: tuple
    yaw: float
    valid: bool = True
    source: str = 'sensor'


class VehicleConfirmation:
    def __init__(self, duration=30., confidence=.90, max_gap=.8):
        self.duration, self.confidence, self.max_gap = duration, confidence, max_gap
        self.histories, self.served, self.departures = {}, {}, {}
        self.last_reset = {}

    def reset(self, bay, reason):
        self.histories.pop(bay, None)
        self.last_reset[bay] = reason

    def tick(self, now_ns):
        for bay, h in list(self.histories.items()):
            if (now_ns-h['last'])/1e9 > self.max_gap:
                self.reset(bay, 'detection_stream_gap')

    def update(self, obs, now_ns):
        self.tick(now_ns)
        h = self.histories.get(obs.bay)
        if (not obs.valid or not -.02 <= (now_ns-obs.stamp_ns)/1e9 <= .5 or
                not math.isfinite(obs.confidence) or obs.confidence<self.confidence or
                not obs.identity or len(obs.position)!=2 or
                not all(math.isfinite(x) for x in (*obs.position,obs.yaw))):
            self.reset(obs.bay,'invalid_low_confidence_missing_or_stale')
            return
        if h and obs.stamp_ns==h['last']:
            return  # Fresh duplicates do not advance; stale duplicates reset above.
        if h and (obs.stamp_ns<h['last'] or obs.identity!=h['identity'] or
                  math.dist(obs.position,h['anchor'])>.06 or abs(wrap(obs.yaw-h['yaw']))>.04):
            self.reset(obs.bay,'target_changed_or_vehicle_moving')
            h = None
        if h is None:
            h = dict(start=obs.stamp_ns,last=obs.stamp_ns,identity=obs.identity,
                     anchor=obs.position,yaw=obs.yaw,ready=None,source=obs.source)
            self.histories[obs.bay] = h
        h['last'] = obs.stamp_ns
        if (h['last']-h['start'])/1e9>=self.duration and h['ready'] is None:
            h['ready'] = obs.stamp_ns

    def next_bay(self, now_ns):
        self.tick(now_ns)
        ready = [(h['ready'],bay) for bay,h in self.histories.items()
                 if h['ready'] is not None and bay not in self.served]
        return min(ready)[1] if ready else None

    def mark_served(self, bay):
        self.served[bay] = dict(self.histories[bay])
        self.reset(bay,'served_until_confirmed_departure')

    def departure(self, bay, stamp_ns, *, fresh, visible, geometry_empty):
        # Occlusion, stale negatives or a detector miss never unlock a bay.
        if not (fresh and visible and geometry_empty):
            self.departures.pop(bay,None)
            return False
        first,last = self.departures.get(bay,(stamp_ns,stamp_ns))
        if stamp_ns<=last or stamp_ns-last>800_000_000:
            first = stamp_ns
        self.departures[bay] = (first,stamp_ns)
        if stamp_ns-first>=5_000_000_000:
            self.served.pop(bay,None)
            self.reset(bay,'confirmed_departure')
            return True
        return False


class Dwell:
    """Continuous monotonic 10 seconds, backed by distinct fresh MCU samples."""
    def __init__(self, target, seconds=10.):
        self.target, self.seconds = target, seconds
        self.start, self.last, self.samples = None, None, []
        self.resets = 0

    def update(self, pose, v, w, tracking, mode, sample_ns, now, sample_age):
        valid = (sample_age<=.20 and math.dist(pose[:2],self.target[:2])<=.08 and
                 abs(wrap(pose[2]-self.target[2]))<=.06 and abs(v)<=.01 and abs(w)<=.015 and
                 not tracking and mode in (0,2,3))
        if self.last is not None and sample_ns<=self.last:
            if sample_age>.20:
                self.start,self.samples=None,[]
                self.resets+=1
            return False
        self.last = sample_ns
        if not valid:
            if self.start is not None:
                self.resets += 1
            self.start, self.samples = None, []
            return False
        if self.samples and now-self.samples[-1][0]>.20:
            self.start, self.samples = None, []
            self.resets += 1
        if self.start is None:
            self.start = now
        self.samples.append((now,sample_ns,*pose,v,w,tracking,mode))
        return now-self.start>=self.seconds


def bay_layout(boundary, entrance, radius=.30, clearance=.12, markings=()):
    """Pack two 3 x 6 m bays with an aisle, aligned to measured entrance/walls."""
    rear = np.mean([p for p in boundary if math.dist(p,entrance[0])>.1 and math.dist(p,entrance[1])>.1],axis=0)
    entry = np.mean(entrance,axis=0)
    u = entry-rear
    u /= np.linalg.norm(u)
    v = np.array([-u[1],u[0]])
    coords = np.array([[np.dot(p,u),np.dot(p,v)] for p in boundary])
    lo, hi = coords.min(axis=0),coords.max(axis=0)
    length,width = hi-lo
    if length<6+2*(radius+clearance) or width<7+2*clearance:
        raise ValueError(f'two_bays_do_not_fit:length={length:.2f},width={width:.2f}; need length>=6.84,width>=7.24')
    bays = {}
    for name,sign in [('A',-1),('B',1)]:
        center = u*((lo[0]+hi[0])/2)+v*((lo[1]+hi[1])/2+sign*2)
        yaw = math.atan2(u[1],u[0])
        corners = [transform((x,y,0),(*center,yaw))[:2] for x,y in [(-3,-1.5),(3,-1.5),(3,1.5),(-3,1.5)]]
        if not all(inside(c,boundary) for c in corners):
            raise ValueError('bay_outside_conservative_boundary:'+name)
        bays[name] = dict(center=list(center),yaw=yaw,polygon=corners,
                          reference='entrance_end_at_positive_longitudinal',
                          templates=service_targets((*center,yaw),4.4,1.8,2.6,1.55,source='estimated_empty_bay'))
    if markings:
        from .dual_bay_observations import marked_candidates
        from itertools import combinations
        candidates=marked_candidates(markings,boundary,math.atan2(u[1],u[0]))
        candidates += [dict(center=b['center'],yaw=b['yaw'],source='wall_axis_fallback') for b in bays.values()]
        valid=[]
        for candidate in candidates:
            c=(*candidate['center'],candidate['yaw'])
            corners=[transform((x,y,0),c)[:2] for x,y in [(-3,-1.5),(3,-1.5),(3,1.5),(-3,1.5)]]
            if all(inside(p,boundary) and min(segment_distance(p,a,b) for a,b in zip(boundary,boundary[1:]+boundary[:1]))>=clearance for p in corners):
                candidate['polygon']=corners;valid.append(candidate)
        pairs=[]
        for a,b in combinations(valid,2):
            # Common long axis and a lateral safety aisle. Reject overlaps.
            delta=np.array(b['center'])-a['center'];lateral=abs(np.dot(delta,v))
            if lateral<3+2*clearance:continue
            separated=False
            for polygon in (a['polygon'],b['polygon']):
                for p,q in zip(polygon,polygon[1:]+polygon[:1]):
                    edge=np.array(q)-p;axis=np.array([-edge[1],edge[0]])/np.linalg.norm(edge)
                    aa=np.array(a['polygon'])@axis;bb=np.array(b['polygon'])@axis
                    if max(bb.min()-aa.max(),aa.min()-bb.max())>=clearance:separated=True
            if not separated:continue
            pairs.append((sum(x['source']=='observed_ground_markings' for x in (a,b)),a,b))
        if pairs:
            _,a,b=max(pairs,key=lambda item:item[0])
            for name,selected in zip(('A','B'),sorted((a,b),key=lambda x:np.dot(x['center'],v))):
                bays[name].update(selected)
                bays[name]['templates']=service_targets((*selected['center'],selected['yaw']),4.4,1.8,source='estimated_empty_bay')
    for bay in bays.values():bay.setdefault('source','wall_axis_fallback_no_trusted_pair')
    return bays


def service_targets(vehicle, length, width, wheelbase=2.6, track=1.55, *, source, wheels=None, margin=.55):
    if not (2.5<=length<=5.5 and 1.2<=width<=2.5 and 1.5<=wheelbase<length):
        raise ValueError('vehicle_geometry_out_of_range')
    result = []
    # Named by physical bay ends: same process for forward/reverse entry.
    for end,lon in [('inner',-wheelbase/2),('entrance',wheelbase/2)]:
        for side,sign in [('left',1),('right',-1)]:
            label=end+'_'+side+'_wheel'
            measured = wheels and label in wheels
            part = wheels[label] if measured else transform((lon,sign*track/2,0),vehicle)[:2]
            if measured:
                measured_local=transform((*part,0),inverse(vehicle))
                if abs(measured_local[0])>length/2 or abs(measured_local[1])>width/2+.2:
                    raise ValueError('measured_wheel_outside_observed_body:'+label)
                dock=transform((measured_local[0],sign*(width/2+margin),0),vehicle)
                dock=(*dock[:2],math.atan2(part[1]-dock[1],part[0]-dock[0]))
            else:dock = transform((lon,sign*(width/2+margin),-sign*math.pi/2),vehicle)
            result.append(dict(name=label,part=list(part),dock=dock,
                               provenance='measured_wheel' if measured else source+'_wheel_estimate'))
    for end,sign in [('inner_end',-1),('entrance_end',1)]:
        part = transform((sign*length/2,0,0),vehicle)[:2]
        dock = transform((sign*(length/2+margin),0,math.pi if sign>0 else 0),vehicle)
        result.append(dict(name=end,part=list(part),dock=dock,provenance=source+'_body_end'))
    return result


def order_targets(targets, start, path_length):
    """Six unique targets, least-length feasible permutation (720 choices)."""
    from itertools import permutations
    if len(targets)!=6 or len({x['name'] for x in targets})!=6:
        raise ValueError('six_distinct_targets_required')
    costs = {}
    def cost(a,b):
        k=(tuple(a),tuple(b))
        if k not in costs:
            costs[k]=path_length(a,b)
        return costs[k]
    def total(order):
        return sum(cost(a,b['dock']) for a,b in zip([start]+[x['dock'] for x in order[:-1]],order))
    best = min(permutations(targets),key=total)
    if not math.isfinite(total(best)):
        raise ValueError('no_complete_six_point_route')
    return list(best)


def quaternion_rpy(roll,pitch,yaw):
    cr,sr=math.cos(roll/2),math.sin(roll/2)
    cp,sp=math.cos(pitch/2),math.sin(pitch/2)
    cy,sy=math.cos(yaw/2),math.sin(yaw/2)
    return [sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy,cr*cp*cy+sr*sp*sy]


def quaternion_product(a,b):
    x,y,z,w=a;X,Y,Z,W=b
    return [w*X+x*W+y*Z-z*Y,w*Y-x*Z+y*W+z*X,w*Z+x*Y-y*X+z*W,w*W-x*X-y*Y-z*Z]


def quaternion_matrix(q):
    x,y,z,w=q
    if abs(sum(float(v)*float(v) for v in q)-1)>.001:raise ValueError('nonunit_quaternion')
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def view_visibility(bays,base,extrinsic,k,width,height):
    rotation=quaternion_matrix(extrinsic['quaternion'])
    result={}
    for bay,layout in bays.items():
        points=[(*layout['center'],.7)]+[(p[0],p[1],z) for p in layout['polygon'] for z in (.15,1.5)]
        flags=[]
        for x,y,z in points:
            body=transform((x,y,0),inverse(base))
            optical=rotation.T@(np.array([body[0],body[1],z])-extrinsic['translation'])
            if optical[2]<=.1:flags.append(False);continue
            u=k[0]*optical[0]/optical[2]+k[2];v=k[4]*optical[1]/optical[2]+k[5]
            flags.append(bool(0<=u<width and 0<=v<height))
        result[bay]=dict(center_visible=flags[0],full_template_visible=all(flags[1:]),visible_template_fraction=sum(flags[1:])/8)
    return result
