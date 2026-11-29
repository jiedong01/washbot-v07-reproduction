"""Small adapters for observed paint and the delivered wheel localizer.

Paint is white/yellow RGB evidence on calibrated RGB-D ground, observed in at
least three distinct acquisition frames. No line or wheel is inferred from a
servo command, detection box alone or an untagged point cloud.
"""
import math
import numpy as np
from .dual_bay_core import transform, inverse, quaternion_matrix


class GroundPaint:
    def __init__(self):
        self.counts={};self.last_stamp=-1;self.lines=[]

    def observe(self, image, depth_m, k, ext, base, stamp):
        if stamp<=self.last_stamp:return
        self.last_stamp=stamp
        import cv2
        hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
        paint=((hsv[:,:,1]<45)&(hsv[:,:,2]>185)) | ((hsv[:,:,0]>=15)&(hsv[:,:,0]<=38)&(hsv[:,:,1]>95)&(hsv[:,:,2]>120))
        yy,xx=np.nonzero(paint & np.isfinite(depth_m) & (depth_m>.3) & (depth_m<7.))
        if len(xx)<30:return
        step=max(1,len(xx)//5000);xx,yy=xx[::step],yy[::step];z=depth_m[yy,xx]
        p=np.column_stack([(xx-k[2])*z/k[0],(yy-k[5])*z/k[4],z])
        p=p@quaternion_matrix(ext['quaternion']).T+ext['translation']
        p=p[np.abs(p[:,2])<.05]
        if len(p)<30:return
        c,s=math.cos(base[2]),math.sin(base[2])
        xy=p[:,:2]@np.array([[c,s],[-s,c]])+base[:2]
        cells={tuple(q) for q in np.floor(xy/.05).astype(int) if np.linalg.norm(q*.05)<15}
        for key in cells:self.counts[key]=min(10,self.counts.get(key,0)+1)
        trusted=np.array([p for p,n in self.counts.items() if n>=3],dtype=int)
        if len(trusted)<30:return
        lo=trusted.min(axis=0)-2;size=trusted.max(axis=0)-lo+3
        if max(size)>600:return
        mask=np.zeros((size[1],size[0]),np.uint8)
        q=trusted-lo;mask[q[:,1],q[:,0]]=255
        found=cv2.HoughLinesP(mask,1,np.pi/360,threshold=25,minLineLength=30,maxLineGap=3)
        if found is None:return
        self.lines=[dict(a=((line[0,:2]+lo+.5)*.05).tolist(),b=((line[0,2:]+lo+.5)*.05).tolist(),
                         source='RGBD_ground_white_or_yellow_min_3_acquisition_frames',stamp_ns=stamp)
                    for line in found[:30]]


def marked_candidates(lines, boundary, expected_yaw):
    """A pair of observed >=6m edges 3m apart is a marked bay candidate."""
    from .dual_bay_core import wrap
    result=[]
    for i,a in enumerate(lines):
        v=np.array(a['b'])-a['a'];length=np.linalg.norm(v)
        if length<5.95:continue
        u=v/length
        if np.dot(u,[math.cos(expected_yaw),math.sin(expected_yaw)])<0:u=-u
        yaw=math.atan2(u[1],u[0])
        if abs(wrap(yaw-expected_yaw))>math.radians(8):continue
        n=np.array([-u[1],u[0]])
        for b in lines[i+1:]:
            w=np.array(b['b'])-b['a'];ln=np.linalg.norm(w)
            if ln<5.95 or abs(np.dot(w/ln,n))>math.sin(math.radians(3)):continue
            ca=np.mean([a['a'],a['b']],axis=0);cb=np.mean([b['a'],b['b']],axis=0)
            if not 2.9<=abs(np.dot(cb-ca,n))<=3.1:continue
            lo=max(min(np.dot(p,u) for p in (a['a'],a['b'])),min(np.dot(p,u) for p in (b['a'],b['b'])))
            hi=min(max(np.dot(p,u) for p in (a['a'],a['b'])),max(np.dot(p,u) for p in (b['a'],b['b'])))
            if hi-lo<5.95:continue
            center=u*((lo+hi)/2)+n*np.dot((ca+cb)/2,n)
            result.append(dict(center=center.tolist(),yaw=yaw,source='observed_ground_markings'))
    return result


def observed_wheels(points_home, tags, vehicle):
    from washbot_sight.geometry.wheel_stop_localizer import localize_wheel_stops,WheelStopConfig
    result=localize_wheel_stops(points_home,tags,WheelStopConfig(standoff_m=.55))
    if not result.ok:return {},result.reason
    found={}
    for wheel in result.wheels:
        if not wheel.observed:continue
        local=transform((*wheel.wheel_xy,0),inverse(vehicle))
        name=('entrance' if local[0]>0 else 'inner')+'_'+('left' if local[1]>0 else 'right')+'_wheel'
        found[name]=wheel.wheel_xy.tolist()
    return found,result.reason
