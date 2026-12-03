"""Pure evaluation geometry. Never imported by estimation or control."""
import bisect
import math
import xml.etree.ElementTree as ET


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def world_pose(sample, origin):
    x, y, yaw = sample
    ox, oy, angle = origin
    return ox+math.cos(angle)*x-math.sin(angle)*y, oy+math.sin(angle)*x+math.cos(angle)*y, wrap(yaw+angle)


def local_pose(sample, origin):
    x, y, yaw = sample
    ox, oy, angle = origin
    return math.cos(angle)*(x-ox)+math.sin(angle)*(y-oy), -math.sin(angle)*(x-ox)+math.cos(angle)*(y-oy), wrap(yaw-angle)


def interpolate(samples, t, tolerance=.15, times=None):
    if not samples:
        return None
    if times is None:
        times = [s[0] for s in samples]
    i = bisect.bisect_left(times, t)
    if i<len(samples) and abs(times[i]-t)<1e-8:
        return samples[i][1:]
    if i==0 or i==len(samples):
        return None  # No extrapolation or reuse of stale estimates.
    a,b=samples[i-1],samples[i]
    if t-a[0]>tolerance or b[0]-t>tolerance or b[0]<=a[0]:
        return None
    f=(t-a[0])/(b[0]-a[0])
    return (a[1]+f*(b[1]-a[1]), a[2]+f*(b[2]-a[2]), wrap(a[3]+f*wrap(b[3]-a[3])))


def read_world(path):
    boxes=[]
    target=None
    for model in ET.parse(path).findall('./world/model'):
        mp=list(map(float,model.findtext('pose','0 0 0 0 0 0').split()))
        for link in model.findall('link'):
            lp=list(map(float,link.findtext('pose','0 0 0 0 0 0').split()))
            for collision in link.findall('collision'):
                size=collision.findtext('geometry/box/size')
                if size is None:
                    raise ValueError('Evaluation geometry expects box collisions')
                cp=list(map(float,collision.findtext('pose','0 0 0 0 0 0').split()))
                sx,sy,sz=map(float,size.split())
                # Existing worlds have unrotated model/link boxes. Fail loudly if changed.
                if any(abs(v)>1e-9 for pose in (mp,lp,cp) for v in pose[3:]):
                    raise ValueError('Rotated world boxes require extending evaluation geometry')
                box=(mp[0]+lp[0]+cp[0],mp[1]+lp[1]+cp[1],mp[2]+lp[2]+cp[2],sx/2,sy/2,sz/2)
                boxes.append(box)
                if link.get('name')=='red_target':
                    target=box
    if target is None:
        raise ValueError('red_target collision not found')
    return boxes,target


def touches_box(pose, z, box):
    """SAT of the full 0.54 x 0.47 x 0.25 m collision box and world box."""
    x,y,yaw=pose
    bx,by,bz,hx,hy,hz=box
    if abs((z-.02)-bz)>=.125+hz-1e-5:
        return False
    c,s=math.cos(yaw),math.sin(yaw)
    dx,dy=bx-x,by-y
    for ax,ay in ((1,0),(0,1),(c,s),(-s,c)):
        separation=abs(dx*ax+dy*ay)
        vehicle=.27*abs(c*ax+s*ay)+.235*abs(-s*ax+c*ay)
        wall=hx*abs(ax)+hy*abs(ay)
        if separation>=vehicle+wall-1e-5:
            return False
    return True


def target_errors(pose, target):
    x,y,yaw=pose
    cx,cy=x+.265*math.cos(yaw), y+.265*math.sin(yaw)
    tx,ty,_,hx,hy,_=target
    distance=math.hypot(max(0,abs(cx-tx)-hx),max(0,abs(cy-ty)-hy))
    dx,dy=tx-cx,ty-cy
    forward=math.cos(yaw)*dx+math.sin(yaw)*dy
    lateral=-math.sin(yaw)*dx+math.cos(yaw)*dy
    offset=-lateral/(forward*math.tan(1.22/2)) if forward>0 else None
    return distance,offset


def estimation_metrics(truth, estimates, origin, end_time):
    errors=[]
    times=[s[0] for s in estimates]
    for t,x,y,yaw in truth:
        if t>end_time:
            break
        p=interpolate(estimates,t,times=times)
        if p is None:
            continue
        ex,ey,ea=world_pose(p,origin)
        errors.append((t,math.hypot(ex-x,ey-y),wrap(ea-yaw)))
    if not errors:
        return {'samples':0,'position_rmse_m':None,'final_position_error_m':None,'final_yaw_error_rad':None},errors
    return {'samples':len(errors),'position_rmse_m':math.sqrt(sum(e[1]**2 for e in errors)/len(errors)),
            'final_position_error_m':errors[-1][1] if end_time-errors[-1][0]<.2 else None,
            'final_yaw_error_rad':errors[-1][2] if end_time-errors[-1][0]<.2 else None,
            'last_matched_time':errors[-1][0]},errors


def count_contact_episodes(events, gap=.25):
    merged=[]
    for t in sorted(events):
        if not merged or t-merged[-1]>gap:
            merged.append(t)
    return len(merged)


def target_visible(pose, target, boxes, z=-1.):
    """Geometric camera visibility, independent of detector delivery timing."""
    x,y,yaw=pose
    cx,cy=x+.265*math.cos(yaw),y+.265*math.sin(yaw)
    _,offset=target_errors(pose,target)
    if offset is None or abs(offset)>1:
        return False
    dx,dy=target[0]-cx,target[1]-cy
    for box in boxes:
        if box==target or not box[2]-box[5]<z<box[2]+box[5]:
            continue
        lo,hi=0.,1.
        for origin,direction,lower,upper in ((cx,dx,box[0]-box[3],box[0]+box[3]),
                                            (cy,dy,box[1]-box[4],box[1]+box[4])):
            if abs(direction)<1e-12:
                if origin<lower or origin>upper:hi=-1.
            else:
                a,b=(lower-origin)/direction,(upper-origin)/direction
                if a>b:a,b=b,a
                lo,hi=max(lo,a),min(hi,b)
        if hi>=lo and hi>=0 and lo<1:
            return False
    return True


def continuous_hold(samples, end_time, max_gap=.15):
    """Duration of current verified hold; invalid poses or missing truth reset it."""
    start=None;last=None
    for t,valid in samples:
        if t>end_time:break
        if not valid or (last is not None and (t-last>max_gap or t<last)):
            start=None
        if valid and start is None:start=t
        last=t
    if start is None or last is None or end_time-last>max_gap:
        return 0.
    return last-start
