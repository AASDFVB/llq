"""Shared planning limits and preview/execution interpolation; no device I/O."""
import bisect
import math
from pathlib import Path
import yaml


def load_planning_axes(axes, limits_path):
    bounds=yaml.safe_load(Path(limits_path).read_text())['joints']
    if len(axes)!=6 or [a['name'] for a in axes]!=[f'J{i}' for i in range(6)]:
        raise ValueError('Planning axes must be J0..J5')
    result=[]
    for a in axes:
        lo,hi=bounds[a['name']]
        if not all(math.isfinite(x) for x in (lo,hi)) or lo>=hi:
            raise ValueError('Invalid planning bounds')
        lo,hi=max(lo,a['lower']),min(hi,a['upper'])
        if lo>=hi:raise ValueError('Planning and control bounds do not intersect')
        result.append(dict(a,lower=lo,upper=hi))
    return result


def path_times(positions):
    rows=[tuple(float(x) for x in row) for row in positions]
    if not 2<=len(rows)<=100 or any(len(r)!=6 or not all(map(math.isfinite,r)) for r in rows):
        raise ValueError('Path requires 2..100 finite six-axis points')
    times=[0.]
    for a,b in zip(rows,rows[1:]):
        delta=max(abs(y-x) for x,y in zip(a,b))
        times.append(times[-1]+max(.25,1.875*delta/.08,math.sqrt(5.774*delta/.2))+1e-6)
    if times[-1]>60:raise ValueError('Path exceeds 60 seconds')
    return times


def path_sample(positions,times,elapsed):
    index=min(max(0,bisect.bisect_right(times,elapsed)-1),len(times)-2)
    s=max(0.,min(1.,(elapsed-times[index])/(times[index+1]-times[index])))
    blend=s**3*(10+s*(-15+6*s))
    return [a+(b-a)*blend for a,b in zip(positions[index],positions[index+1])]
