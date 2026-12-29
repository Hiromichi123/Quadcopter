"""A deterministic local packet source. No ROS, SSH, device or simulator access."""
import base64
from io import BytesIO
from math import sin, cos, pi, sqrt
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
TEXTURES = ROOT/'models/nuedc/materials/textures'
ROUTES = {
    2024: [(0.75,.75,.08),(.75,.75,1.42),(.77,1.33,1.40),(.77,2,1.4),(.77,2.67,1.4),(.75,.75,1.14),(.75,.75,.08)],
    2025: [(4.5,.5,.08),(4.5,.5,1.25),(3.5,1.5,1.28),(2.5,2,1.38),(2.5,3,1.25),(4.5,.5,1.25),(4.5,.5,.08)],
    2026: [(1.125,1.125,.08),(1.125,1.125,1.2),(1.5,1.7,1.2),(1.5,2.2,1.28),(1.5,2.7,1.2),(1.125,1.125,1.2),(1.125,1.125,.08)],
}
PHASES = ['起飞','接近','观测','复核','返航','降落']


def camera(field, pose, texture):
    """Pinhole projection of the original print. This is a synthetic plane, not a scene render."""
    from PIL import Image
    r,p,y=pose['roll'],pose['pitch'],pose['yaw']
    sr,cr,sp,cp,sy,cy=sin(r),cos(r),sin(p),cos(p),sin(y),cos(y)
    axes=((cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr),
          (sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr),(-sp,cp*sr,cp*cr))
    origin=[pose[k] for k in ('x','y','z')]
    front=field==2024
    rays=[]
    for a,b,c in axes:
        dx,dy,fwd=-b,(-c if front else -a),(a if front else -c)
        rays.append((dx,dy,(222 if front else 160)*fwd-160*dx-120*dy))
    normal=0 if front else 2
    offset=(1.5 if front else 0)-origin[normal]
    projection=[(1,3,-1,2),(2,1.8,-1,1.2)] if front else [
        (0,0,1,5 if field==2025 else 4),(1,4 if field==2025 else 5,-1,4 if field==2025 else 5)]
    den=rays[normal]
    coeff=[]
    for (axis,base,scale,span),length in zip(projection,texture.size):
        coeff.extend(((base+scale*origin[axis])*d+scale*offset*v)*length/span/den[2]
                     for d,v in zip(den,rays[axis]))
    coeff.extend(d/den[2] for d in den[:2])
    image=texture.transform((320,240),Image.Transform.PERSPECTIVE,coeff,
                            Image.Resampling.BILINEAR,fillcolor='#8e969b')
    out=BytesIO()
    image.save(out,'JPEG',quality=84)
    return base64.b64encode(out.getvalue()).decode()


def packets(field, gap=False):
    from PIL import Image, ImageDraw
    with Image.open(TEXTURES/({2024:'rack_A',2025:'habitat',2026:'circuit'}[field]+'.png')) as original:
        texture=original.convert('RGB')
    texture.thumbnail((1800,1800))
    if field==2025:
        draw=ImageDraw.Draw(texture)
        scale=texture.width/5
        for col in range(9):
            for row in range(7):
                x,y=(.25+.5*col)*scale,(3.75-.5*row)*scale
                for j in range(5):
                    a,b=(.015+j*.1)*scale,(.085+j*.1)*scale
                    draw.line((x+a,y,x+b,y),fill='#526272',width=4)
                    draw.line((x,y-a,x,y-b),fill='#526272',width=4)
    if field==2026:
        width=round(.6*texture.width/4)
        with Image.open(TEXTURES/'platform.png') as src:
            cart=src.convert('RGB').resize((width,width))
    points=ROUTES[field]
    yield dict(t=0,topic='config',data=dict(version=1,field=field,frame='ENU_FLU',
        simulated=True,route=points,vehicle='演示四旋翼',origin=[0,0,0],heading=0,
        camera='synthetic_print',scenario='定位断流' if gap else '正常巡查'))
    yield dict(t=0,topic='state',data=dict(armed=True,mode='DEMO'))
    for i in range(1201):
        t=i/100
        k=min(5,i//200)
        u=t/2-k
        a,b=points[k:k+2]
        pos=[x+(y-x)*u*u*(3-2*u) for x,y in zip(a,b)]
        vel=[(y-x)*3*u*(1-u) for x,y in zip(a,b)]
        acc=[(y-x)*1.5*(1-2*u) for x,y in zip(a,b)]
        yaw=0 if field==2024 else pi/2+.34*sin(t*pi/6)
        roll=.11*sin(u*2*pi)*sin(k*1.8)
        pitch=-.12*sin(u*2*pi)*sin(k*.9)
        pose=dict(zip(('x','y','z'),pos))
        pose.update(roll=roll,pitch=pitch,yaw=yaw,vx=vel[0],vy=vel[1],vz=vel[2])
        def msg(topic,data):
            return dict(t=t,topic=topic,data=data,stamp_ns=i*10000000)
        if i%200==0 and i<1200:
            yield msg('event',dict(phase=PHASES[k],step=k+1,code='STEP'))
        if i in (430,485,525):
            yield msg('agent',dict(code={430:'OBSERVE',485:'TARGET_AMBIGUOUS',525:'SELECT_TARGET'}[i],
                                   model='模拟 Agent',request_id='review-1',
                                   status='running' if i<525 else 'completed',
                                   prompt='对比两个候选，选择一个目标进行复核。',
                                   answer='选择目标 6，进入近距离复核。' if i==525 else None,
                                   candidates=[3,6],selected=6 if i==525 else None,simulated=True))
        if gap and i in (640,730):
            yield msg('log',dict(level='WARN' if i==640 else 'INFO',text='定位丢失' if i==640 else '定位恢复'))
        yield msg('imu',dict(accel=[*acc[:2],acc[2]+9.81],gyro=[.35*cos(u*2*pi)*sin(k*1.8),
                  -.38*cos(u*2*pi)*sin(k*.9),0 if field==2024 else .34*pi/6*cos(t*pi/6)]))
        if i%5==0:
            yield msg('setpoint',dict(x=b[0],y=b[1],z=b[2],yaw=yaw))
            if not (gap and 640<=i<730):
                yield msg('pose',pose)
        if i%10==0:
            yield msg('power',dict(voltage=16.65-.054*t,current=5+sqrt(sum(x*x for x in vel)),remaining=94-.41*t))
            yield msg('lidar',dict(frame='body',xyz=[[round(cos(j*pi/12),4),round(sin(j*pi/12),4),-pos[2]] for j in range(24)]))
            if field==2026:
                cart_y=1.7+max(0,min(1,(t-4)/4))
                yield msg('platform',dict(x=1.5,y=cart_y,yaw=0))
        if i%20==0:
            plane=texture
            if field==2026:
                plane=texture.copy()
                plane.paste(cart,(round(1.2*texture.width/4),round((4.7-cart_y)*texture.height/5)))
            yield msg('camera',dict(jpeg=camera(field,pose,plane),width=320,height=240))
    yield dict(t=12,topic='state',data=dict(armed=False,mode='DEMO'))
