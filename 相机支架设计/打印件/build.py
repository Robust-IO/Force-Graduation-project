"""FR5 twin D435i mount, mm. Run 'pixi run -e cad build-mount' at project root."""
from pathlib import Path
from base64 import b64encode
import json
import math
import sys

import cadquery as cq
import trimesh
from scipy.spatial import ConvexHull

ROOT = Path(__file__).resolve().parent
SOURCE = ROOT.parent / "FR5-wrist-1798274710743-right.json"
DEPTH = 25.05                        # D435i, front plane to rear mounting face
SEAT = 5.5                           # M3x8 screw projects 2.5 mm past this seat
M3 = 3.5
DRIVER = 8.4
WIDTH = 59
FOOT = 7
# Two rows are intentionally asymmetric. Coordinates in the shoe flat pattern.
BOLTS = [(x, u) for u, half in [(-17, 9), (-3, 12)] for x in (-half, half)]
X, Z, O = (1,0,0), (0,0,1), (0,0,0)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def cylinder(x, y, z, diameter, length, axis=Z):
    return cq.Solid.makeCylinder(diameter/2, length, (x,y,z), axis)


def block(x, y, z, w, d, h):
    return cq.Workplane('XY').box(w,d,h).translate((x,y,z)).val()


def install(part, c, index):
    # Local u points radially outwards and local Z points down (STL bed = z0).
    return (part.translate((c['shift'],c['radius'],0)).rotate(O,X,180)
            .rotate(O,Z,c['yaw'] + (180 if index == 0 else 0)))


def plate(p):
    t=p['thick']
    require(min((63-p['pcd']-p['hole'])/2,(p['pcd']-p['hole']-p['bore'])/2) >= 2,
            'Insufficient flange ligament')
    section=cq.Workplane('XY').rect(63,40).extrude(t)
    for i,c in enumerate(p['cams']):
        # Root of each tab is tied into the 63 mm wide central clamping region.
        angle=math.radians(c['yaw']+(180 if i==0 else 0))
        ca,sa=math.cos(angle),math.sin(angle)
        points=[(-31.5,0),(31.5,0),(-31.5,24*(-1)**i),(31.5,24*(-1)**i)]
        for x in (c['shift']-20,c['shift']+20):
            for u in (c['radius']-25,c['radius']+5):
                points.append((ca*x+sa*u,sa*x-ca*u))
        poly=[points[j] for j in ConvexHull(points).vertices]
        section=section.union(cq.Workplane('XY').polyline(poly).close().extrude(t))
    plate=section.edges('|Z').fillet(4).val()
    holes=[cylinder(0,0,-1,p['bore'],t+2)]
    for k in range(8):
        a=math.pi*k/4
        holes.append(cylinder(p['pcd']/2*math.cos(a),p['pcd']/2*math.sin(a),-1,p['hole'],t+2))
    for i,c in enumerate(p['cams']):
        holes.extend(install(cylinder(x,u,-t-1,M3,t+2),c,i) for x,u in BOLTS)
        # One dot on A, two on B, engraved on the wrist side.
        for x in ((0,) if i==0 else (-3,3)):
            holes.append(install(cylinder(x,-10,-t-1,3,1.7),c,i))
    return plate.cut(*holes).clean()


def mount_frame(c):
    a=math.radians(c['pitch'])
    cs,sn=math.cos(a),math.sin(a)
    return DEPTH*cs, c['drop']-DEPTH*sn, cs, sn


def shoe(c,i):
    u,z,cs,sn=mount_frame(c)
    # The two 16 mm contact pads are tangent to the rear face of the camera.
    a,b=(u-8*sn,z-8*cs),(u+8*sn,z+8*cs)
    neck=a[0]+2.4*cs
    require(a[1]-2.4*sn > FOOT+2 and neck>3, 'Not enough room for a saddle at this pitch/drop')
    end=b[0]+14
    profile=[(-24,0),(end,0),(end,b[1]-6),(b[0]+6,b[1]),b,a,
             (neck,a[1]-2.4*sn),(neck,FOOT+2),(neck-2,FOOT),(-24,FOOT)]
    base=cq.Workplane('YZ',origin=(-WIDTH/2,0,0)).polyline(profile).close().extrude(WIDTH)
    # Open centre: two stiff cheeks, no strap over the vent grilles.
    throat=(cq.Workplane("XY",origin=(0,0,-1)).center(0,37).rect(29,62)
            .extrude(c['drop']+5).edges('|Z').fillet(4))
    body=base.cut(throat).edges('|Z and <Y').fillet(5).val()
    cuts=[cylinder(x,y,-1,M3,FOOT+2) for x,y in BOLTS]
    for x in [-22.5,22.5]:
        cuts.append(cylinder(x,u-cs,z+sn,M3,SEAT+2,(0,cs,-sn)))
        cuts.append(cylinder(x,u+SEAT*cs,z-SEAT*sn,DRIVER,90,(0,cs,-sn)))
    # Match the plate's dots on the underside of the shoe.
    for x in ((0,) if i==0 else (-3,3)):
        cuts.append(cylinder(x,-10,FOOT-.7,3,1.7))
    return body.cut(*cuts).clean()


def references(c, i):
    def posed(part):
        if i == 0:
            part=part.rotate(O,(0,1,0),180)
        return part.rotate(O,X,-c['pitch']).translate((0,0,c['drop']))
    body=(cq.Workplane('XY').box(90,DEPTH,25).edges('|Y').fillet(12.4)
          .translate((0,DEPTH/2,0)).val())
    plug=block(45+c['usb']/2,13,0,c['usb'],13,12)
    if c['elbow']:
        plug=plug.fuse(cylinder(45+c['usb']-4,14,0,10,18,(0,1,0)))
    vents=[block(0,13,z,60,10,5) for z in [-15,15]]
    return [posed(part) for part in [body,plug,*vents]]


def solid(part,name):
    require(part.isValid() and len(part.Solids())==1 and part.Volume()>0, name+' must be one valid solid')
    return part.Solids()[0]


def clear(part,other,label):
    volume=part.intersect(other).Volume()
    require(volume < 1e-5,f'{label}: overlap {volume:.4f} mm³')


def swept_fixture(p):
    # Static union envelopes for model.js gap from -9 through +40 mm, CAD Y = -JS Z.
    mid=p['reach']+15.5
    d,h,g=p['hubDepth'],p['hubTop'],p['grip']
    fixed=[block(16,mid+d/2,-g,156,d+49,2*h),
           block(0,mid+d-6,-g-h-22,420,17+49,44),
           block(0,mid+d+36,-g-h-46.5,420,110+49,5)]
    for s in (-1,1):
        fixed.append(block(s*p['post'],mid+d+39,-g+(p['postTop']-85)/2,
                           16,78+16+49,p['postTop']+85))
    return fixed


def check_fit(p, bridge, wings):
    assembly=[bridge]+[install(w,c,i) for i,(w,c) in enumerate(zip(wings,p['cams']))]
    for i,part in enumerate(assembly):
        for other in assembly[:i]:
            clear(part,other,'printed parts')
    bracket=cq.Compound.makeCompound(assembly)
    keepouts=[cylinder(0,0,p['thick'],80,100),cylinder(0,0,-p['adapter'],80,p['adapter']),
              block(0,0,-p['adapter']-43.5,50,35,87)]
    for k in keepouts:
        clear(bracket,k,'wrist, metal disc or gripper')
    log=[]
    accessories=[]
    for i,c in enumerate(p['cams']):
        label='AB'[i]
        world=lambda obj: install(obj,c,i)
        cam,usb,v1,v2=[world(o) for o in references(c,i)]
        require(usb.Center().x > cam.Center().x, label+" USB not on the right")
        for o in (cam,usb,v1,v2):
            clear(bracket,o,label+' body, plug or vents')
        for k in keepouts+accessories:
            clear(cam,k,label+' camera / neighbour')
            clear(usb,k,label+' plug / neighbour')
        accessories.extend([cam,usb])
        require(cam.distance(assembly[i+1]) < 1e-5,'rear face is not seated')
        u,z,cs,sn=mount_frame(c)
        for x in (-22.5,22.5):
            clear(bracket,world(cylinder(x,u,z,3.3,100,(0,cs,-sn))),'camera screw')
            clear(bracket,world(cylinder(x,u+SEAT*cs,z-SEAT*sn,8,90,(0,cs,-sn))),'driver')
            # Check seat thickness with a washer-sized annular probe.
            ring=cylinder(x,u,z,6,SEAT,(0,cs,-sn)).cut(cylinder(x,u,z,3.6,SEAT,(0,cs,-sn)))
            require(ring.cut(wings[i]).Volume()<1e-5,'incomplete screw bearing surface')
        for x,y in BOLTS:
            clear(bracket,world(cylinder(x,y,-20,3.3,50)),'joint bolt')
            for k in keepouts+[cam,usb]:
                clear(k,world(cylinder(x,y,-p['thick']-4,8,20)),'fastener clearance')
        angle=math.radians(c['yaw']+(180 if i==0 else 0))
        shift=c['shift'] - (32.5 if i else -32.5)
        rgb=(math.cos(angle)*shift+math.sin(angle)*c['radius'],math.sin(angle)*shift-math.cos(angle)*c['radius'],-c['drop'])
        direction=(-math.sin(angle)*cs, math.cos(angle)*cs,-sn)
        log.append(dict(side=label, rgb_xyz_mm=rgb, optical_axis=direction,
                        pitch_deg=c['pitch'], yaw_deg=c['yaw'],
                        usb_gap_mm=bracket.distance(usb),vent_keepout_gap_mm=min(bracket.distance(v) for v in (v1,v2))))
    hardware=cq.Compound.makeCompound(assembly+accessories)
    clearance=min(hardware.distance(o) for o in swept_fixture(p))
    require(clearance>0,'hub / rack swept envelope contact')
    return assembly, log, clearance


def verify_holes(assembly, p, checks):
    """Read back axes from exported cylindrical faces, independently of the cutters."""
    for part in assembly.Solids():
        axes=[]
        for face in part.Faces():
            if face.geomType() != 'CYLINDER':
                continue
            cylinder_surface=face._geomAdaptor().Cylinder()
            direction=cylinder_surface.Axis().Direction().Coord()
            if abs(direction[2]) < .999 and math.isclose(cylinder_surface.Radius(),M3/2,abs_tol=1e-6):
                axes.append((face.Center().toTuple(),direction))
        if not axes:
            continue
        require(len(axes)==2, 'camera bore pair not found')
        a,b=axes
        pair=math.dist(a[0],b[0])
        require(abs(pair-45)<1e-5, 'M3 pitch differs from 45 mm')
        side=0 if a[0][1]>0 else 1
        ref=checks[side]
        for _,axis in axes:
            require(math.dist(tuple(-v for v in axis),ref['optical_axis'])<1e-6,'M3 axis mismatch')
        mid=[(x+y)/2 for x,y in zip(a[0],b[0])]
        yaw=math.radians(p['cams'][side]['yaw']+(180 if not side else 0))
        sign=1 if side else -1
        right=(sign*math.cos(yaw),sign*math.sin(yaw),0)
        optical=[x+(DEPTH+SEAT/2)*n-32.5*r for x,n,r in zip(mid,ref['optical_axis'],right)]
        require(math.dist(optical, ref['rgb_xyz_mm'])<1e-5,'RGB origin mismatch')
        ref['step_hole_spacing_mm']=pair
        ref['step_rgb_error_mm']=math.dist(optical,ref['rgb_xyz_mm'])
    require(all('step_rgb_error_mm' in rec for rec in checks), 'missing camera attachment')


def build(path):
    p=json.loads(path.read_text())
    require(3<=p['thick']<=6 and 14<=p['adapter']<=26 and 27<=p['bore']<=35
            and 4<=p['hole']<=8 and 46<=p['pcd']<=56, 'Unsupported interface')
    require(p["version"]==1 and len(p['cams'])==2, "Expected two simulation cameras")
    for c in p["cams"]:
        require(0<c["pitch"]<70 and 0<c["usb"]<=40 and 50<c["radius"]<180 and
                30<c["drop"]<150 and abs(c["yaw"])<=36 and abs(c["shift"])<46,'Invalid camera pose')
    # Local camera right points along negative arm X on the inverted front camera.
    front=p['cams'][0]
    if front['lock']:
        # Recompute from intrinsics so legacy JSON and new exports agree without double flipping.
        fx,fy,cx,cy=((607.06641,606.63599,324.80930,242.53925) if p['swap']
                     else (604.57666,603.76514,324.49603,256.94839))
        dy=p['grip']-front['drop']
        off=math.atan((cy-240)/fy)
        front['pitch']=math.degrees(math.atan2(dy,front['radius'])-off)
        front['shift']=32.5+(cx-320)*math.hypot(dy,front['radius'])*math.cos(off)/fx
    front['shift']=-front['shift']
    names=['01_bridge','02_front_A','03_rear_B']
    pieces=[solid(plate(p),names[0])]+[solid(shoe(c,i),names[i+1]) for i,c in enumerate(p['cams'])]
    installed,checks,clearance=check_fit(p,pieces[0],pieces[1:])
    out=ROOT/path.stem
    out.mkdir(exist_ok=True)
    report=dict(source=path.name,checks=checks,swept_rigid_clearance_mm=clearance,parts={})
    assy=cq.Assembly(name='FR5_D435i')
    for name,part,mounted,color in zip(names,pieces,installed,['#294561','#10968C','#EF8937']):
        stl,step=out/(name+'.stl'),out/(name+'.step')
        part.exportStl(str(stl),tolerance=.025,angularTolerance=.09,relative=False)
        part.exportStep(str(step))
        solid(cq.importers.importStep(str(step)).val(),name)
        m=trimesh.load_mesh(stl)
        require(m.is_volume and m.body_count==1 and m.euler_number==2-2*(17 if name==names[0] else 6),
                f'{name}: check STL topology {m.is_volume}, {m.body_count}, {m.euler_number}')
        require(abs(m.volume/part.Volume()-1)<.002 and abs(m.bounds[0][2])<1e-5,name+' STL volume/bed')
        report['parts'][name]=dict(size_mm=m.extents.tolist(), volume_cm3=part.Volume()/1000,
                                  triangles=len(m.faces), watertight=m.is_watertight)
        assy.add(mounted,name=name,color=cq.Color(color))
    path_step=out/'assembly.step'
    assy.export(str(path_step))
    imported=cq.importers.importStep(str(path_step)).val()
    require(imported.isValid() and len(imported.Solids())==3,'assembly STEP readback')
    verify_holes(imported,p,checks)
    report['assembly_size_mm']=[getattr(imported.BoundingBox(),a+'len') for a in "xyz"]
    text=json.dumps(report,ensure_ascii=False,indent=2)
    (out/'checks.json').write_text(text+'\n')
    assets=ROOT.parent/'assets'
    viewer=(ROOT/'viewer.html.in').read_text()
    data=dict(cams=p['cams'],meshes=[b64encode((out/(n+'.stl')).read_bytes()).decode('ascii') for n in names])
    html=viewer.replace("/*THREE*/",(assets/'three.min.js').read_text()).replace(
        "/*DATA*/",json.dumps(data).replace('<',r'\u003c'))
    (out/'preview.html').write_text(html)
    print(text)


if __name__=='__main__':
    build(Path(sys.argv[1]).resolve() if len(sys.argv)>1 else SOURCE)
