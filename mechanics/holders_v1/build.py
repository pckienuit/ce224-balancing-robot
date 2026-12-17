"""Prototype CE224. Run: uv run --with manifold3d --with trimesh --with matplotlib python mechanics/holders_v1/build.py
All electronics are assumed bounding envelopes, NOT manufacturer CAD. Units mm.
"""
from pathlib import Path
import sys,json,zipfile,xml.etree.ElementTree as ET
import numpy as np
import trimesh
from manifold3d import Manifold as M
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parent))
from build_frame import bracket
(ROOT/'print').mkdir(parents=True,exist_ok=True)
(ROOT/'view').mkdir(exist_ok=True)

def box(w,d,h,x=0,y=0,z=0):
    return M.cube([w,d,h]).translate([x-w/2,y-d/2,z])
def hole(r,h,x=0,y=0,z=0):
    return M.cylinder(h,r,r,circular_segments=24).translate([x,y,z])
def mesh(m):
    a=m.to_mesh();return trimesh.Trimesh(np.asarray(a.vert_properties)[:,:3],np.asarray(a.tri_verts),process=True)
parts=[];checks=[];print_manifest=[]
def add(name,m,color,level,kind='proxy'):
    parts.append(dict(name=name,m=m,color=color,level=level,kind=kind))
def export(name,m,qty):
    t=mesh(m)
    assert t.is_watertight and t.is_winding_consistent and t.volume>0,name
    assert len(m.decompose())==1,name+' disconnected'
    assert t.bounds[0,2]>=-0.001,name+' below bed'
    t.export(ROOT/'print'/f'{name}.stl')
    checks.append(dict(name=name,watertight=True,connected_parts=1,dimensions_mm=t.extents.tolist(),volume_mm3=t.volume))
    print_manifest.append(dict(file=f'print/{name}.stl',quantity=qty))
# Revised square-ish platform: same X grid, deeper Y; do not mix old plate.
p=box(140,130,3)
for x in range(-65,66,10):
    for y in range(-60,61,10):p-=hole(1.7,5,x,y,-1)
export('plate_140x130',p,3)
for level,z in enumerate([0,48,103]):add(f'Plate {level+1}',p.translate([0,0,z]),'#d7dde3',level,'print')
# Posts fit grid at corners, motor clear; contacts only at plate faces.
for level,(z,h) in enumerate([(3,45),(51,52)]):
    for x in [-65,65]:
        for y in [-60,60]:add('M3 post',hole(3,h,x,y,z)-hole(1.7,h+2,x,y,z-1),'#c9a35e',level,'hardware')
# Existing corrected brackets, mounted at x edges; motor inward.
b=bracket();export('motor_bracket',b,2)
for side in [-1,1]:
    angle=90 if side==1 else -90
    bm=b.rotate([0,0,angle]).translate([side*70,0,3]);add('Motor bracket',bm,'#578db0',0,'print')
    # Cylinders along X. Axis at 21 mm. Body behind face x=+-67 toward centre.
    def axle(r,length,start):return hole(r,length).rotate([0,side*90,0]).translate([side*start,0,21])
    gear=axle(12.5,19,48);body=axle(12,31,17);enc=axle(11,8.7,8.3)
    add('GA25 gearbox',gear,'#b8b8b5',0);add('GA25 motor',body,'#999d9c',0);add('Encoder',enc,'#235b49',0)
    add('Shaft',axle(2,12.1,67),'#aaaeb4',0,'hardware')
    hub=axle(6,18,73)-axle(2.1,20,72);add('Metal hex hub envelope',hub,'#ba9450',0,'hardware')
    wheel=axle(32.5,27,77)-axle(6.1,29,76);add('Wheel 65 mm',wheel,'#333a42',0)
# Adjustable cradle: raised bottom, four bolt bores on the plate grid, peripheral ledges.
# Clamp/strap retention remains manual; avoid routing ties over parts/antenna.
def carrier(w,d):
    out=box(w+8,d+8,2,z=3)
    # Underside feet and screw locations: local multiples of 10.
    dx=max(10,int((w/2-5)//10)*10);dy=max(10,int((d/2-5)//10)*10)
    for x in [-dx,dx]:
        for y in [-dy,dy]:out+=box(7,7,3,x,y)
    # Narrow ledges support PCB edges; 8 mm underside clearance above base.
    for x in [-w/2-0.5,w/2+0.5]:
        out+=box(3,d,8,x,0,5)
        out+=box(2,d+4,3,x+(-1 if x<0 else 1),0,13)
    # Four elongated tie passages outside PCB width, through base.
    for x in [-w/2-2.2,w/2+2.2]:
        for y in [-d/4,d/4]:out-=box(1.8,7,5,x,y,2)
    for x in [-dx,dx]:
        for y in [-dy,dy]:out-=hole(1.7,7,x,y,-1)
    return out,[(x,y) for x in [-dx,dx] for y in [-dy,dy]]
# Assumed board sizes, not measurements. All X placement centres on grid 5 mod10.
items=[
 ('drv_left',23,18,-35,40,3,0,'#b23839'),
 ('drv_right',23,18,35,40,3,0,'#b23839'),
 ('buck',43,22,-25,-40,3,0,'#245f99'),
 ('battery_cradle',65,80,-25,0,51,1,'#91604d'),
 ('bms',42,60,45,0,51,1,'#277d72'),
 ('stm32f407',66,97,-25,0,106,2,'#236da2'),
 ('esp32',28,52,45,30,106,2,'#28333c'),
 ('imu',25,20,45,-30,106,2,'#8d58a0')]
assumptions=[]
for name,w,d,x,y,z,lev,color in items:
    c,bolts=carrier(w,d);export(name,c,1);add(name+' holder',c.translate([x,y,z]),'#5c91b4',lev,'print')
    for bx,by in bolts:
        assert (x+bx+65)%10==0 and (y+by+60)%10==0
        assert abs(x+bx)<=65 and abs(y+by)<=60
    assumptions.append(dict(name=name,envelope_mm=[w,d],centre_mm=[x,y,z],board_support_z=z+13,measured=False,attachment_holes_xy=[[x+bx,y+by] for bx,by in bolts]))
    if name=='battery_cradle':
        # Insulating battery holder with three cell envelopes; not electrical schematic.
        shell=box(w,d,2,x,y,z+13)
        add('3S battery holder proxy',shell,'#4b4b4b',lev)
        for cx in [-21,0,21]:
            cell=hole(9,65).rotate([90,0,0]).translate([x+cx,y+32.5,z+24])
            add('18650 cell proxy',cell,'#8cab60',lev)
    else:
        pcb=box(w,d,1.6,x,y,z+13);add(name+' PCB proxy',pcb,color,lev)
        if name=='stm32f407':
            add('MCU envelope',box(12,12,2,x,y,z+14.6),'#22262b',lev)
            for yy in [-d/2+5,d/2-5]:add('USB envelope',box(8,9,5,x,y+yy,z+14.6),'#a9b2b8',lev)
            for xx in [-w/2+5,w/2-5]:add('Header envelope',box(5,60,8,x+xx,y,z+14.6),'#24272b',lev)
        elif name=='esp32':
            add('ESP module envelope',box(18,25,3,x,y-6,z+14.6),'#a8afb0',lev)
            add('Antenna envelope',box(18,8,0.3,x,y+20,z+14.6),'#d4aa52',lev)
        else:add(name+' component envelope',box(w*0.5,d*0.5,5,x,y,z+14.6),'#444b50',lev)
# Exhaustive intersection check. Intended solid interfaces touch, not overlap.
collisions=[]
for i,a in enumerate(parts):
    am=mesh(a['m'])
    for bpart in parts[i+1:]:
        bm=mesh(bpart['m'])
        if np.all(np.minimum(am.bounds[1],bm.bounds[1])-np.maximum(am.bounds[0],bm.bounds[0])>0.01):
            inter=a['m']^bpart['m'];v=inter.volume()
            if v>0.05:collisions.append([a['name'],bpart['name'],round(v,3)])
# Some connector proxies intentionally join PCB; geometry intersections still surfaced.
(ROOT/'checks.json').write_text(json.dumps(dict(mesh_tests=checks,intersections=collisions),indent=2))
(ROOT/'manifest.json').write_text(json.dumps(dict(status='PROTOTYPE - FIT NOT MEASURED',units='mm',print_parts=print_manifest,assumptions=assumptions),indent=2))
# Portable 3MF core archive, each object retains assembly coordinates; no printer profile.
ns='http://schemas.microsoft.com/3dmanufacturing/core/2015/02';ET.register_namespace('',ns)
def e(tag,**kw):return ET.Element('{'+ns+'}'+tag,kw)
root=e('model',unit='millimeter');res=e('resources');root.append(res);build=e('build');root.append(build)
materials=e('basematerials',id='1');res.append(materials)
for idx,a in enumerate(parts):
    materials.append(e('base',name=a['name'],displaycolor=a['color'].upper()+'FF'))
    o=e('object',id=str(idx+2),type='model',name=a['name'],pid='1',pindex=str(idx));res.append(o)
    me=e('mesh');o.append(me);vs=e('vertices');ts=e('triangles');me.extend([vs,ts]);t=mesh(a['m'])
    for v in t.vertices:vs.append(e('vertex',x=str(v[0]),y=str(v[1]),z=str(v[2])))
    for f in t.faces:ts.append(e('triangle',v1=str(f[0]),v2=str(f[1]),v3=str(f[2])))
assembly=e('object',id=str(len(parts)+2),type='model',name='CE224 VIEW ONLY - NOT FOR PRINTING')
components=e('components');assembly.append(components);res.append(assembly)
for idx in range(len(parts)):components.append(e('component',objectid=str(idx+2)))
build.append(e('item',objectid=str(len(parts)+2)))
with zipfile.ZipFile(ROOT/'view'/'robot_VIEW_ONLY.3mf','w',zipfile.ZIP_DEFLATED) as zf:
    zf.writestr('[Content_Types].xml','<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
    zf.writestr('_rels/.rels','<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
    zf.writestr('3D/3dmodel.model',ET.tostring(root,encoding='utf-8',xml_declaration=True))
trimesh.util.concatenate([mesh(a['m']) for a in parts]).export(ROOT/'view'/'robot_VIEW_ONLY.stl')
for explode in [False,True]:
    fig=plt.figure(figsize=(11,9));ax=fig.add_subplot(111,projection='3d')
    for a in parts:
        t=mesh(a['m']);v=t.vertices.copy();v[:,2]+=a['level']*55 if explode else 0
        ax.add_collection3d(Poly3DCollection(v[t.faces],facecolors=a['color'],edgecolors='none',alpha=1))
    ax.set(xlim=(-112,112),ylim=(-75,75),zlim=(-12,270 if explode else 150),xlabel='X (mm)',ylabel='Y (mm)',zlabel='Z (mm)')
    ax.set_box_aspect((224,150,282 if explode else 162));ax.view_init(elev=24,azim=-55)
    ax.set_title('CE224 | PROTOTYPE - NOT FIT TESTED\n'+('Exploded view' if explode else 'Assembly preview: component envelopes, not simulation'))
    fig.tight_layout();fig.savefig(ROOT/'view'/('exploded.png' if explode else 'assembly.png'),dpi=150);plt.close(fig)
print(json.dumps(dict(printable_types=len(checks),assembly_objects=len(parts),intersections=collisions),indent=2))
