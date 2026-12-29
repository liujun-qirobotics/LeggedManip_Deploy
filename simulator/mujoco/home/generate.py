"""Regenerate the self-contained MJCF and local textures. No runtime Python dependency."""
from pathlib import Path
import ast
import math
import re
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import gaussian_filter

ROOT = Path(__file__).resolve().parent
SOURCE = ROOT.parents[1] / 'scene/assets'
rng = np.random.default_rng(1205)
scene = ET.Element('mujocoinclude')
assets = ET.SubElement(scene, 'asset')
world = ET.SubElement(scene, 'worldbody')
contacts = ET.SubElement(scene, 'contact')


def fmt(v):
    if isinstance(v, (tuple, list, np.ndarray)):
        return ' '.join(fmt(x) for x in v)
    return f'{v:.7g}' if isinstance(v, (float, np.floating)) else str(v)


def add(parent, kind, **kw):
    return ET.SubElement(parent, kind, {k: fmt(v) for k, v in kw.items() if v is not None})


def mat(name, color, tex=None, repeat=None, spec=.06, emission=0):
    add(assets, 'material', name=name, rgba=(*color, 1), texture=tex,
        texrepeat=repeat, texuniform='true' if repeat else None,
        specular=spec, shininess=.28, emission=emission)


def texture(name, pixels):
    Image.fromarray(np.clip(pixels, 0, 255).astype('uint8')).save(ROOT / (name+'.png'))
    add(assets, 'texture', name=name, type='2d', file=name+'.png')


def noise(sigma):
    n = gaussian_filter(rng.normal(size=(512, 512)), sigma, mode='wrap')
    return n/n.std()


# Long fibres, knots, staggered plank ends and joints. Textures tile in metres.
y, x = np.indices((512, 512))
grain = noise((1, 20))*3 + noise((.3, 6))*4 + noise((9, 36))*5
grain += 4*np.sin(y*.8 + noise((12, 40))*2)
texture('walnut', [129, 78, 44]+grain[..., None])
planks = grain*.64 + rng.normal(0, 7, (8, 2))[y//64, (x+(y//64)*147) % 512//256]
planks[(y % 64 == 0) | ((x+(y//64)*147) % 256 == 0)] -= 48
texture('oak', [205, 166, 122]+planks[..., None])
weave = 220+noise(.5)*7+noise(6)*3+8*((x+y)%2)
texture('linen', np.repeat(weave[..., None], 3, axis=2))
texture('stone', [232, 229, 220]+(noise(2)*2+noise(12)*4-22*np.exp(-abs(noise(35))*18))[..., None])
# Ink wash landscape triptych, drawn on rice paper.
art = Image.new('RGB', (1024, 512), '#f3ead6')
pen = ImageDraw.Draw(art)
pen.ellipse((707, 65, 786, 144), fill='#c05c40')
for i, color in enumerate(['#c0c9c0','#97afa9','#73928d','#446767','#23484b']):
    ridge=np.interp(np.arange(1024),np.linspace(0,1023,28),rng.normal(0,12,28))
    ridge+=np.sin(np.linspace(0,10,1024)+i*1.7)*46
    ridge+=np.interp(np.arange(1024),np.linspace(0,1023,220),rng.normal(0,3,220))
    pen.polygon([(0,512)]+list(enumerate(185+i*71+ridge))+[(1023,512)],fill=color)
for i in range(4):
    u,v=290+i*39,110-i*10
    pen.line((u,v,u+9,v+4,u+18,v-3),fill='#385251',width=2)
texture('hills',np.asarray(art))
for name, rgb in {
 'plaster':(.95,.91,.83),'tea':(.42,.59,.54),'clay':(.74,.42,.28),'ivory':(.98,.94,.84),
 'charcoal':(.10,.12,.13),'ink':(.04,.065,.08),'jade':(.16,.42,.38),'blue':(.21,.33,.43),
 'leaf':(.17,.38,.19),'leaf2':(.36,.56,.24),'ceramic':(.82,.88,.82),'rust':(.77,.29,.14),
 'brass':(.85,.59,.24),'steel':(.65,.68,.68),'silver':(.79,.81,.79),'smoke':(.32,.35,.35),
 'darkwood':(.28,.145,.08),'coffee':(.22,.105,.06),'flax':(.73,.65,.52)
}.items():
    mat(name,rgb,spec=.35 if name in ('steel','silver','brass') else .055)
mat('window',(.69,.84,.91),emission=.38)
mat('paper',(1,.81,.49),emission=.46)
mat('wood',(1,1,1),'walnut',(.65,1.5))
mat('flooring',(1,1,1),'oak',(.47,.47))
mat('marble',(1,1,1),'stone',(.7,.7),.16)
mat('painting',(1,1,1),'hills')
for name,color in [('sand',(.98,.91,.79)),('moss',(.34,.56,.49)),('denim',(.32,.46,.57)),
                   ('ochre',(.97,.63,.28)),('cotton',(1,1,1)),('rose',(.87,.54,.42))]:
    mat(name,color,'linen',spec=.015)


def body(name,pos,angle=0,parent=world):
    return add(parent,'body',name=name,pos=pos,euler=(0,0,angle))


def geom(parent,kind,pos,size,material,group=5,**kw):
    if group==1:
        kw.update(contype=0,conaffinity=0,mass=0)
    return add(parent,'geom',type=kind,pos=pos,size=size,material=material,group=group,**kw)


def box(b,p,d,m,g=5,**kw):
    return geom(b,'box',p,np.array(d)/2,m,g,**kw)


def cyl(b,p,r,h,m,g=5,**kw):
    return geom(b,'cylinder',p,(r,h/2),m,g,**kw)


def rod(b,p,q,r,m,g=1,**kw):
    return geom(b,'capsule',None,r,m,g,fromto=(*p,*q),**kw)


def oval(b,p,d,m,rot=(0,0,0)):
    geom(b,'ellipsoid',p,d,m,1,euler=rot)


# A smooth, upholstered superellipsoid reused at different scales.
def cushion_mesh():
    pts, faces, uv = [], [], []
    def curve(v):
        return math.copysign(abs(v)**.32,v)
    for i in range(25):
        lat=(i/24-.5)*math.pi
        for j in range(49):
            a=j*math.pi/24
            pts.append((curve(math.cos(lat)*math.cos(a)),curve(math.cos(lat)*math.sin(a)),curve(math.sin(lat))))
            uv.append((j/48,i/24))
            if i and j:
                n=len(pts)-1
                faces.extend([(n-50,n-49,n),(n-50,n,n-1)])
    obj('cushion',pts,uv,faces)


def obj(name,pts,uv,faces):
    with (ROOT/(name+'.obj')).open('w') as out:
        for v in pts: print('v',fmt(v),file=out)
        for u,v in uv: print('vt',fmt((u,v)),file=out)
        for f in faces: print('f',*(f'{i+1}/{i+1}' for i in f),file=out)


cushion_mesh()
shapes={}
def pad(b,p,d,m,e=(0,0,0)):
    if d not in shapes:
        shapes[d]='padded_'+str(len(shapes))
        add(assets,'mesh',name=shapes[d],file='cushion.obj',scale=np.array(d)/2)
    geom(b,'mesh',p,None,m,5,mesh=shapes[d],euler=e)


geom(world,'plane',(0,0,0),(0,0,.05),'flooring',name='floor',friction=(1.5,.5,.5))
# X points from the lounge to the bedrooms. Door openings are 1.60 m before trim.
def wall(name,x,y,w,h,material='plaster'):
    box(world,(x,y,1.45),(w,h,2.9),material,4,name='wall_'+name)


wall('west',-3.8,0,.18,13.78)
wall('east',14.6,0,.18,13.78)
wall('north',5.4,6.8,18.4,.18)
wall('south',5.4,-6.8,18.4,.18)
wall('bed_divider',10.1,0,9.0,.16)
wall('centre',5.6,0,.18,2.6,'tea')
for side in (-1,1):
    wall('wing_'+str(side),5.6,side*4.85,.18,3.9)


def door(label,origin,angle=0):
    # A local +Y leaf swings into the bedroom through -Z rotation.
    frame=body(label+"_frame",origin,angle)
    y=0
    hinge=y-.73
    for i,dy in enumerate((-.77,.77)):
        jamb=body(label+'_jamb'+str(i),(0,y+dy,0),parent=frame)
        box(jamb,(0,0,1.1),(.24,.06,2.2),'wood')
    box(frame,(0,y,2.55),(.18,1.6,.7),'plaster')
    box(frame,(0,y,2.19),(.24,1.6,.085),'wood')
    # Joint coordinate zero is closed. The MJCF reference starts almost fully open.
    ref=-1.51
    leaf=body(label+'_leaf',(0,hinge,0),ref,frame)
    add(leaf,'joint',name=label+'_hinge',type='hinge',axis=(0,0,1),range=(-1.57,0),
        ref=ref,damping=1,frictionloss=.15)
    box(leaf,(0,.72,1.065),(.058,1.44,2.09),'wood',mass=12,name=label+'_panel')
    for side_ in (-1,1):
        for z,h in [(.51,.73),(1.5,.99)]:
            box(leaf,(side_*.032,.72,z),(.007,1.17,h),'darkwood',1)
            box(leaf,(side_*.037,.72,z),(.005,1.12,h-.05),'wood',1)
        box(leaf,(side_*.044,1.29,.65),(.016,.075,.21),'brass',1)
    # Paired handles with a spring-loaded spindle, no latch.
    lever=body(label+'_handle',(0,1.29,.65),parent=leaf)
    lever.set('gravcomp','1')
    add(lever,'joint',name=label+'_handle_hinge',type='hinge',axis=(1,0,0),range=(0,.785398),
        stiffness=.15,springref=0,damping=.03,frictionloss=.005,armature=.002)
    for s in (-1,1):
        rod(lever,(s*.035,0,0),(s*.115,0,0),.015,'brass',5,mass=.05)
        rod(lever,(s*.115,0,0),(s*.115,-.17,0),.016,'brass',5,mass=.05)
    add(contacts,'exclude',body1=label+'_jamb0',body2=label+'_leaf')


door('master',(5.6,2.1,0))
door('guest',(5.6,-2.1,0))


def table(b,x,y,w,l,h,top='wood'):
    box(b,(x,y,h-.035),(w,l,.07),top)
    for a in (-1,1):
        for c in (-1,1):
            rod(b,(x+a*(w/2-.07),y+c*(l/2-.07),.035),
                (x+a*(w/2-.12),y+c*(l/2-.12),h-.075),.035,'darkwood',5)


def cabinet(name,x,y,w,h,n,angle=0):
    b=body(name,(x,y,0),angle)
    box(b,(0,0,.055),(.43,w-.1,.11),'darkwood')
    box(b,(0,0,(h+.1)/2),(.54,w,h-.1),'wood')
    for i in range(n):
        v=(i+.5)*w/n-w/2
        box(b,(-.28,v,(h+.1)/2),(.025,w/n-.012,h-.135),'wood',1)
        box(b,(-.304,v,h*.66),(.022,.14,.015),'brass',1)
    box(b,(0,0,h),(.58,w+.04,.04),'wood')
    return b


def plant(name,x,y,z=0,s=1):
    b=body(name,(x,y,z))
    cyl(b,(0,0,.18*s),.19*s,.36*s,'ceramic')
    cyl(b,(0,0,.36*s),.20*s,.04*s,'ivory',1)
    cyl(b,(0,0,.382*s),.18*s,.01*s,'coffee',1)
    for i in range(15):
        a=2.4*i
        u,v=math.cos(a),math.sin(a)
        r=(.19+.08*math.cos(i))*s
        tip=(r*u,r*v,(.62+i*.043)*s)
        rod(b,(0,0,.35*s),tip,.009*s,'leaf')
        oval(b,tip,(.09*s,.026*s,.24*s),'leaf' if i%3 else 'leaf2',(0,.7+.15*math.sin(i),a))


def lantern(name,x,y,z=2.18):
    b=body(name,(x,y,z))
    rod(b,(0,0,.22),(0,0,2.9-z),.012,'charcoal')
    oval(b,(0,0,0),(.29,.29,.26),'paper')
    for i in range(-3,4):
        cyl(b,(0,0,i*.065),.292*math.sqrt(1-(i/4)**2),.009,'flax',1)
    for v in [-.255,.255]: cyl(b,(0,0,v),.104,.04,'darkwood',1)
    cyl(b,(0,0,-.36),.014,.19,'rust',1)


def window(name,x,y,angle):
    # Local +Y is the outside of the room.
    b=body(name,(x,y,0),angle)
    box(b,(0,0,1.65),(3.35,.055,1.78),'window',1)
    for i in range(-4,5):
        box(b,(i*.415,-.047,1.65),(.035,.04,1.82),'wood',1)
    for z in (.75,1.07,2.20,2.55):
        box(b,(0,-.055,z),(3.38,.05,.046),'wood',1)
    box(b,(0,-.085,.735),(3.6,.24,.065),'marble')
    rod(b,(-2.25,-.12,2.7),(2.25,-.12,2.7),.023,'brass')
    for side in (-1,1):
        for i in range(7):
            cyl(b,(side*(1.47+i*.099),-.153+.033*(i%2),1.39),.077,2.55,
                'sand' if i%2 else 'flax',1)


window('lounge_window',1.45,6.66,0)
window('master_window',10.1,6.66,0)
window('guest_window',10.1,-6.66,math.pi)
window('dining_window',-3.66,-2.5,math.pi/2)

# Entry focal point: a landscape in a walnut frame over an altar console.
# A textured upright quad faces -X. MJCF uses a thin backing for mass properties.
def artwork(b,x,y,z,w,h):
    box(b,(x,y,z),(.06,w+.14,h+.14),'darkwood',1)
    box(b,(x-.035,y,z),(.02,w+.06,h+.06),'brass',1)
    name='scroll_'+str(round(w*100))
    if assets.find(f"mesh[@name='{name}']") is None:
        # Front face normal points along -X. Explicit UVs keep the art upright.
        pts=[(u,v,t) for u in (-1,1) for v,t in [(1,-1),(-1,-1),(-1,1),(1,1)]]
        obj(name,pts,[(0,0),(1,0),(1,1),(0,1)]*2,[(0,1,2),(0,2,3),(4,6,5),(4,7,6),
            (0,4,5),(0,5,1),(1,5,6),(1,6,2),(2,6,7),(2,7,3),(3,7,4),(3,4,0)])
        add(assets,'mesh',name=name,file=name+'.obj',scale=(.01,w/2,h/2))
    geom(b,'mesh',(x-.06,y,z),None,'painting',1,mesh=name)


cabinet('entry_console',5.17,0,2.05,.73,4)
artwork(world,5.45,0,1.68,1.84,.92)
for s in (-1,1):
    for j in range(5):
        box(world,(5.465,s*(1.035+j*.047),1.5),(.075,.029,2.72),'wood',1)
    lantern('foyer_lamp_'+str(s),4.95,s*1.04,2.38)
plant('bonsai',5.05,.62,.76,.36)
for j,m in enumerate(['jade','ceramic','rust']):
    oval(world,(5.08,-.65+.19*j,.9),(.08,.08,.15),m)
    cyl(world,(5.08,-.65+.19*j,1.035),.038,.10,m,1)

# Lounge with a sectional sofa, framed rug, stone coffee table and tea service.
sofa=body('sofa',(-.05,4.24,0))
box(sofa,(0,0,.16),(1.04,3.52,.23),'wood')
for i in (-1,0,1):
    pad(sofa,(.09,1.025*i,.36),(.92,1.01,.246),'sand')
    pad(sofa,(-.37,1.025*i,.68),(.32,1.01,.88),'sand',(0,-.16,0))
for i in (-1,1):
    pad(sofa,(.02,1.66*i,.49),(1.08,.26,.64),'sand')
    pad(sofa,(-.04,1.22*i,.715),(.24,.55,.51),'ochre' if i>0 else 'moss',(.21*i,-.31,.22*i))
box(sofa,(1.,1.035,.17),(.96,1.02,.26),'wood')
pad(sofa,(1.,1.035,.36),(.96,1.02,.245),'sand')
for i,material in enumerate(['denim','sand','denim','sand']):
    box(world,(1.68,4.22,.001+i*.0006),(3.78-i*.108,3.84-i*.108,.001),material,1)
for i in range(-3,4):
    for j in (-1,1):
        box(world,(1.68+i*.43,4.22+j*1.53,.0036),(.12,.12,.001),'flax',1,euler=(0,0,.785))
tea=body('tea_table',(1.87,3.83,0))
table(tea,0,0,.88,1.64,.44,'marble')
box(tea,(0,0,.18),(.73,1.46,.045),'wood')
box(tea,(0,0,.463),(.45,.64,.043),'wood')
oval(tea,(0,.1,.55),(.102,.102,.082),'coffee')
cyl(tea,(0,.1,.63),.065,.02,'coffee',1)
rod(tea,(0,.16,.54),(0,.27,.61),.022,'coffee')
for x in [-.14,0,.14]:
    cyl(tea,(x,-.17,.513),.043,.06,'ceramic',1)
    cyl(tea,(x,-.17,.544),.035,.002,'coffee',1)
cabinet('tv_console',5.19,4.74,3.1,.48,6)
box(world,(5.445,4.74,1.47),(.084,2.29,1.33),'charcoal')
box(world,(5.397,4.74,1.47),(.015,2.24,1.27),'ink',1)
box(world,(5.11,4.74,.555),(.11,1.38,.096),'charcoal')
for i in range(18):
    box(world,(5.47,3.14+i*.038,1.45),(.07,.022,2.84),'wood',1)
plant('ficus',4.34,6.12)
plant('palm',-.92,6.03,s=1.28)
lantern('lounge_lamp',1.8,4.22,2.47)

# Fixed, open-top bin next to the armrest. Ring segments leave a real cavity
# for later placement. They are both collision and lidar geometry.
bin_body=body('TrashBin_01',(.90,2.18,0))
cyl(bin_body,(0,0,.022),.176,.044,'charcoal')
cyl(bin_body,(0,0,.048),.16,.012,'smoke')
for i in range(24):
    a=i*math.pi/12
    u,v=math.cos(a),math.sin(a)
    box(bin_body,(.168*u,.168*v,.1615),(.016,.045,.263),'jade',euler=(0,0,a))
    box(bin_body,(.169*u,.169*v,.288),(.025,.046,.024),'steel',euler=(0,0,a))
    box(bin_body,(.177*u,.177*v,.094),(.005,.047,.013),'brass',1,euler=(0,0,a))


# Family dining area with a revolving glass tray, bowls and chopsticks.
dining=body('dining',(0,-3.65,0))
cyl(dining,(0,0,.08),.44,.14,'darkwood')
cyl(dining,(0,0,.405),.215,.65,'wood')
cyl(dining,(0,0,.755),.82,.09,'wood')
cyl(dining,(0,0,.805),.78,.018,'marble')
cyl(dining,(0,0,.84),.425,.042,'jade')
for i in range(6):
    angle=i*math.pi/3
    u,v=math.cos(angle),math.sin(angle)
    chair=body('chair_'+str(i),(1.10*u,1.10*v,0),angle,dining)
    table(chair,0,0,.42,.43,.435)
    pad(chair,(0,0,.47),(.40,.40,.085),'moss')
    for y in (-.18,.18):
        rod(chair,(.17,y,.43),(.21,y,.88),.023,'wood',5)
    pad(chair,(.20,0,.78),(.08,.45,.225),'wood')
    setting=body('setting_'+str(i),(.61*u,.61*v,.82),angle,dining)
    cyl(setting,(0,0,0),.132,.015,'ivory',1)
    cyl(setting,(0,0,.05),.076,.076,'ceramic',1)
    cyl(setting,(0,0,.091),.062,.004,'blue',1)
    for y in (.164,.18):rod(setting,(-.105,y,.01),(.105,y,.01),.005,'coffee')
plant('table_green',0,-3.65,.865,.34)
lantern('dining_lamp',0,-3.65,2.16)
# Kitchen facing the dining room.
k=body('kitchen',(3.56,-6.33,0))
box(k,(0,0,.43),(3.65,.68,.86),'wood')
box(k,(0,.02,.894),(3.78,.75,.072),'marble')
box(k,(0,-.344,1.28),(3.72,.044,.76),'marble',1)
for i in range(7):
    x=(i-3)*.51
    box(k,(x,.35,.463),(.493,.03,.751),'tea',1)
    box(k,(x,.38,.73),(.23,.022,.019),'brass',1)
    if i not in [4,5]:
        box(k,(x,-.126,2.05),(.50,.43,.88),'ivory')
        box(k,(x,.104,1.7),(.15,.02,.018),'brass',1)
box(k,(.755,-.05,1.8),(1.0,.56,.17),'smoke')
box(k,(.755,-.14,2.2),(.46,.38,.78),'steel')
box(k,(.755,0,.95),(.91,.57,.039),'ink')
for x in (.55,.96):
    cyl(k,(x,0,.982),.155,.035,'charcoal',1)
    cyl(k,(x,0,1.006),.126,.014,'smoke',1)
box(k,(-.87,0,.937),(.78,.45,.018),'steel',1)
box(k,(-.87,0,.948),(.69,.37,.01),'smoke',1)
rod(k,(-.87,-.21,.94),(-.87,-.21,1.3),.02,'steel')
rod(k,(-.87,-.21,1.3),(-.87,.02,1.3),.02,'steel')
fridge=body('fridge',(5.04,-4.76,0))
box(fridge,(0,0,.98),(.79,1.09,1.95),'smoke')
for j in [-1,1]:
    box(fridge,(-.43,j*.267,1.24),(.095,.52,1.394),'silver')
    box(fridge,(-.51,j*.053,1.19),(.05,.025,.72),'smoke',1)
box(fridge,(-.43,0,.286),(.092,1.06,.47),'steel')
box(fridge,(-.482,.28,1.54),(.013,.204,.24),'ink',1)
for i in range(3):box(fridge,(-.49,.28,1.58-i*.04),(.008,.102,.012),'window',1)
plant('kitchen_plant',4.95,-3.39,s=.85)


def bedroom(label,side,cover):
    y=3.58*side
    b=body(label+'_bed',(13.07,y,0))
    box(b,(0,0,.2),(2.48,2.19,.37),'wood')
    box(b,(1.26,0,.74),(.16,2.46,1.46),'wood')
    for i in (-1,1):
        pad(b,(1.13,i*.549,.99),(.16,1.08,.72),cover)
        pad(b,(.81,i*.52,.79),(.55,.94,.224),'cotton',(0,.15,0))
        night=cabinet(label+'_night_'+str(i),13.92,y+i*1.67,.65,.61,1)
        cyl(night,(0,0,.665),.145,.046,'brass',1)
        cyl(night,(0,0,.83),.039,.32,'brass',1)
        cyl(night,(0,0,1.08),.177,.265,'paper',1)
    pad(b,(0,0,.497),(2.43,2.16,.29),'cotton')
    pad(b,(-.35,0,.635),(1.82,2.27,.18),cover)
    pad(b,(.47,0,.712),(.24,2.22,.085),'sand')
    pad(b,(-.88,0,.73),(.49,2.29,.065),'ochre' if side>0 else 'rose')
    artwork(world,14.44,y,2.04,1.66,.81)
    cabinet(label+'_wardrobe',6.08,side*4.88,3.32,2.55,6,math.pi)
    desk=body(label+'_desk',(10.75,side*.53,0))
    table(desk,0,0,2.32,.8,.79)
    for j in range(8):
        box(desk,(-.88+j*.065,0,.80+.13+j%3*.02),(.056,.32,.26+j%3*.04),
            ['rust','jade','ivory','denim'][j%4],1)
    box(desk,(.16,0,.94),(.052,.04,.28),'smoke')
    box(desk,(.16,0,1.21),(.77,.052,.45),'charcoal')
    box(desk,(.16,side*.03,1.21),(.73,.014,.408),'ink',1)
    cyl(world,(10.87,side*1.26,.24),.224,.47,'wood')
    cyl(world,(10.87,side*1.26,.51),.24,.09,cover)
    plant(label+'_green',13.78,side*6.16,s=.88)
    lantern(label+'_lamp',10.1,side*3.68,2.46)


bedroom('master',1,'moss')
bedroom('guest',-1,'denim')
cabinet('entry_shoes',-3.27,1.93,3.34,1.1,6,math.pi)
plant('entry_green',-3.02,-.48,s=1.35)
# Timber grille at the entry and a row of porcelain storage jars.
for i in range(17):
    box(world,(-3.61,.36+i*.196,1.94),(.12,.051,1.62),'wood',1)
for i in range(4):
    cyl(world,(-3.25,.7+i*.29,1.28),.104,.31,'ceramic',1)
    cyl(world,(-3.25,.7+i*.29,1.45),.096,.028,'darkwood',1)


def field(text,key):
    value=re.search(re.escape(key)+r' = (.+)',text).group(1)
    return ast.literal_eval(value.split(']')[0]+']' if value.startswith('[') else value)


def task_object(name,kind,pos,scale,yaw):
    # Keep the original USD surface and UVs. Only the main skin needs a mesh.
    data=(SOURCE/(kind+'.usda')).read_text()
    skin=data.split('def Mesh "',1)[1].split('def Mesh "',1)[0]
    vertices=field(skin,'points')
    uv=field(skin,'primvars:st')
    indices=field(skin,'faceVertexIndices')
    faces=[]
    k=0
    for n in field(skin,'faceVertexCounts'):
        for i in range(1,n-1):
            faces.append((indices[k],indices[k+i],indices[k+i+1]))
        k+=n
    obj(kind,vertices,uv,faces)
    add(assets,'mesh',name=kind,file=kind+'.obj',scale=(scale,)*3)
    add(assets,'texture',name=kind,type='2d',file='../../scene/assets/'+kind+'.png')
    mat(kind,(1,1,1),kind,spec=.22)
    b=body(name,pos,yaw,parent=world)
    add(b,'freejoint',name=name+'_free')
    geom(b,'mesh',None,None,kind,1,mesh=kind)
    # Small collision proxies are internal, leaving the textured skin visible.
    def proxy(t,pos,size,mass,friction=(.9,.001,.0001),**kw):
        geom(b,t,pos,size,None,5,rgba=(0,0,0,0),mass=mass,condim=4,
             friction=friction,**kw)
    if kind=='apple':
        proxy('sphere',(0,0,0),.065*scale,.05,friction=(1.3,.005,.0001))
        rod(b,(0,0,.041*scale),(.008*scale,0,.086*scale),.0017,'coffee')
        oval(b,(.009,0,.032),(.009,.004,.0015),'leaf',(0,.4,0))
    elif kind=='banana':
        pieces=data.split('def Capsule "')[1:]
        for item in pieces:
            # USD uses an X-axis capsule. Rotate MuJoCo's local Z into X first.
            w,x,y,z=field(item,'xformOp:orient')
            rotation=np.array((w-y,x-z,w+y,z+x))/math.sqrt(2)
            proxy('capsule',np.array(field(item,'xformOp:translate'))*scale,
                  (field(item,'radius')*scale,field(item,'height')*scale/2),
                  .045/len(pieces),friction=(1.3,.005,.0001),quat=rotation)
    else:
        proxy('cylinder',(0,0,0),(.032*scale,.06*scale),.06)
        for s in [-1,1]:
            cyl(b,(0,0,s*.054*scale),.031*scale,.008*scale,'steel',1)
            cyl(b,(0,0,s*.059*scale),.029*scale,.003*scale,'silver',1)
        oval(b,(.009,0,.061*scale),(.008,.005,.0007),'ink')
        box(b,(-.002,0,.062*scale),(.012,.007,.001),'steel',1)


ET.indent(scene)
ET.ElementTree(scene).write(ROOT/'interior.xml',encoding='unicode')

# Keep movable props in a separate file. Mapping must not include these bodies.
scene=ET.Element('mujocoinclude')
assets=ET.SubElement(scene,'asset')
world=ET.SubElement(scene,'worldbody')
task_object('Apple_01','apple',(2.55,.64,.032),.4,.3)
task_object('Banana_01','banana',(8.42,3.27,.024),.76,.7)
task_object('Can_01','can',(8.41,-3.18,.052),.8,-1.5)
ET.indent(scene)
ET.ElementTree(scene).write(ROOT/'objects.xml',encoding='unicode')
