"""Parametric De'Longhi ECAM23.420.SB exterior for the Wuji workcell.

Millimetres in the construction functions. Keep the recorded machine datum
on the table. The revised tray lip extends 14 mm towards the operator. No proprietary mesh, decals or image maps.
Requires OpenUSD and build_coffee.py from this directory.
"""
from math import cos, sin, pi, radians, sqrt
from pxr import Gf, Usd, UsdGeom, UsdPhysics
import build_coffee as g
from build_coffee import box, group, lathe, rings, mesh

MAT = {
    'Pearl': ('c3c5c6', .33, .46), 'SatinSilver': ('aeafb2', .29, .53),
    'Frame': ('d4d5d6', .25, .52), 'Mirror': ('e1e2e4', .125, .91),
    'Inox': ('c4c6c8', .19, .83), 'TraySteel': ('bebec1', .18, .84),
    'Trim': ('28292c', .35, .10), 'Edge': ('3b3c40', .27, .26),
    'Graphite': ('202023', .42, .05), 'Black': ('161619', .29, .08),
    'LCD': ('101317', .24, .07), 'Display': ('161c23', .31, .14),
    'Hole': ('090a0b', .63, 0), 'Ivory': ('efefec', .34, .04),
    'Tank': ('545459', .24, .39), 'Letters': ('545456', .32, .15),
}
FRONT = (90, 0, 0)
TRAY_FRONT = -14.
TRAY_BACK = 120.
TRAY_BOW = 14.6
# Height and depth of the facade, from the grate up to the console.
FACADE = [(27.4,116),(29,115),(43,109),(66,102),(88,96),(109,92.8),
          (114,92.4),(133,90.6),(156,88.9),(181,88.3),(209,88),(212.5,88.3)]


def panel(path, xyz, width, height, depth, mat, radius=1):
    box(path, xyz, (width, height, depth), mat, radius, FRONT)


def loop(xmin, xmax, ymin, ymax, radius, n=6):
    r = min(radius, (xmax-xmin)*.4999, (ymax-ymin)*.4999)
    result = []
    for i, (x, y) in enumerate(((xmax-r, ymax-r), (xmin+r, ymax-r),
                                (xmin+r, ymin+r), (xmax-r, ymin+r))):
        for j in range(n+1):
            t = (i + j/n)*pi/2
            result.append((x+r*cos(t), y+r*sin(t)))
    return result


def loft(path, sections, material, radius=3):
    # Each section specifies z, left, right, front and back.
    rings(path, [[(x,y,z) for x,y in loop(l,r,f,b,radius)]
                 for z,l,r,f,b in sections], material, (0,0,0))


def ellipse(path, xyz, rx, ry, depth, mat, angles=None):
    rings(path, [[(rx*cos(i*pi/24),ry*sin(i*pi/24),z) for i in range(48)]
                 for z in (-depth*.5,depth*.5)], mat, xyz, angles)


def arc(x,y,r,start=0,end=360,steps=36):
    return [(x+r*cos(t),y+r*sin(t)) for i in range(steps+1)
            for t in [radians(start+(end-start)*i/steps)]]


def ink(path, strokes, width, mat='Ivory', wrap=None):
    # Ribbon printing in local X/Z on the front face at Y=0.
    points, faces = [], []
    for stroke in strokes:
        for (x,z),(u,v) in zip(stroke,stroke[1:]):
            a,b = u-x, v-z
            length = sqrt(a*a+b*b)
            if length < .0001:
                continue
            dx,dz = .5*width*a/length, .5*width*b/length
            p = len(points)
            for h,k in [(x+dz-.28*dx,z-dx-.28*dz),(u+dz+.28*dx,v-dx+.28*dz),
                        (u-dz+.28*dx,v+dx+.28*dz),(x-dz-.28*dx,z+dx-.28*dz)]:
                points.append(wrap(h,k) if wrap else (h,0,k))
            faces.append((p,p+1,p+2,p+3))
    return mesh(path,points,faces,mat)


# Hand-drawn stroke alphabet used for the front badge and steam markings.
FONT = {
    'D':'00 06 26 45 41 20 00', 'e':'03 43 34 14 03 01 10 30 41',
    'L':'06 00 40','o':'10 01 03 14 34 43 41 30 10',
    'n':'00 04:03 14 34 43 40','g':'44 4-1 3-2 1-2:41 30 10 01 03 14 34 43',
    'h':'00 06:03 14 34 43 40','i':'20 24:25 26',
    'H':'00 06:03 43:40 46','O':'10 01 05 16 36 45 41 30 10',
    'T':'06 46:26 20','M':'00 06 23 46 40','I':'10 30:20 26:16 36',
    'K':'00 06:46 03 40','C':'45 36 16 05 01 10 30 41','A':'00 26 40:12 32',
    'P':'00 06 36 45 44 33 03','U':'06 01 10 30 41 46','N':'00 06 40 46',
    'E':'46 06 00 40:03 33','S':'45 36 16 05 04 13 33 42 41 30 10 01',
    '0':'10 01 05 16 36 45 41 30 10',
}


def label(path, value, xyz, height, width, weight, material, wrap=None):
    strokes = []
    step = width/(len(value)*6-2)
    for i,c in enumerate(value):
        if c == ' ':
            continue
        for run in FONT[c].split(':'):
            strokes.append([((i*6+int(v[0]))*step-width/2,
                             (int(v[1:])-3)*height/6) for v in run.split()])
    group(path, xyz)
    ink(path+'/Print',strokes,weight,material,wrap)


# Relative to the surrounding fascia, the three RGB-D clips put the LCD
# about 40 mm forward and the dial about 57 mm forward. Retain the tilt.
CONSOLE_ANCHOR = (0,61,248)
CONSOLE_TILT = 8.
CONSOLE_ROT = (-CONSOLE_TILT,0,0)
DIAL_Z = -12.35


def panel_housing(path, contact=False):
    """Bridge the tilted panel to the upright body with a level top and base."""
    t = radians(CONSOLE_TILT)
    c,s = cos(t),sin(t)
    # The collision envelope also encloses the silver bezel and display.
    half,front,low,high = ((58.5,-16.8,192.5,307.5) if contact
                           else (55.5,-10.5,194,304.5))
    layers = []
    for z in (low,high):
        dz = z-CONSOLE_ANCHOR[2]
        back = c*(95-CONSOLE_ANCHOR[1])-s*dz
        # Local depth of the front is constant. The rear meets the body
        # at y=95 mm at both heights, with no gap when the mount moves.
        layers.append([(x,y,(dz+s*y)/c)
                       for x,y in loop(-half,half,front,back,2)])
    rings(path,layers,None if contact else 'Black',(0,0,0),hit=contact)


def controls(root):
    p = group(root+'/Console',CONSOLE_ANCHOR,CONSOLE_ROT)
    panel_housing(p+'/Carrier')
    panel(p+'/OuterLip',(0,-10,0),117,117,4,'SatinSilver',4.5)
    panel(p+'/Bezel',(0,-13,0),116,116,5,'Frame',4.2)
    panel(p+'/Recess',(0,-15.4,0),91.2,93.5,1.0,'Letters',2.6)
    panel(p+'/Glass',(0,-16.15,0),89.8,92.5,1.3,'LCD',2.4)
    panel(p+'/Screen',(0,-16.82,24.8),70,22,.12,'Display',1.2)
    for i in range(6):
        key = group(p+'/Key'+str(i),((-31.6,31.6)[i//3],-16.82,-1.3-(i%3)*17.1))
        lathe(key+'/Button',(0,0,0),[(7.1,0),(7.1,.28),(6.78,1),(6,1.23)],'Black',angles=FRONT)
        lathe(key+'/Rim',(0,0,0),[(6.4,.81),(6.37,1.22),(6.16,1.4),(5.86,1.28),(5.86,.84)],'Frame',True,FRONT)
        ico = group(key+'/Face',(0,-1.36,0))
        if i == 0:
            lines = [arc(0,-.3,3.24,120,420),[(0,3.9),(0,.12)]]
        elif i == 1:
            lines = [[(-1.4,-2.6),(-1.4,2.6),(.6,2.6),(1.5,2.1),(1.6,.9),(.9,.1),(-1.4,.1)]]
        elif i == 2:
            lines = [arc(0,0,3.5,36,285),[(-2.9,3),(2.8,-2.9)],[(2.6,2),(2.6,.7),(3.9,1.7),(2.6,2)]]
            lines += [arc(x,z,.59) for x,z in ((-1,-1.3),(0,1.6),(1.6,.4))]
        elif i in (3,4):
            lines = []
            for h,v,r in ([(0,0,1)] if i == 3 else [(-1.3,1.7,.72),(1.3,-1.9,.72)]):
                for line in [[(-3,1.6),(3,1.6),(2.6,.1),(1.3,-1.6),(-1.3,-1.6),(-2.6,.1),(-3,1.6)],
                             [(-3.5,-2.1),(3.5,-2.1)],[(3,1.3),(4,1.3),(4,.3),(2.6,-.3)]]:
                    lines.append([(h+x*r,v+z*r) for x,z in line])
        else:
            lines = [[(-3,-1),(-2,-2.7),(2,-2.7),(3,-1)]]
            for x in (-1.55,0,1.55):
                lines.append([(x+.24*sin(t*.83),-.65+t*.41) for t in range(10 if x==0 else 7)])
        ink(ico+'/Icon',lines,.43 if i!=4 else .34)
    label(p+'/Exit','ESC',(-20,-16.98,-35.3),1.6,5.3,.18,'Letters')
    label(p+'/OK','OK',(20,-16.98,-35.3),1.6,3.3,.18,'Letters')
    knob=group(p+'/Selector',(0,-16.81,DIAL_Z))
    lathe(knob+'/Barrel',(0,0,0),[(16,0),(16,1.8),(15.35,2.3),(15.35,9.7),(14,10)],'Trim',angles=FRONT)
    lathe(knob+'/Chrome',(0,0,0),[(15.55,4),(15.6,7.7),(15.3,8.2),(13.5,10),(12.5,10.2),(12.3,9),(12.4,4)],'Mirror',True,FRONT)
    lathe(knob+'/Face',(0,0,0),[(12.6,9.65),(12.5,10.2),(12.1,10.45)],'Black',angles=FRONT)
    for k,t in enumerate([0,32]):
        bean=group(knob+'/Bean'+str(k),(8*k-4,-10.56,0),(0,t,0))
        ellipse(bean+'/White',(0,0,0),3.4,4.25,.13,'Ivory',FRONT)
        panel(bean+'/Line',(0,-.12,0),.68,8.9,.1,'Black',.18)


def lid_drop(x, y):
    # Shared transverse crown and unequal fore/aft slopes, in mm.
    dy = y-292.
    return 5.2*(x/108.)**2 + (5.6*(dy/66.)**2 if dy<0 else 13.*(dy/114.)**2)


def cap(path, center, size, levels, radius, material, flat_base=False, hit=False):
    """Closed, crowned panel with a rounded plan and a sampled interior."""
    cx,cy = center
    w,d = size
    step = 24 if hit else 6
    nx = max(4, 2*round(w/(2*step)))
    ny = max(2, 2*round((d-2*radius)/(2*step)))
    r = radius
    span = d/2-r
    # Denser sampling in the four rounded corners.
    offsets = [r*cos(i*pi/10) for i in range(5)]
    rows = ([-span-v for v in offsets] +
            [span*(2*j/ny-1) for j in range(ny+1)] +
            [span+v for v in reversed(offsets)])
    xy = []
    for dy in rows:
        edge = max(0,abs(dy)-span)
        half = w/2-r+sqrt(max(0,r*r-edge*edge))
        xy.extend((cx+half*(2*i/nx-1), cy+dy) for i in range(nx+1))
    n = len(xy)
    vertices = [(x,y,z-(0 if k==0 and flat_base else lid_drop(x,y)))
                for k,z in enumerate(levels) for x,y in xy]
    faces = []
    stride = nx+1
    for j in range(len(rows)-1):
        for i in range(nx):
            a = j*stride+i
            quad = (a,a+1,a+1+stride,a+stride)
            faces.extend([tuple(reversed(quad)),tuple(n+t for t in quad)])
    rim = (list(range(nx)) + list(range(nx,n-stride,stride)) +
           list(range(n-1,n-stride,-1)) + list(range(n-stride,0,-stride)))
    for a,b in zip(rim,rim[1:]+rim[:1]):
        faces.append((a,b,b+n,a+n))
    mesh(path,vertices,faces,material,hit=hit)


def hopper(p):
    cap(p+'/Hopper',(0,316),(213,178),(319,344.4),10,'Pearl',flat_base=True)
    cap(p+'/HopperLip',(0,316),(216,179),(343.4,346.1),10,'Trim')
    cap(p+'/BeanLid',(0,316),(217,180),(345.6,349.2),10.4,'Graphite')
    cap(p+'/Inset',(0,316),(208,170),(348.8,349.49),9,'Black')
    cap(p+'/GroundCoffee',(0,265),(101,72),(349.04,349.71),6,'Edge')
    cap(p+'/GroundSeal',(0,268),(83,50),(349.59,349.83),5,'Hole')
    cap(p+'/GroundLid',(0,268),(80,47),(349.72,350),4.6,'Trim')
    for j in range(4):
        for i in (0,1):
            cap(p+f'/HopperSlot{i}_{j}',((2*i-1)*18,258+j*8),(27,3.8),
                (349.91,350.16),1.85,'Hole')
    cap(p+'/Notch',(0,241),(24,11),(349.59,349.95),5.4,'Hole')
    cap(p+'/HopperTab',(0,226),(22,8),(344.7,348.56),3.9,'Black')


def casework(root):
    p=group(root+'/Enclosure')
    box(p+'/Shell',(0,263,164),(237.2,284,296),'Graphite',8)
    box(p+'/Toe',(0,271,15),(236,262,26),'Trim',5)
    box(p+'/RearService',(0,404,115),(234,24,214),'Trim',8)
    box(p+'/RearFeet',(0,370,5),(207,78,10),'Black',4)
    box(p+'/FrontFeet',(0,159,4),(190,52,8),'Black',4)
    for i in range(5):
        for j in range(3):
            panel(p+f'/RearGrille_{i}_{j}',((j-1)*59,405.4,240+i*10),52,5,1,'Hole',2)
    panel(p+'/RearBadge',(0,416.05,141),78,22,.26,'Edge',10.5)
    rear=group(p+'/RearLetters',(0,416.3,141),(0,0,180))
    label(rear+'/Brand','DeLonghi',(0,0,0),8.4,64,.99,'Black')
    # At tray level the facade recedes toward the back. Above it the face
    # curves out toward the user. Keep the paper cup clear of the fascia.
    for k,(a,b) in enumerate([(-119,-62.1),(-61.5,61.5),(62.1,119)]):
        sections=[(z,a,b,f,138) for z,f in FACADE]
        if k==1:
            loft(p+'/WasteDrawer',sections[:6]+[(113.6,a,b,92.4,138)],'SatinSilver',1)
            loft(p+'/BrewDoor',sections[6:],'Pearl',1)
        else:
            loft(p+('/WaterDoor' if k==2 else '/SideWing'),sections,'Pearl',2.5)
    loft(p+'/Lintel',[(213.25,-119,119,88.3,138),(215,-119,119,88,138),
                       (300,-119,119,89,138),(310,-119,119,90,138)],'Pearl',3)
    box(p+'/ShadowGap',(0,103,213),(235,28,2),'Trim',1)
    box(p+'/WaterTank',(116,257,119.9),(6,238,184.7),'Tank',2.4)
    box(p+'/TankSill',(118.3,259,206),(1.85,239,3),'Edge',.8)
    box(p+'/PullSlot',(119.03,134,106),(92,15,.48),'Hole',6.5,(0,90,0))
    box(p+'/PullTrim',(119.34,140.5,106),(90,1.3,.4),'Trim',.45,(0,90,0))
    for side in (-1,1):
        name='R' if side>0 else 'L'
        for i in range(23):
            y=161+i*10.22
            box(p+f'/Grille{name}{i}',(side*118.84,y,270),(40,4.7,.26),'Edge',2.3,(0,90,0))
            box(p+f'/Slit{name}{i}',(side*119,y,270),(38.6,3.55,.25),'Hole',1.72,(0,90,0))
        box(p+'/BaseTrim'+name,(side*118,163,14),(1.65,67,25),'Graphite')
    box(p+'/ApronExtension',(0,130,13.5),(237,25,25),'SatinSilver',2)
    panel(p+'/BadgeFrame',(87.8,88,282.8),44,12.6,2.6,'Mirror',6)
    panel(p+'/BadgeEdge',(87.8,86.6,282.8),42,10.6,.65,'Letters',5)
    panel(p+'/Badge',(87.8,86.13,282.8),40.6,9.4,.58,'Frame',4.6)
    label(p+'/Brand','DeLonghi',(87.8,85.75,283.3),5.58,32.1,.74,'Letters')
    # Raised hopper behind the perforated front cup warmer.
    box(p+'/Crown',(0,247.3,314),(238,316,12),'Pearl',6)
    box(p+'/DeckInset',(0,167,320),(209,132,2),'Trim',6)
    box(p+'/Deck',(0,167,321.2),(207,130,2),'Inox',5)
    for i in range(9):
        for j in range(7):
            x,y=(i-4)*22.8,114+17.5*j
            cyl(p+f'/Dimple_{i}_{j}',(x,y,322.22),1.9,.19,'Frame')
            cyl(p+f'/Perforation_{i}_{j}',(x,y,322.35),1.31,.16,'Trim')
    hopper(p)


def steam(root):
    p=group(root+'/Cappuccino',(-94,65,0))
    valve=group(p+'/Tap',(-4,23,284))
    for name,r,d,y,mat in [('Stop',9.5,1.45,-.65,'Trim'),('Barrel',7.8,23,-12.7,'Mirror'),
                           ('End',7.6,2,-24,'Inox')]:
        cyl(valve+'/'+name,(0,y,0),r,d,mat,'Y')
    box(valve+'/Lever',(0,-17,8),(4.1,19,18),'Mirror',1.96)
    label(valve+'/Zero','0',(0,-.84,20),3,2,.3,'Letters')
    mark=group(valve+'/Mark',(0,-.8,0))
    ink(mark+'/Scale',[arc(0,0,15,100,171),[(-14,6),(-14.8,2.4),(-12,5)]],.42,'Letters')
    cyl(p+'/Pivot',(0,13,246),7.4,35,'SatinSilver','Y')
    cyl(p+'/Gasket',(0,21,246),10.8,5,'Trim','Y')
    lathe(p+'/Valve',(0,0,0),[(10.8,216),(11.65,218),(11.78,250),(11.5,251),(10.4,251.6)],'Mirror')
    lathe(p+'/Collar',(0,0,0),[(9.6,189),(10.5,192),(11.4,194),(12.6,199),
                                (12.6,216),(12,218),(11.3,218.3)],'Trim')
    lathe(p+'/Pipe',(0,0,0),[(7.8,122),(8.9,122.5),(9,123.1),(9,193)],'Mirror')
    cyl(p+'/Nozzle',(0,0,121.45),3.1,2.5,'Hole')
    def wrap(u,z):
        return (12.76*sin(u/12.76),-12.76*cos(u/12.76),z)
    label(p+'/Milk','HOT MILK',(0,0,212.4),2.36,17.1,.31,'Ivory',wrap)
    label(p+'/Foam','CAPPUCCINO',(0,0,203.8),2.31,22.4,.3,'Ivory',wrap)
    ink(p+'/Selector',[[(9,211.5),(11,214),(13,211.5),(9,211.5)],
                       [(-11,201),(-9,198.5),(-7,201),(-11,201)]],.54,'Ivory',wrap)


def dispenser(root):
    p=group(root+'/DualSpout')
    panel(p+'/BlackSlider',(0,68,180),51,44,32,'Black',3)
    panel(p+'/PolishedInset',(0,51.7,180),27,38,1,'LCD',2)
    for side in (-1,1):
        out=group(p+('/Left' if side<0 else '/Right'),(side*18,54,0))
        lathe(out+'/Tube',(0,0,0),[(6,160),(7.4,161),(7.45,193),(6.8,194)],'Mirror')
        lathe(out+'/Tip',(0,0,0),[(5.75,153),(6.03,154),(6.1,161)],'Inox')
        lathe(out+'/Opening',(0,0,0),[(.95,151.6),(1.5,152),(3.6,153.3)],'Hole')
    # A true annular finger pull, with an open bore through the chrome tab.
    layers=[]
    for r,z in [(12.7,160.6),(13.25,161),(13.25,164.4),(12.9,165.1),
                (8.65,165.1),(8.1,164.6),(8.1,161.1),(8.6,160.6)]:
        layers.append([(r*cos(t),34+r*sin(t)+max(0,sin(t))**4*(21 if r>10 else 0),z)
                       for t in (2*pi*i/80 for i in range(80))])
    rings(p+'/FingerRing',layers,'Mirror',(0,0,0),closed=True)
    for i in (0,1):
        box(p+'/SlideRail'+str(i),((2*i-1)*10.6,46,163),(4.7,25,4.3),'Inox',2)

def drip_tray(root):
    p=group(root+'/CatchTray')
    # Build a rounded apron from parallel strips so the lower hand recess
    # stays concave. Positive Y is toward the appliance.
    def apron(name, levels, mat):
        pts, faces = [], []
        n=120
        for z,w,edge,notch in levels:
            for i in range(n+1):
                t=i*2/n-1
                x=t*w
                y=TRAY_FRONT+edge+TRAY_BOW*(x/119)**2+notch*max(0,1-(x/35)**2)
                pts.extend([(x,y,z),(x,TRAY_BACK,z)])
        stride=2*(n+1)
        last=stride*(len(levels)-1)
        for i in range(0,2*n,2):
            faces.extend([(i,i+1,i+3,i+2),
                          (last+i,last+i+2,last+i+3,last+i+1)])
        for k in range(len(levels)-1):
            j=k*stride
            for i in range(j,j+2*n,2):
                faces.extend([(i,i+2,i+stride+2,i+stride),
                              (i+3,i+1,i+stride+1,i+stride+3)])
            right=j+2*n
            faces.extend([(j+1,j,j+stride,j+stride+1),
                          (right,right+1,right+stride+1,right+stride)])
        mesh(p+'/'+name,pts,faces,mat)
    apron('Drawer',[(1,115,5,10),(2,116.6,3.4,10),(22,117.4,2.8,10),
                    (23.6,117.4,2.6,8),(24,117,2.5,7)],'SatinSilver')
    apron('Rim',[(23.85,117,1.5,0),(24.5,118.8,.3,0),(25.7,119,0,0),
                 (26.7,118.5,.5,0),(26.85,117.5,1,0)],'SatinSilver')
    # Part 6013210411 is a single plate extending a few mm under the door.
    apron('Grate',[(26.7,110,2,0),(27,110,2,0)],'TraySteel')
    # Flush dark cutout details; the flat physics support remains at 27 mm.
    for i,x in enumerate((-97,-18,18)):
        for k,(mat,z,extra) in enumerate([('Inox',27.07,.95),('Hole',27.17,0)]):
            box(p+f'/Drain{i}_{k}',(x,52,z),(15+extra,21+extra,.12),mat,7.4)
    cyl(p+'/FloatWell',(0,75,27.15),4.5,.17,'Hole')
    for i,side in enumerate((-1,1)):
        for j in range(4):
            length=(34,35,29,27)[j]
            x=side*(44 if j<2 else 46)
            y=(14,25,73,84)[j]
            box(p+f'/Slot{i}_{j}',(x,y,27.08),(length,2.23,.14),'Hole',1.07,(0,0,side*(6 if j<2 else -5)))
        box(p+f'/Narrow{i}',(0,11+11*i,27.1),(38,2.2,.14),'Hole',1.05)
        x=side*56
        mesh(p+'/Pointer'+str(i),[(x-5,50,27.13),(x+5,50,27.13),(x,53,27.13)],[(0,1,2)],'Trim')


def tray_contact(path, width, edge, z0, z1):
    # Follow the lip in plan. The small drawer finger recess is filled.
    front = [(x,TRAY_FRONT+edge+TRAY_BOW*(x/119)**2)
             for x in (width*(i/12-1) for i in range(25))]
    contour = front+[(width,TRAY_BACK),(-width,TRAY_BACK)]
    rings(path,[[(x,y,z) for x,y in contour] for z in (z0,z1)],None,(0,0,0),hit=True)


def refit_contact(path):
    if path=='/Machine/Controls/Housing':
        panel_housing(path,contact=True)
    elif path=='/Machine/Controls/Dial':
        g.cyl(path,(0,-22,DIAL_Z),15.6,10.5,None,'Y',hit=True)
    elif path=='/Machine/DripTray/Base':
        tray_contact(path,117,2.6,1,24)
    elif path=='/Machine/DripTray/Support':
        tray_contact(path,119,0,24,27)
    elif path=='/Machine/Case/Chassis':
        profile = [(1,119),*FACADE,(310,90)]
        rings(path,[[(x,y,z) for x,y in loop(-119,119,front,416,5,3)]
                    for z,front in profile],None,(0,0,0),hit=True)
    elif path=='/Machine/Case/Shoulder':
        box(path,(0,247.3,314),(238,316,12),None,6,hit=True)
    elif path=='/Machine/Case/HopperBase':
        cap(path,(0,316),(213,178),(319,344.4),10,None,flat_base=True,hit=True)
    elif path=='/Machine/Case/BeanLid':
        cap(path,(0,316),(217,180),(343.4,349.6),10.4,None,hit=True)
    else:
        return False
    return True


def copy_colliders(source, target):
    """Refit the panel, tray, chassis and hopper. Preserve the other contacts."""
    original = Usd.Stage.Open(str(source))
    for obj in original.Traverse():
        if not obj.HasAPI(UsdPhysics.CollisionAPI):
            continue
        parent = obj.GetParent()
        if not target.GetPrimAtPath(parent.GetPath()):
            if str(parent.GetPath())=='/Machine/Controls':
                group('/Machine/Controls',CONSOLE_ANCHOR,CONSOLE_ROT)
            else:
                local = UsdGeom.Xformable(parent).GetLocalTransformation()
                UsdGeom.Xform.Define(target,parent.GetPath()).AddTransformOp().Set(local)
        path = obj.GetPath()
        if refit_contact(str(path)):
            continue
        if not g.Sdf.CopySpec(original.GetRootLayer(),path,target.GetRootLayer(),path):
            raise RuntimeError(f'Cannot copy collider {path}')
        prim = target.GetPrimAtPath(path)
        prim.RemoveProperty('material:binding')
        prim.RemoveProperty('primvars:displayColor')
        UsdGeom.Imageable(prim).CreateVisibilityAttr(UsdGeom.Tokens.invisible)


def finish_surfaces():
    # Use local face normals across hard edges and continuous normals along
    # gentle curves. Flat areas such as the LCD must not reflect as domes.
    for prim in g.stage.Traverse():
        if not prim.IsA(UsdGeom.Mesh) or prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        shape=UsdGeom.Mesh(prim)
        pts=shape.GetPointsAttr().Get()
        indices=list(shape.GetFaceVertexIndicesAttr().Get())
        offset=0
        normals=[]
        adjacency=[[] for _ in pts]
        for count in shape.GetFaceVertexCountsAttr().Get():
            ids=indices[offset:offset+count]
            offset+=count
            normal=Gf.Vec3d(0)
            pivot=Gf.Vec3d(pts[ids[0]])
            for i in range(1,count-1):
                normal+=Gf.Cross(Gf.Vec3d(pts[ids[i]])-pivot,Gf.Vec3d(pts[ids[i+1]])-pivot)
            if normal.Normalize(1e-16)<1e-16:
                raise ValueError(f'Degenerate face in {prim.GetPath()}')
            normals.extend([normal]*count)
            for j in ids:
                adjacency[j].append(normal)
        smooth=[]
        for i,n in zip(indices,normals):
            val=sum((v for v in adjacency[i] if Gf.Dot(n,v)>.90),Gf.Vec3d(0))
            smooth.append(Gf.Vec3f(val.GetNormalized()))
        shape.CreateNormalsAttr(smooth)
        shape.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)


def cyl(path,xyz,r,h,material,axis='Z'):
    # Small cylindrical details need explicit mesh end caps in USD viewers.
    bevel=min(.3,h*.18)
    n=48 if r>4 else 20
    rings(path, [[(size*cos(2*pi*i/n),size*sin(2*pi*i/n),z) for i in range(n)]
                 for size,z in [(r,-h/2),(r,h/2-bevel),(r-bevel,h/2)]],
          material,xyz,FRONT if axis=='Y' else None)


def build():
    g.palette.update(MAT)
    root=g.new('coffee_ecam23420.usdc','/Machine')
    g.stage.GetDefaultPrim().SetDocumentation(
        'ECAM23.420.SB. Independently modelled static exterior with a bowed tray lip and curved bean hopper.')
    copy_colliders(g.ROOT/'coffee_machine.usdc',g.stage)
    casework(root)
    controls(root)
    steam(root)
    dispenser(root)
    drip_tray(root)
    finish_surfaces()
    g.stage.GetRootLayer().Save()


if __name__ == '__main__':
    build()
