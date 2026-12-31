"""Parametric De'Longhi ECAM23.420.SB exterior for the Wuji workcell.

Millimetres in the construction functions. Keep the recorded machine datum
on the table. The revised tray lip extends 14 mm towards the operator. No proprietary mesh, decals or image maps.
Photo revision. Requires OpenUSD, SciPy and build_coffee.py.
"""
from math import atan, cos, degrees, sin, pi, radians, sqrt
from pxr import Gf, Usd, UsdGeom, UsdPhysics
import build_coffee as g
from build_coffee import TRAY_HEIGHT, box, group, lathe, rings, mesh

MAT = {
    'Pearl': ('c3c5c6', .33, .46), 'SatinSilver': ('aeafb2', .29, .53),
    'Frame': ('d4d5d6', .25, .52), 'Mirror': ('e1e2e4', .125, .91),
    'Inox': ('c4c6c8', .19, .83), 'TraySteel': ('bebec1', .18, .84),
    'Trim': ('28292c', .35, .10), 'Edge': ('3b3c40', .27, .26),
    'Graphite': ('454549', .34, .14), 'Black': ('202125', .29, .08),
    'SideSilver': ('d0cfcb', .40, .20), 'Louver': ('818181', .55, .1),
    'LCD': ('101317', .24, .07), 'Display': ('161c23', .31, .14),
    'Hole': ('090a0b', .63, 0), 'Ivory': ('efefec', .34, .04),
    'Tank': ('545459', .24, .39), 'Letters': ('545456', .32, .15),
}
FRONT = (90, 0, 0)
TRAY_FRONT = -14.
TRAY_BACK = 120.
TRAY_BOW = 14.6
# Recording: the adjustable outlet is at its upper stop. Measure from
# the tray support plane to the lowest point of either nozzle, in mm.
SPOUT_CLEARANCE = 142.
SPOUT_TIP_Z = 151.6
SPOUT_OFFSET = (0, 0, TRAY_HEIGHT + SPOUT_CLEARANCE - SPOUT_TIP_Z)
# Front profile and longitudinal side profile are independent.
SETBACK_100 = 6.
FRONT_RADIUS = 4.
DECK_RADIUS = 10.
# Coordinates relative to the machine datum. Estimate from an oblique photo.
SIDE_MID_Y = 250.
SIDE_SPAN = 150.
SIDE_INSET = 5.5
WAND_X = -94
# Height and depth of the facade, from the grate up to the console.
# Keep the door seam fixed while shortening the part over the drawer.
FACADE = [(TRAY_HEIGHT+.4,116),(TRAY_HEIGHT+2,115),(TRAY_HEIGHT+16,109),
          (72,102),(91,96),(109,92.8),
          (114,92.4),(133,90.6),(156,88.9),(181,88.3),(209,88),(212.5,88.3)]


def panel(path, xyz, width, height, depth, mat, radius=1):
    box(path, xyz, (width, height, depth), mat, radius, FRONT)


def loop(xmin, xmax, ymin, ymax, radius, n=6, front_radii=None):
    r = min(radius, (xmax-xmin)*.4999, (ymax-ymin)*.4999)
    left, right = front_radii or (r, r)
    result = []
    for i, (x, y, rad) in enumerate(((xmax-r, ymax-r, r), (xmin+r, ymax-r, r),
                                     (xmin+left, ymin+left, left),
                                     (xmax-right, ymin+right, right))):
        for j in range(n+1):
            t = (i + j/n)*pi/2
            result.append((x+rad*cos(t), y+rad*sin(t)))
    return result


def setback(x, z=302):
    # Taper the less certain lower front to meet the existing tray at y=120.
    foot = FACADE[0][0]
    t = max(0., min(1., (z-foot)/(114.-foot)))
    return SETBACK_100*(x/100.)**2*(.16+.84*t*t*(3-2*t))


def tangent(x):
    return (0, 0, degrees(atan(2*SETBACK_100*x/100**2)))


def side_inset(y):
    """Distance inward from each 119 mm side plane, greatest at the ends."""
    return SIDE_INSET * ((y - SIDE_MID_Y) / SIDE_SPAN)**2


def side_x(x, y):
    # Only affect the outer shell. Preserve the dispenser and door seams.
    weight = max(0., min(1., (abs(x) - 94.) / 17.))
    return x - (1 if x > 0 else -1) * weight * side_inset(y)


def side_edge(a, b, subdivisions):
    """Interior samples along one side. Include the widest cross-section."""
    x, y0 = a
    y1 = b[1]
    if abs(x) < 94.:
        return []
    mid = SIDE_MID_Y if min(y0,y1) < SIDE_MID_Y < max(y0,y1) else (y0+y1)/2
    interior = range(1,subdivisions)
    return ([(x, y0+(mid-y0)*i/subdivisions) for i in interior] + [(x, mid)] +
            [(x, mid+(y1-mid)*i/subdivisions) for i in interior])


def loft(path, sections, material, radius=3, hit=False, front_radii=None,
         *, sides=False, bowed_front=True):
    """Build horizontal rings sampling both the face and the long side walls.

    Entries are z, left, right, front, rear and optional bevel inset in mm.
    Sample in machine coordinates so the door seams share the same curve.
    """
    layers = []
    corners = (6 if hit else 12) if front_radii else (3 if hit else 6)
    n = 2*(corners+1)
    depth = max(section[4]-section[3] for section in sections)
    steps = max(1, round(depth/(30 if hit else 16)))
    for z,l,r,f,b,*extra in sections:
        inset = extra[0] if extra else 0.
        radii = tuple(v-inset for v in front_radii) if front_radii else None
        outline = loop(l+inset,r-inset,f+inset,b-inset,radius-inset,corners,radii)
        rear, left, right = outline[:n], outline[n:n+corners+1], outline[n+corners+1:]
        # Even at the widest section the surface passes through the centre.
        cuts = (20 if hit else 48) if bowed_front else 1
        edge = [(left[-1][0]+(right[0][0]-left[-1][0])*i/cuts, f+inset)
                for i in range(1,cuts)]
        front = [(x,y+setback(x,z) if bowed_front else y) for x,y in left+edge+right]
        if sides:
            outline = (rear + side_edge(rear[-1],front[0],steps) +
                       front + side_edge(front[-1],rear[0],steps))
            layers.append([(side_x(x,y),y,z) for x,y in outline])
        else:
            layers.append([(x,y,z) for x,y in rear+front])
    rings(path,layers,material,(0,0,0),hit=hit)


def case_box(path, xyz, size, material, radius):
    """Bevelled casing or tank section following the same long arc."""
    x,y,z = xyz
    w,d,h = size
    bevel = min(1.8, radius*.7, h*.3)
    sections = [(z+dz,x-w/2,x+w/2,y-d/2,y+d/2,inset) for dz,inset in
                ((-h/2,bevel),(-h/2+bevel,0),(h/2-bevel,0),(h/2,bevel))]
    loft(path,sections,material,radius,sides=True,bowed_front=False)


def side_detail(path, xyz, size, material, radius):
    # Narrow grilles and handle trim remain rigid, tangent to the side wall.
    x,y,z = xyz
    slope = 2 * SIDE_INSET * (y-SIDE_MID_Y) / SIDE_SPAN**2
    angle = degrees(atan(slope)) * (1 if x>0 else -1)
    box(path,(side_x(x,y),y,z),size,material,radius,(0,90,angle))


def curved_plate(path, front, rear, width, z, height, material, radius, hit=False,
                 front_radius=FRONT_RADIUS, *, sides=False):
    """Keep the deck level and the rear edge straight against the hopper."""
    bevel = min(1.8, radius*.7, height*.3)
    low, high = z-height/2, z+height/2
    sections = [(h,-width/2,width/2,front,rear,inset) for h,inset in
                [(low,bevel),(low+bevel,0),(high-bevel,0),(high,bevel)]]
    loft(path,sections,material,radius,hit,(front_radius,front_radius),sides=sides)


def crown(path, hit=False):
    curved_plate(path,89.3,405.3,238,314,12,None if hit else 'Pearl',6,hit,sides=True)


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
    case_box(p+'/Shell',(0,263,164),(237.2,284,296),'SideSilver',8)
    case_box(p+'/Toe',(0,271,15),(236,262,26),'Trim',5)
    case_box(p+'/RearService',(0,404,115),(234,24,214),'Trim',8)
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
            outer = (2.5,FRONT_RADIUS) if k==2 else (FRONT_RADIUS,2.5)
            loft(p+('/WaterDoor' if k==2 else '/SideWing'),sections,'Pearl',2.5,
                 front_radii=outer,sides=True)
    loft(p+'/Lintel',[(213.25,-119,119,88.3,138),(215,-119,119,88,138),
                       (300,-119,119,89,138),(310,-119,119,90,138)],'Pearl',3,
         front_radii=(FRONT_RADIUS,FRONT_RADIUS),sides=True)
    curved_plate(p+'/ShadowGap',89,117,235,213,2,'Trim',1,
                 front_radius=FRONT_RADIUS-1.5,sides=True)
    # Keep the tank lip slightly proud of both the tank and the dark shell.
    case_box(p+'/WaterTank',(115.925,257,119.9),(5.85,238,184.7),'Tank',2.4)
    case_box(p+'/TankSill',(118.075,259,206),(1.85,239,3),'Edge',.8)
    side_detail(p+'/PullSlot',(119.03,134,106),(92,15,.48),'Hole',6.5)
    side_detail(p+'/PullTrim',(119.34,140.5,106),(90,1.3,.4),'Trim',.45)
    for side in (-1,1):
        name='R' if side>0 else 'L'
        for i in range(23):
            y=161+i*10.22
            side_detail(p+f'/Grille{name}{i}',(side*118.71,y,270),(43,4.1,.26),'Frame',2)
            side_detail(p+f'/Slit{name}{i}',(side*118.87,y,270),(42,3.0,.25),'Louver',1.45)
        case_box(p+'/BaseTrim'+name,(side*118,163,14),(1.65,67,25),'Graphite',.55)
    case_box(p+'/ApronExtension',(0,130,TRAY_HEIGHT/2),(237,25,TRAY_HEIGHT-2),'SatinSilver',2)
    # Rigid badge tangent to the shell. Seat its edges slightly into the face.
    badge=group(p+'/Emblem',(87.8,88.28+setback(87.8),282.8),tangent(87.8))
    panel(badge+'/BadgeFrame',(0,0,0),44,12.6,2.6,'Mirror',6)
    panel(badge+'/BadgeEdge',(0,-1.4,0),42,10.6,.65,'Letters',5)
    panel(badge+'/Badge',(0,-1.87,0),40.6,9.4,.58,'Frame',4.6)
    label(badge+'/Brand','DeLonghi',(0,-2.25,.5),5.58,32.1,.74,'Letters')
    # Raised hopper behind the perforated front cup warmer.
    crown(p+'/Crown')
    curved_plate(p+'/DeckInset',101,233,209,320,2,'Trim',6,front_radius=DECK_RADIUS+1)
    curved_plate(p+'/Deck',102,232,207,321.2,2,'Inox',5,front_radius=DECK_RADIUS)
    for i in range(9):
        for j in range(7):
            x,y=(i-4)*22.8,114+17.5*j
            # Compress the pattern towards the fixed rear edge.
            y += setback(x)*(232-y)/(232-102)
            cyl(p+f'/Dimple_{i}_{j}',(x,y,322.22),1.9,.19,'Frame')
            cyl(p+f'/Perforation_{i}_{j}',(x,y,322.35),1.31,.16,'Trim')
    hopper(p)


def steam(root):
    p=group(root+'/Cappuccino',(WAND_X,65,0))
    tap_x=WAND_X-4
    valve=group(p+'/Tap',(-4,23.8+setback(tap_x),284),tangent(tap_x))
    for name,r,d,y,mat in [('Stop',9.5,1.45,-.65,'Trim'),('Barrel',7.8,23,-12.7,'Mirror'),
                           ('End',7.6,2,-24,'Inox')]:
        cyl(valve+'/'+name,(0,y,0),r,d,mat,'Y')
    box(valve+'/Lever',(0,-17,8),(4.1,19,18),'Mirror',1.96)
    label(valve+'/Zero','0',(0,-.84,20),3,2,.3,'Letters')
    mark=group(valve+'/Mark',(0,-.8,0))
    ink(mark+'/Scale',[arc(0,0,15,100,171),[(-14,6),(-14.8,2.4),(-12,5)]],.42,'Letters')
    # Extend the pivot into the shell without moving the steam pipe or nozzle.
    reach=setback(WAND_X)
    cyl(p+'/Pivot',(0,13+reach/2,246),7.4,35+reach,'SatinSilver','Y')
    seat=group(p+'/Mount',(0,22+reach,246),tangent(WAND_X))
    cyl(seat+'/Gasket',(0,0,0),10.8,5,'Trim','Y')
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
    p=group(root+'/DualSpout',SPOUT_OFFSET)
    panel(p+'/BlackSlider',(0,68,180),51,44,32,'Black',3)
    panel(p+'/PolishedInset',(0,51.7,180),27,38,1,'LCD',2)
    for side in (-1,1):
        out=group(p+('/Left' if side<0 else '/Right'),(side*18,54,0))
        lathe(out+'/Tube',(0,0,0),[(6,160),(7.4,161),(7.45,193),(6.8,194)],'Mirror')
        lathe(out+'/Tip',(0,0,0),[(5.75,153),(6.03,154),(6.1,161)],'Inox')
        lathe(out+'/Opening',(0,0,0),[(.95,SPOUT_TIP_Z),(1.5,152),(3.6,153.3)],'Hole')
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
    h = TRAY_HEIGHT
    apron('Drawer',[(1,115,5,10),(2,116.6,3.4,10),(h-5,117.4,2.8,10),
                    (h-3.4,117.4,2.6,8),(h-3,117,2.5,7)],'SatinSilver')
    apron('Rim',[(h-3.15,117,1.5,0),(h-2.5,118.8,.3,0),(h-2.1,119,0,0),
                 (h-1.8,118.5,.5,0),(h-1.7,117.5,1,0)],'SatinSilver')
    # Part 6013210411 is a single plate extending a few mm under the door.
    apron('Basin',[(h-1.71,110,2,0),(h-1.45,110,2,0)],'Hole')
    outer=[(x,-12+TRAY_BOW*(x/119)**2) for x in range(-110,111,2)]+[(110,120),(-110,120)]
    holes=[loop(x-9,x+9,40,63,8.2) for x in (-97,-18,18)]
    holes.append(loop(-4.5,4.5,71,80,4.49))
    for i,side in enumerate((-1,1)):
        for j in range(4):
            length=(34,35,29,27)[j]
            x=side*(44 if j<2 else 46)
            y=(14,25,73,84)[j]
            t=radians(side*(6 if j<2 else -5))
            holes.append([(x+u*cos(t)-v*sin(t),y+u*sin(t)+v*cos(t))
                          for u,v in loop(-length/2,length/2,-1.45,1.45,1.3)])
        holes.append(loop(-17,17,9+10*i,12+10*i,1.4))
        x=side*56
        holes.append([(x-7,48),(x+7,48),(x,53)])
    perforated(p+'/Grate',outer,holes,h-1.4,h,'TraySteel')


def perforated(path,outer,holes,bottom,top,mat):
    """Extrude a planar plate with disjoint convex holes. Verify all edge loops."""
    import numpy as np
    from scipy.spatial import Delaunay
    loops=[outer,*holes]
    xy=np.array([v for polygon in loops for v in polygon])
    group_id=np.repeat(np.arange(len(loops)),[len(k) for k in loops])
    n=len(xy)
    faces=[]
    boundary=set()
    for tri in Delaunay(xy).simplices:
        i,j,k=map(int,tri)
        if group_id[i] and group_id[i]==group_id[j]==group_id[k]:
            continue
        faces.extend([(i+n,j+n,k+n),(k,j,i)])
        for a,b in [(i,j),(j,k),(k,i)]:
            boundary.symmetric_difference_update([tuple(sorted((a,b)))])
    idx=0
    for j,polygon in enumerate(loops):
        for k in range(len(polygon)):
            a,b=idx+k,idx+(k+1)%len(polygon)
            boundary.remove(tuple(sorted((a,b))))
            if j:a,b=b,a
            faces.append((a,b,b+n,a+n))
        idx+=len(polygon)
    assert not boundary
    mesh(path,[(x,y,z) for z in (bottom,top) for x,y in xy],faces,mat)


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
        tray_contact(path,117,2.6,1,TRAY_HEIGHT-3)
    elif path=='/Machine/DripTray/Support':
        tray_contact(path,119,0,TRAY_HEIGHT-3,TRAY_HEIGHT)
    elif path=='/Machine/Case/Chassis':
        profile = [(1,119),*FACADE,(215,88),(300,89),(310,90)]
        loft(path,[(z,-119,119,front,416) for z,front in profile],None,5,hit=True,
             front_radii=(FRONT_RADIUS,FRONT_RADIUS),sides=True)
    elif path=='/Machine/Case/Shoulder':
        crown(path,hit=True)
    elif path=='/Machine/SteamWand/Arm':
        reach=setback(WAND_X)
        box(path,(0,14+reach/2,246),(24,38+reach,24),None,7,hit=True)
    elif path=='/Machine/Case/HopperBase':
        cap(path,(0,316),(213,178),(319,344.4),10,None,flat_base=True,hit=True)
    elif path=='/Machine/Case/BeanLid':
        cap(path,(0,316),(217,180),(343.4,349.6),10.4,None,hit=True)
    else:
        return False
    return True


def copy_colliders(source, target):
    """Refit the panel, tray, chassis, wand mount and hopper."""
    original = Usd.Stage.Open(str(source))
    for obj in original.Traverse():
        if not obj.HasAPI(UsdPhysics.CollisionAPI):
            continue
        parent = obj.GetParent()
        if not target.GetPrimAtPath(parent.GetPath()):
            if str(parent.GetPath())=='/Machine/Controls':
                group('/Machine/Controls',CONSOLE_ANCHOR,CONSOLE_ROT)
            elif str(parent.GetPath())=='/Machine/Dispenser':
                # Move the four existing contact shapes together with DualSpout.
                group('/Machine/Dispenser',SPOUT_OFFSET)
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
        'ECAM23.420.SB. Convex side walls, shallow curved fascia, bowed tray lip and crowned hopper.')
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
