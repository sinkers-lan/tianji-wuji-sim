"""Rebuild the 31 Dec photo variant. Lengths in mm, USD in metres."""
from math import sin,cos,pi,radians,degrees,atan2
from pxr import Gf, Usd, UsdGeom as G, UsdPhysics as P, UsdShade as Sh, Sdf
import build_coffee as g
from build_coffee import group, box, cyl, lathe, rings
import build_ecam23420 as e
import build_coffee_cups as cups
import random

OPEN=106.
PIVOT=(0,186,279.35)
TILT=6.5
ICE='/Props/IceMaker'
H=ICE+'/Housing'
L=ICE+'/Lid'
A=ICE+'/Hinge'
g.palette.update(e.MAT)
g.palette.update({
    'IceWhite':('efeeed',.31,.03),'Lip':('f9f9f7',.25,.04),'Shadow':('aaa9ac',.53,0),
    'Bin':('d8d9dc',.42,.03),'Inner':('c2c4ca',.47,.02),'IvoryABS':('f6efde',.32,.02),
    'Paper':('e2a24d',.74,0),'PaperIn':('fff6e3',.71,0),'Crease':('e5dbc4',.46,0),
    'Clear':('e6e9ed',.025,.01),'Ridge':('c6c9d5',.06,.02),'Tint':('969cba',.10,.04),
    'LED':('ff6441',.26,.01),'Slate':('33353c',.22,.12),'Lattice':('eceae8',.43,.07),
    'Ink':('d3d2cf',.43,.18),'Vent':('3c3d40',.52,.04)})
def outline(w,d,r,y=0):
    return e.loop(-w/2,w/2,y-d/2,y+d/2,r,10)

def band(path,loops,mat,slope=0,closed=True,base=0):
    rings(path,[[(x,y,base+z+slope*y) for x,y in outline(w,d,r,cy)]
                for w,d,r,cy,z in loops],mat,(0,0,0),closed=closed)

def contact(root,name,pos,size,angle=None):
    box(root+'/Hit'+name,pos,size,None,angles=angle,hit=True)

def cup_rack():
    # The arm at the rear right bends continuously into both rounded flanges.
    r=group('/Props/CupRack',(-350,628,0),(0,0,23))
    band(r+'/Foot',[(121,113,37,0,0),(126,118,39,0,1.8),(126,118,39,0,5),
                    (124,116,38,0,7.4),(119,111,36,0,8.4)],'IvoryABS',closed=False)
    box(r+'/FootContact',(0,0,4),(125,116,8),None,35,hit=True)
    # Sweep a softly tapered, rounded spine instead of filling the opening.
    layers=[]
    for z,x,w,d in [(5,51,27,69),(9,52,26,68),(13,55,20,64),(18,58,14,61),
                    (28,59,11,58),(98,58,10,55),(162,56,10,56),(170,55,12,58),
                    (176,53,16,61),(181,52,18,64),(192,51,19,62),(198,50,16,56)]:
        layers.append([(x+a,b,z) for a,b in outline(w,d,4)])
    rings(r+'/BentSpine',layers,'IvoryABS',(0,0,0))
    contact(r,'Spine',(58,0,94),(11,57,176),(0,-1.2,0))
    # Rounded square transitioning to a circular bore at the cup throat.
    for name,z0,z1,w,radius,mat in [('Lower',174,187,116,34,'IvoryABS'),
                                  ('Seam',187,188.2,114,33,'Crease'),
                                  ('Collar',188.2,206,114,34,'IvoryABS')]:
        band(r+'/'+name,[(w-4,w-4,radius-2,0,z0),(w,w,radius,0,z0+2),
          (w,w,radius,0,z1-2 if z1-z0>5 else z1),(w-5,w-5,radius-2,0,z1),
          (87,87,43,0,z1),(83,83,41.4,0,z1-.6),(83,83,41.4,0,z0+.35),
          (85,85,42,0,z0)],mat) if name!='Seam' else band(r+'/'+name,
          [(114,114,34,0,z0),(114,114,34,0,z1),(83,83,41,0,z1),(83,83,41,0,z0)],mat)
    for i in range(24):
        t=i*pi/12
        outer=min(62,57/max(abs(cos(t)),abs(sin(t))))
        rad=(outer+41.6)/2
        contact(r,'Band%02d'%i,(rad*cos(t),rad*sin(t),190),
                (outer-41.6,14,32),(0,0,15*i))


def vent(side):
    v=group(H+('/LeftVent' if side<0 else '/RightVent'),(side*114.6,204,97),(90,0,side*90))
    def poly(r,z):
        return [(r*cos(i*pi/3+pi/6),r*sin(i*pi/3+pi/6),z) for i in range(6)]
    rings(v+'/Cavity',[poly(57,0),poly(57,1.5)],'Vent',(0,0,0))
    rings(v+'/Bezel',[poly(60,0),poly(60,4),poly(59,5.4),poly(56,5.4),poly(56,0)],'Lattice',(0,0,0),closed=True)
    # Three rhombi form a hexagon, each split into two fields of louvres.
    for i in range(3):
        def ray(k):
            a=pi/6+k*pi/3
            return (56.6*cos(a),56.6*sin(a))
        a,b=ray(2*i),ray(2*i+2)
        for j in range(10):
            u=j/10
            for k in range(2):
                v0,v1=u,1
                if v1-v0<.01:continue
                c,d=(a,b) if i%2==0 else (b,a)
                if k==0:
                    x,y=(u*c[n]+(v0+v1)/2*d[n] for n in (0,1))
                    direction=d
                else:
                    x,y=((v0+v1)/2*c[n]+u*d[n] for n in (0,1))
                    direction=c
                box(v+f'/Fin{i}_{j}_{k}',(x,y,3.6),((v1-v0)*56.6+.6,1.48,4.7),'Lattice',.55,(0,0,degrees(atan2(direction[1],direction[0]))))
        d=(a[0]+b[0],a[1]+b[1])
        box(v+f'/Bridge{i}',(d[0]/2,d[1]/2,3.6),(57,1.8,4.8),'Lip',.6,(0,0,degrees(atan2(d[1],d[0]))))

def housing():
    group(H)
    P.RigidBodyAPI.Apply(g.stage.GetPrimAtPath(H)).CreateKinematicEnabledAttr(True)
    # The shell is hollow above the basket floor. Its top slopes back to the hinge.
    def top(y):return 249+.114*y
    layers=[]
    for w,d,r,cy,h in [(216,291,24,152,6),(224,299,28,152,8),(229,303,30,152,14),
                        (230,304,30,152,23),(230,304,30,152,-8),(229,303,30,152,-6),
                        (211,284,26,152,-6),(208,281,26,152,149)]:
        layers.append([(x,y,top(y)+h if h<0 else h) for x,y in outline(w,d,r,cy)])
    rings(H+'/Case',layers,'IceWhite',(0,0,0))
    box(H+'/Plinth',(0,152,4),(212,286,8),'Shadow',25)
    band(H+'/JointLine',[(228,302,29,152,-6.2),(228,302,29,152,-5),
         (213,287,27,152,-5),(213,287,27,152,-6.2)],'Shadow',.114,base=249)
    band(H+'/Lip',[(229,303,30,152,-5.4),(231,305,31,152,-4),(231,305,31,152,-1.7),
      (228,302,29,152,0),(201,161,21,97,0),(196,157,19,97,-2),
      (196,157,19,97,-10),(212,285,26,152,-10)],'Lip',.114,base=249)
    contact(H,'Base',(0,152,75),(226,299,150))
    contact(H,'Rear',(0,241,209),(227,126,121))
    contact(H,'Front',(0,10,198),(185,18,101))
    for sign,label in [(-1,'Left'),(1,'Right')]:
        contact(H,label,(sign*106,96,203),(17,173,110),(TILT,0,0))
        contact(H,label+'Bend',(sign*94,17,198),(25,14,99),(0,0,sign*43))
        vent(sign)
        cyl(H+'/Boss'+label,(sign*117,183,228),10,10,'IceWhite','X')
        cyl(H+'/Pin'+label,(sign*124,183,228),6.9,5,'Mirror','X')
        box(H+'/Handle'+label,(sign*120,241,214),(6,127,19),'IceWhite',2.6,(-13,0,0))
        contact(H,label+'Grip',(sign*120,241,214),(6,127,19),(-13,0,0))
    box(H+'/HandleBridge',(0,308,201),(224,7,19),'IceWhite',3)
    for i in [-1,1]:
        box(H+('/CornerL' if i<0 else '/CornerR'),(i*115,303,201),(16,7,19),'IceWhite',3,(0,0,-i*44))
    # Low front badge and the loop around the wordmark, as seen in photo 3.
    e.FONT.update({'d':'46 40:43 34 14 03 01 10 30 41','a':'00 01 12 42:04 34 43 40:00 30 41'})
    e.label(H+'/Maker','Midea',(1,-.45,39),7.5,32,.67,'Letters')
    e.ink(H+'/Swirl',[e.arc(-10,39,8.5,53,316)],.6,'Letters',lambda x,z:(x,-.54,z))
    # Real clearance down to the removable basket's perforated floor.
    band(H+'/Basket',[(182,138,22,96,151),(194,154,19,97,241),(192,152,19,97,244),
                      (187,147,18,97,244),(176,133,18,96,151)],'Bin')
    band(H+'/Liner',[(201,160,20,97,240),(202,162,20,97,246),
           (195,155,19,97,246),(191,151,18,97,242)],'Lip')
    rings(H+'/InnerWall',[[(x,y,top(y)-3 if upper else 239)
                  for x,y in outline(w,d,20,97)] for w,d,upper in
                  [(201,161,False),(201,161,True),(199,159,True),(199,159,False)]],
                  'Bin',(0,0,0),closed=True)
    box(H+'/Sump',(0,94,150),(182,140,3),'Inner',18)
    e.perforated(H+'/BasketFloor',outline(180,135,18,96),
      [e.loop(x-1.65,x+1.65,y-10,y+10,1.5) for x in range(-72,73,9) for y in range(49,145,25)],152,155,'Lip')
    contact(H,'Floor',(0,95,152),(182,138,6))
    for side,label in [(-1,'L'),(1,'R')]:
        # White insert with a real finger slot and short vertical drain slits.
        plate=group(H+'/Handhold'+label,(side*87,86,197),(90,0,90))
        grip=e.loop(-23,23,14,28,6.9)
        dense=[]
        for (x,y),(xx,yy) in zip(grip,grip[1:]+grip[:1]):
            n=max(1,int(abs(xx-x)/3))
            dense.extend((x+(xx-x)*k/n,y+(yy-y)*k/n) for k in range(n))
        e.perforated(plate+'/Insert',outline(89,82,8),
            [dense]+[e.loop(t-1.6,t+1.6,-34,5,1.5) for t in (-30,-15,0,15,30)],-1,1,'Lip')
        contact(H,'Inner'+label,(side*89,96,199),(6,134,93))
    box(H+'/Ejector',(0,174,237),(176,18,48),'Inner',4)
    box(H+'/Slot',(0,164,251),(148,4,16),'Slate',1.5)
    ramp=group(H+'/Ramp',(0,144,234),(19,0,0))
    e.perforated(ramp+'/Comb',outline(158,51,5),[e.loop(x-1.8,x+1.8,-18,18,1.6) for x in range(-70,71,10)],-2,2,'Lip')
    box(ramp+'/Edge',(0,-24,-3),(157,4,9),'Bin',1.3)
    for i,x in enumerate([-61,-20,20,61]):box(ramp+'/Tab'+str(i),(x,-21,-10),(9,7,18),'Bin',1)
    contact(H,'Ramp',(0,145,231),(158,51,9),(19,0,0))
    contact(H,'Ejector',(0,171,236),(176,15,49))
    # Hinges flank the raised control panel.
    band(H+'/BackPanel',[(228,98,17,253,267),(230,99,18,253,270),(230,99,19,253,288),
            (228,97,19,253,291),(224,93,18,253,292)],'IceWhite',closed=False)
    contact(H,'Panel',(0,253,280),(225,98,24))
    box(H+'/PanelTrim',(0,250,293),(175,49,4),'Mirror',24)
    box(H+'/PanelGlass',(0,250,295),(171,45,3),'Slate',22)
    for i,x in enumerate([-46,45]):
        box(H+'/Button'+str(i),(x,250,296.6),(14,12,.24),'Ink',3.8)
        box(H+'/Inset'+str(i),(x,250,296.76),(12.7,10.7,.18),'Slate',3)
    ink=group(H+'/Icons',(0,250,296.98),(-90,0,0))
    e.ink(ink+'/Power',[e.arc(45,0,3.5,-55,235),[(45,-4),(45,0)]],.55,'Ink')
    e.ink(ink+'/Mode',[[(-49,-2),(-47,1),(-45,-2),(-43,1)]],.7,'Ink')
    for i in range(5):
        x,y=[(-23,5),(-1,5),(20,5),(-12,-7),(10,-7)][i]
        cyl(H+f'/Light{i}',(x,250+y,296.9),1.6,.6,'LED' if i in [1,2] else 'Shadow')
        for j in range(3):
            box(H+f'/Dash{i}_{j}',(x-2.4+j*2.4,246+y,296.65),(1.7,1,.22),'Ink',.38)
    box(H+'/HingeApron',(0,201,273.5),(197,11,7),'IceWhite',2)
    cyl(H+'/RearChannel',(0,186,269.5),1.35,184,'Shadow','X')
    for side,label in [(-1,'L'),(1,'R')]:
        box(H+'/Seat'+label,(side*104,198,278),(18,28,23),'IceWhite',3)
        cyl(H+'/Axle'+label,(side*94,186,279.35),2.3,19,'SatinSilver','X')
        cyl(H+'/Bolt'+label,(side*105,164,267.92),3.3,.85,'Mirror')
        for a in (0,90):
            box(H+'/Cross'+label+str(a),(side*105,164,268.37),(3.2,.65,.15),'Trim',.2,(6.5,0,a))
        cyl(H+'/ChutePin'+label,(side*58,165,251),3,14,'IceWhite','X')

def lid():
    group(L,PIVOT)
    p=g.stage.GetPrimAtPath(L)
    P.RigidBodyAPI.Apply(p)
    mass=P.MassAPI.Apply(p)
    mass.CreateMassAttr(.19)
    mass.CreateCenterOfMassAttr((0,-.09,-.009))
    mass.CreateDiagonalInertiaAttr((.00065,.00085,.00148))
    mass.CreatePrincipalAxesAttr(Gf.Quatf(Gf.Rotation(Gf.Vec3d.XAxis(),TILT).GetQuat()))
    f=group(L+'/Window',(0,0,0),(TILT,0,0))
    # The open-lid photos show a continuous lip, no opaque pull bar.
    band(f+'/Frame',[(218,175,25,-91.5,-8.4),(221,178,26,-91.5,-7),(221,178,26,-91.5,7),
        (219,176,25,-91.5,8),(215,172,23,-91.5,8),(215,172,23,-91.5,-4.8),
        (177,135,17,-91.5,-4.8),(177,135,17,-91.5,-8.4)],'Ridge')
    box(f+'/Glass',(0,-91.5,-6.4),(180,138,3.5),'Clear',18)
    band(f+'/InnerBead',[(181,139,18,-91.5,-4.9),(180,138,18,-91.5,-3.5),
                           (177,135,17,-91.5,-3.5),(177,135,17,-91.5,-4.9)],'Tint')
    band(f+'/Outline',[(221,178,26,-91.5,6.9),(221,178,26,-91.5,7.6),
                         (219,176,25,-91.5,7.6),(219,176,25,-91.5,6.9)],'Tint')
    box(f+'/HingeRail',(0,-3,-2),(169,6,11),'Ridge',2)
    contact(f,'Pane',(0,-92,-6.3),(198,148,4))
    contact(f,'Lip',(0,-176,0),(168,9,16))
    contact(f,'Rear',(0,-10,0),(174,10,15))
    for i,label in [(-1,'L'),(1,'R')]:
        contact(f,label,(i*104,-90,0),(12,132,15))
        contact(f,label+'Bend',(i*96,-166,0),(28,12,15),(0,0,i*45))
        box(f+'/SideTab'+label,(i*110,-131,.2),(3.6,17,9),'Ridge',1.6)
        contact(f,label+'Tab',(i*110,-131,0),(4,17,9))
        cyl(L+'/Barrel'+label,(i*86,0,0),6.5,16,'Ridge','X')
        box(f+'/Ear'+label,(i*86,-4,-.3),(16,18,15),'Ridge',2)
        box(f+'/Rib'+label,(i*79,-7,-.75),(2,22,15),'Tint',.8)
    for name,opacity in [('Clear',.025),('Ridge',.12),('Tint',.35)]:
        shader=Sh.Shader.Get(g.stage,g.mats[name].GetPath().AppendChild('Preview'))
        shader.CreateInput('opacity',Sdf.ValueTypeNames.Float).Set(opacity)
        shader.CreateInput('ior',Sdf.ValueTypeNames.Float).Set(1.08)
    Sh.Shader.Get(g.stage,g.mats['LED'].GetPath().AppendChild('Preview')).CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f).Set((1.7,.12,.02))
    joint=P.RevoluteJoint.Define(g.stage,A)
    joint.CreateBody0Rel().SetTargets([H])
    joint.CreateBody1Rel().SetTargets([L])
    joint.CreateAxisAttr('X')
    joint.CreateLocalPos0Attr(Gf.Vec3f(*PIVOT)*.001)
    joint.CreateLocalPos1Attr((0,0,0))
    for rotation in [joint.CreateLocalRot0Attr(),joint.CreateLocalRot1Attr()]:
        rotation.Set(Gf.Quatf(0,0,0,1))
    joint.CreateLowerLimitAttr(0)
    joint.CreateUpperLimitAttr(OPEN)
    joint.CreateCollisionEnabledAttr(False)
    joint.CreateExcludeFromArticulationAttr(True)
    # Viscous resistance only. No spring or position servo fighting the hand.
    d=P.DriveAPI.Apply(joint.GetPrim(),'angular')
    d.CreateTypeAttr('force')
    d.CreateStiffnessAttr(0)
    d.CreateDampingAttr(.001)
    d.CreateTargetVelocityAttr(0)


# Loose objects. Keep the name Lid for the existing replay and animation tools.
g.palette.update({'ScoopABS':('f5ebd8',.27,.02),'ScoopInset':('efe5ce',.38,0),
                  'Takeaway':('222329',.39,.02),'LidBead':('28292e',.26,.03)})

def body(name,xyz,yaw,grams):
    path=g.group('/Props/'+('Lid' if name=='CupLid' else name),xyz,(0,0,yaw))
    prim=g.stage.GetPrimAtPath(path)
    P.RigidBodyAPI.Apply(prim)
    P.MassAPI.Apply(prim).CreateMassAttr(grams*.001)
    mat=Sh.Material.Define(g.stage,'/Props/Contact'+name)
    phys=P.MaterialAPI.Apply(mat.GetPrim())
    phys.CreateStaticFrictionAttr(.7)
    phys.CreateDynamicFrictionAttr(.55)
    phys.CreateRestitutionAttr(.02)
    Sh.MaterialBindingAPI.Apply(prim).Bind(mat,materialPurpose='physics')
    return path

def scoop():
    p=body('IceScoop',(236,516,.6),-3,34)
    # Moving in -X around the lip and back inside. The two end caps form
    # opposite faces of the back wall, leaving a hollow, open square mouth.
    layers=[]
    for x,w,b,t,r in [(30,49,8,65,6),(29,55,5,68,7),(26,62,2,71,8),
          (21,66,0,73,9),(16,67,0,73.5,9),(-24,72,0,76,10),
          (-31,73,0,76,10),(-32,73,.3,75.7,10),(-32.5,72,.65,75.35,9.6),
          (-32.5,70,1.6,74.4,8.5),(-31.8,68.6,2.2,73.8,8),
          (-24,67.6,2.2,73.8,7.8),(16,62.6,2.2,71.3,7),
          (21,61.6,2.2,70.8,7),(24.5,58,4,69,6),(26.5,54,6,67,5.5),
          (27.6,48,9,64,5)]:
        layers.append([(x,-u,v) for u,v in e.loop(-w/2,w/2,b,t,r,10)])
    g.rings(p+'/Bucket',layers,'ScoopABS',(0,0,0))
    # C-shaped grip. In the bent part the cross section follows the path normal.
    def rail(name,offset,width,thickness,color):
        layers=[]
        for cx,cz,t in [(-21,73,0),(-21,80,0),(-21,98,0)]+[
             (-8-13*cos(i*pi/32),98+13*sin(i*pi/32),i*pi/32) for i in range(1,17)
             ]+[(32,111,pi/2),(36,111,pi/2),(37,111,pi/2)]:
            end=0.65 if cx==37 else 0
            w=width/2-end
            d=thickness/2-end
            section=e.loop(-d,d,-w,w,min(d*.95,2.2))
            layers.append([(cx+(a-offset)*cos(t),y,cz-(a-offset)*sin(t)) for a,y in section])
        g.rings(p+'/'+name,layers,color,(0,0,0))
    rail('Grip',0,29,6.2,'ScoopABS')
    g.box(p+'/GripInset',(13.5,0,114.1),(40,24,.5),'ScoopInset',2)
    for sign,side in [(-1,'Near'),(1,'Far')]:
        g.box(p+'/Edge'+side,(13.5,sign*13,114.7),(46,2.4,2),'ScoopABS',1.1)
    g.box(p+'/Stop',(35.5,0,114.7),(2.8,28,2),'ScoopABS',1.3)
    g.box(p+'/Socket',(-21,0,75.6),(11,31,4),'ScoopABS',3)
    def hit(name,pos,size,angle=(0,0,0)):
        g.box(p+'/Hit'+name,pos,size,None,angles=angle,hit=True)
    hit('Floor',(-4,0,1.25),(56,58,2.5))
    hit('Roof',(-4,0,73.3),(56,58,2.8),(0,3,0))
    hit('Back',(28,0,36.5),(3.7,55,58))
    for sign,side in [(-1,'Near'),(1,'Far')]:
        hit(side,(-4,sign*33.2,37),(57,2.8,59),(0,0,-sign*3.4))
        for edge,z,tilt in [('Low',4.9,-sign*45),('High',69.5,sign*45)]:
            hit(side+edge,(-4,sign*29.9,z),(56,3,11),(tilt,0,-sign*3.4))
    hit('Stem',(-21,0,86.5),(6.4,29,25))
    for i in range(4):
        t=(i+.5)*pi/8
        hit('Curve'+str(i),(-8-13*cos(t),0,98+13*sin(t)),(6.3,29,5.35),(0,(i+.5)*22.5,0))
    hit('Handle',(14.5,0,111.5),(45,29,7.2))

def cap():
    # Ruler photo, local scale about 34 to 35 pixels per cm. Rounding the
    # outside dimension to 83.6 mm allows a slight clearance on an 81.2 mm roll.
    p=body('CupLid',(93,596,.55),-12,4)
    g.palette.update({'SatinBlack':('28292d',.33,.04),'Stamp':('34363a',.36,.02)})
    g.lathe(p+'/Skirt',(0,0,0),[(41.33,0),(41.8,.38),(41.8,1.52),(41.55,2.1),
        (41.48,5.2),(41.23,6.78),(40.7,7.4),(39.1,7.8),(37.9,8.05),
        (37.15,8.6),(36.8,12.9),(36.4,13.7),(35.5,14.25),(34.9,14.4),
        (28.65,14.4),(28.18,14.1),(27.4,12.55),(27.15,12.25),(26.8,12.18),
        (26.7,11.55),(27.75,11.7),(28.9,13.5),(35.5,13.5),(36.1,12.8),
        (36.5,8.05),(37.7,7.1),(40.82,6.75),(40.92,.4)],'Takeaway',True)
    g.lathe(p+'/LowerBead',(0,0,0),[(41.44,1.55),(41.8,1.67),(41.78,2.12),
        (41.42,2.31)],'LidBead',True)
    g.lathe(p+'/InsetRing',(0,0,0),[(26.3,11.7),(27,11.8),(27.5,12.6),
        (27.3,13.15),(26.85,13.35),(26.4,13.1),(25.95,12.2)],'LidBead',True)
    outer=[(27*cos(i*pi/72),27*sin(i*pi/72)) for i in range(144)]
    drink=e.loop(-5,5,-23.3,-12.4,1.4)
    e.perforated(p+'/Deck',outer,[drink],11.5,12.18,'Takeaway')
    def dshape(r,z):
        return [(r*cos(i*pi/72),.75+r*sin(i*pi/72),z) for i in range(73)]
    g.rings(p+'/HalfMoon',[dshape(r,z) for r,z in [(25,12.14),(24.7,12.65),
        (24.1,12.9),(23.65,12.73),(23.4,12.16)]],'LidBead',(0,0,0),closed=True)
    g.box(p+'/Divider',(0,.79,12.44),(49,.95,.59),'LidBead',.45)
    def badge(x,y,z,w,d,r):
        return [(x+u,y+v,z) for u,v in e.loop(-w/2,w/2,-d/2,d/2,r)]
    g.rings(p+'/SpoutFrame',[badge(0,y,z,w,d,r) for y,z,w,d,r in
        [(-17,12.05,19.6,16.6,2),(-17,13.08,19.1,16.2,2),(-17.1,13.4,18.4,15.8,2),
         (-17.9,13.4,10.5,11.65,1.7),(-17.9,12.04,10,11.1,1.6)]],
         'LidBead',(0,0,0),closed=True)
    # Fold-back rectangular drinking tab shown closed, modeled with the lid.
    g.box(p+'/Flap',(0,-18.08,12.58),(9.85,11.06,1.38),'Takeaway',1.5)
    g.box(p+'/TabBridge',(0,-25.9,13.52),(10,6.8,1.28),'Takeaway',.9,(-13,0,0))
    g.box(p+'/HingeBar',(0,-25.8,14.42),(21,1.32,1.3),'LidBead',.61)
    g.box(p+'/PressPad',(0,-29.65,14.91),(11.2,4.32,2.17),'SatinBlack',1.66)
    for i,x in enumerate([-10.6,10.6]):
        g.box(p+'/Score'+str(i),(x,-27,14.43),(.73,9.5,.4),'LidBead',.33)
    # Subtle raised marks; small illegible codes omitted.
    def arc(u,v):
        t=pi/2-u/20.7
        return ((20.7+v)*cos(t),(20.7+v)*sin(t),0)
    e.label(p+'/Warning','CAUTION CONTENTS HOT',(0,0,12.28),2.72,55,.41,'Stamp',arc)
    e.ink(p+'/Recycle',[[(-18,-9),(-15,-4),(-12,-9),(-18,-9)]],.48,'Stamp',lambda x,y:(x,y,12.28))
    # A clear throat, with a shoulder for the cup's rolled rim.
    for i in range(32):
        t=2*pi*i/32
        for kind,r,z,w,d,h in [('Rim',41.38,3.5,.83,8.14,7),('Seat',38.6,7.46,5.4,7.65,1.2),
                               ('Crown',36.5,10.9,1,7.18,6)]:
            path=p+f'/{kind}Hit{i:02}'
            g.box(path,(r*cos(t),r*sin(t),z),(w,d,h),None,angles=(0,0,i*11.25),hit=True)
            g.stage.GetPrimAtPath(path).GetAttribute('physxCollision:contactOffset').Set(.00014)
    g.cyl(p+'/DeckHit',(0,0,12.78),36.3,2.5,None,hit=True)
    g.box(p+'/PadHit',(0,-29.6,14.8),(11.2,4.32,2.1),None,hit=True)


def build_ice():
    """Optional visual ice, with no rigid bodies or colliders."""
    rng=random.Random(31)
    root=g.new('coffee_ice.usdc','/IceDisplay')
    g.palette.update({'Frost':('e5edf3',.15,.02),'Water':('edf1f2',.07,.015),
                      'Crystal':('dce6ec',.04,.02)})
    # Closed outside with rounded end, annular mouth and a blind central bore.
    profile=[(.55,-14),(4,-13.4),(7.4,-11.6),(9.9,-9),(11.3,-6),(11.9,-2),
             (12.2,9),(12,12),(11.2,13),(10.4,13.4),(7.9,13.4),(7.2,12.8),
             (6.6,11),(5.9,-2),(5.4,-4),(4,-6),(2,-7),(.55,-7.4)]
    for layer in range(3):
        for i in range(6):
            for j in range(4 if layer<2 else 3):
                x=(i-2.5)*26+rng.uniform(-2,2)
                y=45+j*26+rng.uniform(-2.5,2.5)+(i%2)*4
                z=170+26*layer+rng.uniform(-2,2)
                tilt=rng.uniform(15,145) if layer<2 else rng.uniform(5,103)
                g.lathe(root+f'/Piece_{layer}_{i}_{j}',(x,y,z),profile,
                        rng.choice(['Crystal','Water','Frost']),False,(tilt,0,rng.uniform(-180,180)))
    for mat,alpha in [('Crystal',.26),('Water',.36),('Frost',.55)]:
        shader=Sh.Shader.Get(g.stage,g.mats[mat].GetPath().AppendChild('Preview'))
        shader.CreateInput('opacity',Sdf.ValueTypeNames.Float).Set(alpha)
        shader.CreateInput('ior',Sdf.ValueTypeNames.Float).Set(1.12)
        # Approximate the bright scattered return of ice in the shadow of the bin.
        k={'Frost':.38,'Water':.32,'Crystal':.28}[mat]
        shader.CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f).Set((k*.94,k*.975,k))
    e.finish_surfaces()
    g.stage.GetRootLayer().Save()


def build():
    root = g.new('coffee_props.usdc', '/Props')
    group(ICE, (301, 566, 0), (0, 0, -4))
    cup_rack()
    housing()
    lid()
    scoop()
    cap()
    cups.tray_cup(root)
    e.finish_surfaces()
    g.stage.GetRootLayer().Save()
    build_ice()
    cups.build()


if __name__ == '__main__':
    build()
