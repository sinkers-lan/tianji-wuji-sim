"""Build the Wuji coffee workcell. Run with Isaac Sim python.sh and OpenUSD.
Geometry inputs are millimetres; scene outputs are metres. No hardware I/O.
"""
import math
from pathlib import Path

from pxr import Gf, Usd, UsdGeom as G, UsdPhysics as P, UsdShade as Sh, Sdf

ROOT = Path(__file__).resolve().parent
# Height above the table of the detailed ECAM tray and its cup support.
# Estimated by comparing the same cup on the tray and on the table.
TRAY_HEIGHT = 37.
PI = math.pi
cos, sin = math.cos, math.sin
# sRGB, roughness, metallic
palette = {
    "silver": ("bdbfbf", .36, .38), "steel": ("aeb1b6", .26, .68),
    "satin": ("86898e", .39, .46), "chrome": ("d9dbdf", .20, .75),
    "coal": ("24252a", .38, .05), "glass": ("15181e", .21, .12),
    "rubber": ("333339", .64, 0), "line": ("777c83", .38, .36),
    "white": ("f2eee1", .64, 0), "kraft": ("c99556", .76, 0),
    "cream": ("e3dfcb", .70, 0), "shell": ("ebebeb", .47, .04),
    "smoke": ("98a4ae", .27, .34), "red": ("ab2e25", .38, 0),
}


def at(obj, xyz, angles=None):
    obj.AddTranslateOp().Set(Gf.Vec3d(*(v * .001 for v in xyz)))
    if angles:
        obj.AddRotateXYZOp().Set(Gf.Vec3f(*angles))
    return obj


def group(path, xyz=(0,0,0), angles=None):
    at(G.Xform.Define(stage, path), xyz, angles)
    return path


def new(name, root):
    global stage, mats
    stage = Usd.Stage.CreateNew(str(ROOT / name))
    G.SetStageUpAxis(stage, G.Tokens.z)
    G.SetStageMetersPerUnit(stage, 1)
    group(root)
    stage.SetDefaultPrim(stage.GetPrimAtPath(root))
    mats = {}
    return root


def draw(obj, color):
    if color is None:
        obj.CreateVisibilityAttr(G.Tokens.invisible)
        return
    hexcode, rough, metal = palette[color]
    rgb = tuple((int(hexcode[i:i+2],16)/255)**2.2 for i in (0,2,4))
    obj.CreateDisplayColorAttr([rgb])
    if color not in mats:
        m = Sh.Material.Define(stage, str(stage.GetDefaultPrim().GetPath())+'/Looks/'+color)
        sh = Sh.Shader.Define(stage, m.GetPath().AppendChild('Preview'))
        sh.CreateIdAttr('UsdPreviewSurface')
        for key, typ, val in [('diffuseColor',Sdf.ValueTypeNames.Color3f,rgb),
                              ('roughness',Sdf.ValueTypeNames.Float,rough),
                              ('metallic',Sdf.ValueTypeNames.Float,metal)]:
            sh.CreateInput(key,typ).Set(val)
        m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(),'surface')
        mats[color] = m
    Sh.MaterialBindingAPI.Apply(obj.GetPrim()).Bind(mats[color])


def collision(obj, hull=False):
    p = obj.GetPrim()
    P.CollisionAPI.Apply(p)
    if hull:
        P.MeshCollisionAPI.Apply(p).CreateApproximationAttr('convexHull')
    # Use small offsets for thin rims. No extra global collision filters.
    p.AddAppliedSchema('PhysxCollisionAPI')
    p.CreateAttribute('physxCollision:contactOffset', Sdf.ValueTypeNames.Float, False).Set(.0005)
    p.CreateAttribute('physxCollision:restOffset', Sdf.ValueTypeNames.Float, False).Set(0.)


def mesh(path, vertices, faces, color, xyz=(0,0,0), angles=None, hit=False):
    obj = at(G.Mesh.Define(stage,path), xyz, angles)
    pts = [tuple(v*.001 for v in pt) for pt in vertices]
    obj.CreatePointsAttr(pts)
    obj.CreateExtentAttr([tuple(map(min,zip(*pts))),tuple(map(max,zip(*pts)))])
    obj.CreateFaceVertexCountsAttr([len(f) for f in faces])
    obj.CreateFaceVertexIndicesAttr([i for f in faces for i in f])
    obj.CreateSubdivisionSchemeAttr('none')
    draw(obj,color)
    if hit:
        collision(obj, True)
    return obj


def rings(path, layers, color, xyz, angles=None, hit=False, closed=False):
    n=len(layers[0])
    faces=[]
    for j in range(len(layers) if closed else len(layers)-1):
        a=j*n
        b=((j+1)%len(layers))*n
        for i in range(n):
            k=(i+1)%n
            faces.append((a+i,a+k,b+k,b+i))
    if not closed:
        end=n*(len(layers)-1)
        faces.extend((tuple(reversed(range(n))),tuple(range(end,end+n))))
    return mesh(path, [v for layer in layers for v in layer],faces,color,xyz,angles,hit)


def box(path, xyz, size, color, radius=0, angles=None, hit=False):
    w,d,h=size
    if not radius:
        obj=at(G.Cube.Define(stage,path),xyz,angles)
        obj.CreateSizeAttr(1.)
        obj.AddScaleOp().Set(Gf.Vec3f(*(v*.001 for v in size)))
        draw(obj,color)
        if hit:
            collision(obj)
        return
    r=min(radius,w/2-.01,d/2-.01)
    b=min(1.8, r*.7, h*.3)
    layers=[]
    for z,inset in [(-h/2,b),(-h/2+b,0),(h/2-b,0),(h/2,b)]:
        pts=[]
        for k,(sx,sy) in enumerate([(1,1),(-1,1),(-1,-1),(1,-1)]):
            for i in range(7):
                t=(k+i/6)*PI/2
                pts.append((sx*(w/2-r)+(r-inset)*cos(t),sy*(d/2-r)+(r-inset)*sin(t),z))
        layers.append(pts)
    rings(path,layers,color,xyz,angles,hit)


def cyl(path, xyz, r, h, color, axis='Z', hit=False):
    obj=at(G.Cylinder.Define(stage,path),xyz)
    obj.CreateRadiusAttr(r*.001)
    obj.CreateHeightAttr(h*.001)
    obj.CreateAxisAttr(axis)
    draw(obj,color)
    if hit:
        collision(obj)


def lathe(path, xyz, profile, color, closed=False, angles=None):
    layers=[[(r*cos(i*PI/36),r*sin(i*PI/36),z) for i in range(72)] for r,z in profile]
    rings(path,layers,color,xyz,angles,closed=closed)


def build_machine():
    # Origin is the midpoint of the front edge of the drip tray at table level.
    root=new('coffee_machine.usdc','/Machine')
    stage.GetDefaultPrim().SetDocumentation('Approximate RGB-D geometry for DeLonghi ECAM23.420.SB, with the original ECAM23.210 reference shape retained for comparison.')
    case=group(root+'/Case')
    box(case+'/Chassis',(0,261,157),(238,338,314),'silver',14,hit=True)
    box(case+'/Plinth',(0,260,6),(230,334,12),'coal',11)
    box(case+'/Shoulder',(0,260,314),(235,333,15),'silver',15,hit=True)
    box(case+'/CupWarmer',(0,172,322),(204,121,3),'steel',8)
    for i in range(10):
        for j in range(3):
            cyl(case+f'/Vent{i}_{j}',((i-4.5)*19,136+j*34,323.7),1.8,.7,'coal')
    box(case+'/HopperBase',(0,327,330),(218,194,20),'line',13,hit=True)
    box(case+'/BeanLid',(0,327,341),(219,197,8),'coal',14,hit=True)
    box(case+'/Inset',(0,328,345),(200,175,1),'rubber',12)
    box(case+'/Handle',(0,302,345.7),(70,48,1.4),'glass',6)
    for i in range(5):
        box(case+f'/Grip{i}',(0,288+i*7,346.6),(54,2,.6),'line')
    for side in (-1,1):
        k='Left' if side<0 else 'Right'
        box(case+'/'+k+'Inlay',(side*119,278,119),(1,260,214),'smoke')
        for i in range(15):
            box(case+f'/{k}Vent{i}',(side*119.3,193+i*12,271),(.7,4,42),'line')
    for i,x in enumerate([-58,58]):
        box(case+f'/Seam{i}',(x,91.8,113),(.9,.7,170),'line')
    box(case+'/WaterDoor',(84,91.7,192),(66,1,1.3),'line')
    face=group(root+'/Controls',(0,69,248),(-8,0,0))
    box(face+'/Housing',(0,9,0),(117,44,117),'silver',6,hit=True)
    box(face+'/Bezel',(0,-13,0),(103,109,3),'satin',5,(90,0,0))
    box(face+'/Panel',(0,-15,0),(98,103,2),'glass',5,(90,0,0))
    for i in range(6):
        x=(-33,33)[i//3]
        z=2-(i%3)*19
        cyl(face+f'/ButtonTrim{i}',(x,-16.5,z),7.45,1.5,'line','Y')
        cyl(face+f'/Button{i}',(x,-17.5,z),6.6,1,'coal','Y')
        box(face+f'/KeyMark{i}',(x,-18.2,z),(5,.4,2),'cream')
    for i in range(5):
        box(face+f'/Light{i}',(-26+13*i,-16.2,27),(5,.4,2.4),'rubber')
    cyl(face+'/DialBezel',(0,-18,-16),17,4,'chrome','Y')
    cyl(face+'/Dial',(0,-23,-16),14,8,'coal','Y',True)
    for i in [-1,1]:
        cyl(face+('/BeanA' if i<0 else '/BeanB'),(i*3,-27.2,-16),2.6,.6,'cream','Y')
    box(case+'/Badge',(86,91,284),(44,13,2),'satin',6,(90,0,0))
    box(case+'/BadgeInner',(86,89.6,284),(39,9,1),'steel',4,(90,0,0))
    for i in range(8):
        box(case+f'/Stamp{i}',(73+i*3.6,88.9,284),(1.7,.4,3+i%3),'cream')
    wand=group(root+'/SteamWand',(-94,65,0))
    cyl(wand+'/Valve',(0,22,284),10,19,'chrome','Y')
    box(wand+'/ValveLever',(0,9,289),(5,10,23),'steel',2)
    box(wand+'/Arm',(0,14,246),(24,38,24),'steel',7,hit=True)
    cyl(wand+'/Socket',(0,0,235),13,34,'chrome',hit=True)
    cyl(wand+'/Sleeve',(0,0,208),12,20,'rubber',hit=True)
    for i in range(4):
        cyl(wand+f'/Rib{i}',(0,0,201+5*i),12.7,2,'coal')
    cyl(wand+'/Tube',(0,0,160),9.7,76,'chrome',hit=True)
    cyl(wand+'/Tip',(0,0,123),8,5,'coal')
    out=group(root+'/Dispenser')
    box(out+'/Slider',(0,67,183),(72,53,38),'coal',6,hit=True)
    box(out+'/Fascia',(0,39,181),(70,8,29),'steel',3,hit=True)
    box(out+'/FingerPull',(0,34,183),(42,5,9),'glass',2)
    for i in (-1,1):
        cyl(out+('/L' if i<0 else '/R'),(i*18,54,161),6,18,'chrome',hit=True)
        cyl(out+('/HoleL' if i<0 else '/HoleR'),(i*18,54,151.9),3,.6,'glass')
    tray=group(root+'/DripTray')
    box(tray+'/Base',(0,53,12),(234,106,24),'silver',22,hit=True)
    box(tray+'/Border',(0,52,24),(226,99,2),'coal',18)
    box(tray+'/Plate',(0,52,25.5),(222,96,3),'steel',17)
    box(tray+'/Support',(0,52,25.5),(220,94,3),None,hit=True)
    for i in range(5):
        for j in (-1,1):
            box(tray+f'/Slot{i}_{j+1}',(j*44,21+i*14,27.1),(66,3.6,.4),'coal',1.7)
    cyl(tray+'/Float',(-93,48,27.1),7,1,'glass')
    cyl(tray+'/Level',(-93,48,27.65),3,.5,'red')
    stage.GetRootLayer().Save()

def shell(path, r0, r1, z0, z1, thickness, n=16):
    """Convex sectors leave the cup or lid interior free for contact."""
    for i in range(n):
        layers=[]
        for r,z in [(r0,z0),(r1,z1)]:
            layers.append([(a*cos(t),a*sin(t),z) for a,t in [
                (r,2*PI*i/n),(r,2*PI*(i+1)/n),
                (r-thickness,2*PI*(i+1)/n),(r-thickness,2*PI*i/n)]])
        rings(path+f'/Wall{i}',layers,None,(0,0,0),hit=True)


def rigid(path, grams):
    p=stage.GetPrimAtPath(path)
    P.RigidBodyAPI.Apply(p)
    P.MassAPI.Apply(p).CreateMassAttr(grams*.001)


def build_props():
    root=new('coffee_props.usdc','/Props')
    # Rightward and away from robot are +X and +Y. Origin on table.
    cup=group(root+'/Cup',(-116,610,TRAY_HEIGHT+.6))
    rigid(cup,9)
    lathe(cup+'/Kraft',(0,0,0),[(28,0),(29,1),(39,94),(39,96),(37.6,96),(27.4,2),(27,1)],'kraft',True)
    lathe(cup+'/Liner',(0,0,0),[(27.3,2),(37.55,95),(37.35,95),(27,2)],'white',True)
    lathe(cup+'/Lip',(0,0,0),[(38,93),(40,94),(40.3,96),(39.2,97.5),(37.4,97.5),(36.8,96),(37.4,93)],'white',True)
    cyl(cup+'/Foot',(0,0,1.5),28.5,3,'cream',hit=True)
    shell(cup,29,40,1,97.5,2)
    lid=group(root+'/Lid',(98,537,.6))
    rigid(lid,4)
    lathe(lid+'/Skirt',(0,0,0),[(44,0),(44,2),(42.7,3),(42.4,8),(40.8,10),(40.6,8),(41.3,1),(42,0)],'coal',True)
    lathe(lid+'/Cap',(0,0,0),[(41,8),(41,10),(39,11),(38,15),(35,16),(34,13),(31,11)],'coal')
    cyl(lid+'/TopContact',(0,0,11),40.7,4,None,hit=True)
    shell(lid,44,42.5,0,10,1.6)
    box(lid+'/Sip',(0,-34,16),(12,3,.5),'glass',1)
    rack=group(root+'/CupRack',(-329,714,0))
    cyl(rack+'/Foot',(0,0,4),65,8,'shell',hit=True)
    cyl(rack+'/Base',(0,0,98),57,182,'shell',hit=True)
    cyl(rack+'/Shoulder',(0,0,194),64,13,'shell',hit=True)
    cyl(rack+'/Stack',(0,0,264),39.8,130,'cream')
    for i in range(19):
        cyl(rack+f'/Lip{i}',(0,0,208+i*6.5),42,3,'white')
    for i in range(4):
        t=i*PI/2
        cyl(rack+f'/Rail{i}',(47*cos(t),47*sin(t),307),2,219,'shell')
    cyl(rack+'/Cover',(0,0,420),54,11,'shell')
    cyl(rack+'/Collision',(0,0,313),53,225,None,hit=True)
    ice=group(root+'/IceMaker',(281,544,0))
    box(ice+'/Body',(0,153,129),(231,306,258),'shell',28,hit=True)
    box(ice+'/Rim',(0,151,260),(235,307,9),'white',26,hit=True)
    box(ice+'/Lid',(0,98,269),(217,181,12),'smoke',24,hit=True)
    box(ice+'/Window',(0,96,274),(187,146,5),'satin',18)
    for i in range(12):
        box(ice+f'/Bar{i}',(-77+i*14,101,277),(4,107,2),'line',1)
    box(ice+'/Back',(0,240,284),(232,130,52),'shell',19,hit=True)
    box(ice+'/Keys',(0,232,311),(151,43,4),'glass',20)
    for i in range(4):
        cyl(ice+f'/Icon{i}',(-48+i*32,232,313.2),4,.5,'satin')
    for i in range(13):
        box(ice+f'/Vent{i}',(-116,97+i*10,120),(1,4,71),'satin')
    stage.GetRootLayer().Save()


if __name__ == '__main__':
    build_machine()
    build_props()
    from build_ecam23420 import build as build_detailed_machine
    build_detailed_machine()
