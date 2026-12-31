"""One paper cup design for the nested dispenser and the ECAM tray. Dimensions in mm."""
from math import sin,cos,pi
import numpy as np
from pxr import Usd,UsdGeom as G,UsdPhysics as P,UsdShade as Sh,Gf,Sdf
import build_coffee as g
import build_ecam23420 as e
from build_coffee import group,lathe,rings,cyl
g.palette.update({'Paper':('e2a24d',.74,0),'Liner':('fff5df',.67,0),'Roll':('fff7e8',.57,0),
                  'Tab':('ece1c7',.46,0)})
ROOT='/Dispenser'
COUNT=4
PITCH=8.45
BASE=109.9
N=24
TRAY_XYZ=(-116,610,g.TRAY_HEIGHT+.6)
PROPS="/Workspace/CoffeeStation/Props"

def mass(path,kg,center,inertia):
    p=g.stage.GetPrimAtPath(path)
    P.RigidBodyAPI.Apply(p)
    m=P.MassAPI.Apply(p)
    m.CreateMassAttr(kg)
    m.CreateCenterOfMassAttr(Gf.Vec3f(*center)*.001)
    m.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia))
    m.CreatePrincipalAxesAttr(Gf.Quatf(1))
    p.AddAppliedSchema('PhysxRigidBodyAPI')
    p.CreateAttribute('physxRigidBody:solverPositionIterationCount',Sdf.ValueTypeNames.UInt,False).Set(32)
    p.CreateAttribute('physxRigidBody:solverVelocityIterationCount',Sdf.ValueTypeNames.UInt,False).Set(8)
    return p

def material(root,name,mu):
    mat=Sh.Material.Define(g.stage,root+'/'+name)
    api=P.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr(mu)
    api.CreateDynamicFrictionAttr(mu*.8)
    api.CreateRestitutionAttr(0)
    return mat

def contact(path,mat):
    p=g.stage.GetPrimAtPath(path)
    p.GetAttribute('physxCollision:contactOffset').Set(.00012)
    Sh.MaterialBindingAPI.Apply(p).Bind(mat,materialPurpose='physics')

def holder(nylon):
    # Separate support body keeps joint anchors in rack coordinates when moved.
    group(ROOT+'/Hub')
    P.RigidBodyAPI(mass(ROOT+'/Hub',.05,(0,0,201),(.0001,.0001,.0002))).CreateKinematicEnabledAttr(True)
    # Slots in the stationary ring are represented by filtering its wall against
    # its own sliding inserts only, never between a cup and another collider.
    for i in range(6):
        t=i*pi/3
        xyz=(39.05*cos(t),39.05*sin(t),203.5)
        path=group(ROOT+f'/Tab{i}',xyz,(0,0,60*i))
        mass(path,.002,(1.5,0,0),(2e-8,1e-8,2e-8))
        # Narrow nose, with upper ramp supporting the lowest rolled lip.
        section=[(0,-.35),(.45,-1.15),(2.5,-1.65),(3.2,-1.65),(3.2,2.45),
                 (2.65,2.45),(.08,.2),(0,.02)]
        rings(path+'/Nose',[[(x,y,z) for x,z in section] for y in [4,-4]],'Tab',(0,0,0),hit=True)
        contact(path+'/Nose',nylon)
        j=P.PrismaticJoint.Define(g.stage,ROOT+f'/Spring{i}')
        j.CreateBody0Rel().SetTargets([ROOT+'/Hub'])
        j.CreateBody1Rel().SetTargets([path])
        j.CreateLocalPos0Attr(Gf.Vec3f(*xyz)*.001)
        j.CreateLocalRot0Attr(Gf.Quatf(cos(t/2),0,0,sin(t/2)))
        j.CreateLocalPos1Attr((0,0,0))
        j.CreateLocalRot1Attr(Gf.Quatf(1))
        j.CreateAxisAttr('X')
        j.CreateLowerLimitAttr(0)
        j.CreateUpperLimitAttr(.0026)
        j.CreateExcludeFromArticulationAttr(True)
        drive=P.DriveAPI.Apply(j.GetPrim(),'linear')
        drive.CreateTypeAttr('force')
        drive.CreateTargetPositionAttr(0)
        drive.CreateTargetVelocityAttr(0)
        drive.CreateStiffnessAttr(1150.)
        drive.CreateDampingAttr(.8)
        drive.CreateMaxForceAttr(2.)

def sector(path,profile,i,paper):
    # A convex frustum sector rather than a cylinder filling the cup.
    angles=[(2*i-1)*pi/N,(2*i+1)*pi/N]
    rings(path,[[(r*cos(t),r*sin(t),h) for r,h in profile] for t in angles[::-1]],
          None,(0,0,0),hit=True)
    contact(path,paper)

def rigid(path,xyz,paper):
    group(path,xyz)
    mass(path,.009,(0,0,48),(1.43e-5,1.43e-5,1.02e-5))
    lathe(path+'/Paper',(0,0,0),[(28.1,.45),(38.3,94.5),(38.08,94.5),(27.88,.45)],'Paper',True)
    lathe(path+'/Lining',(0,0,0),[(27.93,.45),(38.13,94.5),(37.9,94.5),(27.7,.45)],'Liner',True)
    lathe(path+'/Fold',(0,0,0),[(28,0),(28.2,.5),(28.46,3.5),(28,3.5),(27.65,.45),(27.75,0)],'Roll',True)
    lathe(path+'/Roll',(0,0,0),[(38.25,93.2),(39.6,93.65),(40.38,94.3),
          (40.6,95.45),(40.2,96.7),(39.5,97.4),(38.65,97.5),(38.1,97.1),
          (37.9,96.4),(37.9,94)],'Roll',True)
    cyl(path+'/Bottom',(0,0,7.8),28.65,.6,'Liner')
    def wrap(u,v):
        r=28.18+(41-u)*.1085
        return (r*sin(v/r),-r*cos(v/r),-u)
    e.label(path+'/Mark','CLASSIC',(0,0,41),4.1,24,.53,'Liner',wrap)
    for i in range(N):
        sector(path+f'/Wall{i:02}',[(27.70,0),(28.1,0),(38.28,94),(37.88,94)],i,paper)
        sector(path+f'/Lip{i:02}',[(37.92,93.45),(39.05,93.45),(40.53,94.55),
            (40.53,96.5),(39.75,97.5),(38.05,97.5)],i,paper)
    cyl(path+'/BaseContact',(0,0,7.35),28.45,1.5,None,hit=True)
    contact(path+'/BaseContact',paper)

def reinforced_seams(parent, wall, pts):
    """Keep the shell from trying to straighten sharp folds inside a rigid weld."""
    triangles=wall.GetAttribute('omniphysics:restTriVtxIndices')
    faces=np.array(triangles.Get(),dtype=np.int32).reshape(-1,3)
    # Both sides of the seam attach to the same moving reinforcement. Split
    # only fully welded edges; the unsupported wall still bends continuously.
    for name,rings_at in [('FoldedFoot',(4,3)),('RolledLip',(21,22))]:
        weld=g.stage.GetPrimAtPath(parent+'/'+name+'Weld')
        attr=weld.GetAttribute('omniphysics:vtxIndicesSrc0')
        indices=list(attr.Get())
        for k in rings_at:
            first=1+36*k
            if not set(range(first,first+36)).issubset(indices):
                raise ValueError(f'{name} does not cover fold {k}')
            inner=pts[first:first+36].copy()
            # PhysX rejects coincident nodes. Inset only the inner edge 0.01 mm.
            inner[:,:2]*=1-.01/np.linalg.norm(inner[0,:2])
            select=(faces.min(axis=1)<first)[:,None] & (faces>=first) & (faces<first+36)
            faces[select]+=len(pts)-first
            indices.extend(range(len(pts),len(pts)+36))
            pts=np.concatenate((pts,inner))
        attr.Set(indices)
    triangles.Set(faces)
    G.Mesh(wall).GetFaceVertexIndicesAttr().Set(faces.ravel())
    return pts


def flexible(parent,paper,offset=(0,0,0)):
    # Reuse the project's triangulation, reinforced ends and material model.
    # The new rest shape recesses the floor and flares the rim for nesting.
    src=Sdf.Layer.FindOrOpen(str(g.ROOT/'workspace_coffee_paper.usda'))
    out=g.stage.GetRootLayer()
    # A tray cup uses the template's original paths for replay and measurement.
    origin=Gf.Vec3d(*offset)*.001
    thin='/Workspace/TrialPaperMaterial' if parent==PROPS else ROOT+'/ThinPaper'
    if not g.stage.GetPrimAtPath(thin):
        Sdf.CopySpec(src,'/Workspace/TrialPaperMaterial',out,thin)
    for key in ('PaperTrial','RolledLip','FoldedFoot','RolledLipWeld','FoldedFootWeld'):
        if not Sdf.CopySpec(src,PROPS+'/'+key,out,parent+'/'+key):
            raise ValueError("Missing paper cup part: "+key)
    wall=g.stage.GetPrimAtPath(parent+'/PaperTrial')
    wall.GetAttribute('xformOp:translate').Set(origin)
    wall.GetRelationship('material:binding:physics').SetTargets([thin])
    wall.GetAttribute('physxCollision:contactOffset').Set(.00038)
    wall.GetAttribute('physxCollision:restOffset').Set(.00018)
    pts=np.array(wall.GetAttribute('points').Get(),dtype=float)*1000
    if len(pts)!=865:
        raise ValueError('Expected the 24-ring template from workspace_coffee_paper.usda')
    pts[:145,2]=7.86
    for k in range(24):
        ring=pts[1+k*36:37+k*36]
        h=ring[0,2]
        radius={0:5,1:13,2:21,3:28.32,4:27.75,5:28.2,20:38.12,
                21:40.45,22:38.83,23:38.12}.get(k,27.93+.109*h)
        ring[:,:2]*=radius/np.linalg.norm(ring[0,:2])
    pts=reinforced_seams(parent,wall,pts)
    points=(pts*.001).astype('f')
    for key in ['points','omniphysics:restShapePoints']:
        wall.GetAttribute(key).Set(points)
    G.Mesh(wall).CreateExtentAttr([tuple(map(float,points.min(0))),tuple(map(float,points.max(0)))])
    # Assembly frames are local to this cup, including all weld relationships.
    for name,h in [('RolledLip',.0955),('FoldedFoot',0.)]:
        frame=parent+'/'+name
        g.stage.GetPrimAtPath(frame).GetAttribute('xformOp:translate').Set(origin+Gf.Vec3d(0,0,h))
        weld=g.stage.GetPrimAtPath(frame+'Weld')
        for i,target in enumerate([parent+'/PaperTrial',frame]):
            weld.GetRelationship('omniphysics:src'+str(i)).SetTargets([target])
        indices=list(weld.GetAttribute('omniphysics:vtxIndicesSrc0').Get())
        weld.GetAttribute('omniphysics:localPositionsSrc1').Set(
            (points[indices]-[0,0,h]).astype('f'))
        # Keep the reinforced edge in rigid contact with the small spring noses.
        # Avoid double response at its own welded vertices only.
        P.FilteredPairsAPI.Apply(g.stage.GetPrimAtPath(frame)).CreateFilteredPairsRel().SetTargets([parent+'/PaperTrial'])
        if name=='RolledLip':
            for i in range(N):
                sector(frame+f'/Bead{i:02}',[(38.45,-1.95),(39.0,-1.95),(40.48,-.95),
                        (40.48,.9),(39.65,1.85),(38.45,1.85)],i,paper)
        else:
            cyl(frame+'/Support',(0,0,.5),27.8,1.,None,hit=True)
            contact(frame+'/Support',paper)
    colors=G.Mesh(wall).GetDisplayColorPrimvar()
    colors.SetInterpolation('vertex')
    colors.Set([(.94,.88,.75) if z<3 or z>=93 else (.76,.35,.076) for z in pts[:,2]])

def tray_cup(root):
    rigid(root+'/Cup',TRAY_XYZ,material(root,'PaperContact',.36))


def build_stack(soft):
    g.new('cup_stack_flex.usdc' if soft else 'cup_stack.usdc',ROOT)
    paper=material(ROOT,'PaperContact',.36)
    holder(material(ROOT,'TabContact',.26))
    group(ROOT+'/Stack')
    for i in range(COUNT):
        path=ROOT+f'/Stack/Cup{i+1:02}'
        xyz=(0,0,BASE+i*PITCH)
        if soft:
            flexible(group(path,xyz),paper)
        else:
            rigid(path,xyz,paper)
    if not soft:
        e.finish_surfaces()
    g.stage.GetRootLayer().Save()


def build_flexible_tray():
    # Stronger specs over workspace_coffee_paper.usda keep its machine colliders
    # and GPU scene settings. The weld coordinates remain local to the cup.
    g.stage=Usd.Stage.CreateNew(str(g.ROOT/'coffee_served_flex.usdc'))
    g.stage.OverridePrim(PROPS)
    flexible(PROPS,material(PROPS,'PaperContact',.36),TRAY_XYZ)
    g.stage.GetRootLayer().Save()


def build():
    build_stack(False)
    build_stack(True)
    build_flexible_tray()


if __name__=='__main__':
    build()
