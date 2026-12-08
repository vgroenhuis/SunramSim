#!/usr/bin/env python3
"""Export the Sunram 5 CAD model (SolidWorks STEP export, "Sunram5.STEP") as per-body STL meshes
for the simulator, in the zero-joint body frames of SerialNeedleRobot.bodyPoses
(js/robots/serialRobot.js): base, cart, lifter, platform, holder (with the blue needle bases) and
a placeholder needle. Pistons and seals inside the motors are left out.

Requires the OpenCascade Python bindings:  pip install "cadquery-ocp<7.9" numpy
    python3 tools/export_sunram5_meshes.py Sunram5.STEP models/sunram5
"""
import sys, struct, numpy as np
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Sphere, GeomAbs_Cylinder, GeomAbs_Torus
from OCP.TopoDS import TopoDS
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRep import BRep_Tool
doc = TDocStd_Document(TCollection_ExtendedString("doc"))
r = STEPCAFControl_Reader(); r.SetNameMode(True); r.ReadFile(sys.argv[1]); r.Transfer(doc)
st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
def name(l):
    a = TDataStd_Name()
    return a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(), a) else '?'
def rot(loc):
    t=loc.Transformation(); return np.array([[t.Value(i,j) for j in range(1,4)] for i in range(1,4)]), np.array([t.Value(i,4) for i in range(1,4)])
def faces(shape, loc):
    sph=[]; cyl=[]; tor=[]; e=TopExp_Explorer(shape.Moved(loc), TopAbs_FACE)
    while e.More():
        s=BRepAdaptor_Surface(TopoDS.Face_s(e.Current())); t=s.GetType()
        if t==GeomAbs_Sphere:
            sp=s.Sphere(); c=sp.Location(); sph.append((round(c.X(),3),round(c.Y(),3),round(c.Z(),3),round(sp.Radius(),3)))
        elif t==GeomAbs_Cylinder:
            cy=s.Cylinder(); a=cy.Axis(); p=a.Location(); d=a.Direction(); cyl.append((round(p.X(),2),round(p.Y(),2),round(p.Z(),2),round(d.X(),4),round(d.Y(),4),round(d.Z(),4),round(cy.Radius(),3)))
        elif t==GeomAbs_Torus:
            to=s.Torus(); a=to.Axis(); p=a.Location(); d=a.Direction(); tor.append((round(p.X(),2),round(p.Y(),2),round(p.Z(),2),round(d.X(),4),round(d.Y(),4),round(d.Z(),4),round(to.MajorRadius(),2),round(to.MinorRadius(),2)))
        e.Next()
    return sorted(set(sph)), sorted(set(cyl)), sorted(set(tor))
def bbox(shape,loc):
    b=Bnd_Box(); BRepBndLib.Add_s(shape.Moved(loc),b); return np.array(b.Get())
def verts(shape, loc, defl=0.5):
    s=shape.Moved(loc); BRepMesh_IncrementalMesh(s,defl)
    pts=[]; e=TopExp_Explorer(s,TopAbs_FACE)
    while e.More():
        f=TopoDS.Face_s(e.Current()); l=TopLoc_Location(); tri=BRep_Tool.Triangulation_s(f,l)
        if tri:
            T=l.Transformation()
            for i in range(1,tri.NbNodes()+1):
                p=tri.Node(i).Transformed(T); pts.append((p.X(),p.Y(),p.Z()))
        e.Next()
    return np.array(pts)
items=[]
def walk(label, loc, path):
    ref=TDF_Label()
    inst=''
    if st.IsReference_s(label):
        inst=name(label); st.GetReferredShape_s(label, ref); loc=loc.Multiplied(st.GetLocation_s(label)); label=ref
    nm=name(label)
    if st.IsAssembly_s(label):
        ch=TDF_LabelSequence(); st.GetComponents_s(label, ch)
        for i in range(1,ch.Length()+1): walk(ch.Value(i), loc, path+[nm])
    else: items.append(dict(path=path,name=nm,inst=inst,shape=st.GetShape_s(label),loc=loc))
labels=TDF_LabelSequence(); st.GetFreeShapes(labels)
for i in range(1,labels.Length()+1): walk(labels.Value(i), TopLoc_Location(), [])

OUT=sys.argv[2]
# STEP (y up, needle towards -z at azimuth 0, curved-rail centre at x=0, z=-259) -> robot base frame:
# x_b = -(z + 259), y_b = -x, z_b = y + 10.2   (origin on the floor on the rail's vertical axis)
def to_base(P): P=np.atleast_2d(P); return np.stack([-(P[:,2]+259.0),-P[:,0],P[:,1]+10.2],1)
it_by={}
for it in items: it_by.setdefault(it['name'],[]).append(it)
Rc,_=rot(it_by['DummyCart'][0]['loc']); PSI=np.degrees(np.arctan2(-Rc[2,0],Rc[0,0]))   # about +y_s = about +z_b
A=np.array([-292.02,0,25.2]); B0=np.array([-230.02,0,25.2])
def Ry_up(deg):
    a=np.radians(deg); c,s=np.cos(a),np.sin(a); return np.array([[c,0,-s],[0,1,0],[s,0,c]])
def Rz(deg):
    a=np.radians(deg); c,s=np.cos(a),np.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
def T(R,p): M=np.eye(4); M[:3,:3]=R; M[:3,3]=p; return M
def about(Pt,R): return T(np.eye(3),Pt)@T(R,np.zeros(3))@T(np.eye(3),-Pt)
def poses(j1,t1,t2,d):
    cart=T(Rz(j1),[0,0,0]); lifter=cart@about(A,Ry_up(t1)); platform=lifter@about(B0,Ry_up(t2)); holder=platform@T(np.eye(3),[d,0,0])
    return dict(cart=cart,lifter=lifter,platform=platform,holder=holder,base=np.eye(4))
P=poses(PSI,0,0,0)
print('azimuth of the CAD pose %.4f deg'%PSI)
owner={'RobotBase':'base','DummyCart':'cart','DummyCartMotor':'cart','DummyLifter':'lifter','DummyPlatform':'platform','DummyNeedleMotor':'platform',
       'DummyNeedleHolder':'holder','S5InnerBase':'holder','S5OuterBase':'holder'}
fileof={'S5InnerBase':'needleBases','S5OuterBase':'needleBases'}
def tris(shape, loc, defl, angd=0.5):
    from OCP.BRepTools import BRepTools
    s=shape.Moved(loc); BRepTools.Clean_s(s); BRepMesh_IncrementalMesh(s,defl,False,angd)
    out=[]; e=TopExp_Explorer(s,TopAbs_FACE)
    from OCP.TopAbs import TopAbs_REVERSED
    while e.More():
        f=TopoDS.Face_s(e.Current()); l=TopLoc_Location(); tri=BRep_Tool.Triangulation_s(f,l)
        if tri:
            Tt=l.Transformation(); rev=f.Orientation()==TopAbs_REVERSED
            nodes=np.array([(lambda p:(p.X(),p.Y(),p.Z()))(tri.Node(i).Transformed(Tt)) for i in range(1,tri.NbNodes()+1)])
            for i in range(1,tri.NbTriangles()+1):
                a,b,c=tri.Triangle(i).Get(); idx=(a,c,b) if rev else (a,b,c)
                out.append(nodes[[j-1 for j in idx]])
        e.Next()
    return np.array(out)
bodies={}
for it in items:
    nm=it['name']
    if nm not in owner: continue          # pistons and seals sit inside the motors
    body=owner[nm]; f=fileof.get(nm,body)
    Tb=to_base(tris(it['shape'],it['loc'],0.3 if nm=='RobotBase' else 0.15).reshape(-1,3))
    Minv=np.linalg.inv(P[body]); bodies.setdefault(f,[]).append((Tb@Minv[:3,:3].T+Minv[:3,3]).reshape(-1,3,3))
# Placeholder needle (the real needle follows later): a 2.3 mm rod on the axis of the outer base's
# hole, from the inner base to 60 mm ahead of the holder, ending in a 4 mm point.
def needle_tris(x0,x1,y,z,r,tipLen,n=20):
    tr=[]; ang=np.linspace(0,2*np.pi,n+1)
    ring=lambda x,rr: [np.array([x,y+rr*np.cos(a),z+rr*np.sin(a)]) for a in ang]
    back,front=ring(x0,r),ring(x1-tipLen,r); apex=np.array([x1,y,z]); cb=np.array([x0,y,z])
    for i in range(n):
        tr+= [[back[i],front[i],front[i+1]],[back[i],front[i+1],back[i+1]],[front[i],apex,front[i+1]],[back[i],back[i+1],cb]]
    return np.array(tr)
# Measured at azimuth 0 (hole axis x=25, y=39 in the model): the holder frame at zero joints is
# the base frame, so these base coordinates are already holder-frame coordinates.
axis_b=to_base(np.array([25.0,39.0,0]))[0]
x_back=to_base(np.array([0,0,36.4]))[0][0]; x_tip=to_base(np.array([0,0,-52.3-60.0]))[0][0]
bodies['needle']=[needle_tris(x_back,x_tip,axis_b[1],axis_b[2],1.15,4.0)]
tip_h=np.array([x_tip,axis_b[1],axis_b[2]])
print('needle tip in holder frame (zero joints)',tip_h.round(3))
tot=0
for b,parts in sorted(bodies.items()):
    Tr=np.concatenate(parts).astype(np.float32)
    n=np.cross(Tr[:,1]-Tr[:,0],Tr[:,2]-Tr[:,0]); n/=np.maximum(np.linalg.norm(n,axis=1,keepdims=True),1e-12)
    with open(f'{OUT}/{b}.stl','wb') as fh:
        fh.write(b'SunramSim '+b.encode().ljust(70)[:70]); fh.write(struct.pack('<I',len(Tr)))
        rec=np.zeros(len(Tr),dtype=[('n','<f4',3),('v','<f4',(3,3)),('a','<u2')]); rec['n']=n; rec['v']=Tr; fh.write(rec.tobytes())
    tot+=len(Tr); print(b,len(Tr))
print('total',tot)
