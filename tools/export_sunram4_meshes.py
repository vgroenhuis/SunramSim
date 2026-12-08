#!/usr/bin/env python3
"""Export the Sunram 4 CAD model (SolidWorks STEP export, "Stormram4.STEP") as per-body STL meshes
for the simulator, in the zero-joint body frames of Sunram4Robot.bodyPoses (js/robots/sunram4.js):
base (rail, base plate), cart, lifter, platform, holder and needle. Curved racks and acrylic parts
are written to separate files so they can be coloured differently.

Requires the OpenCascade Python bindings:  pip install "cadquery-ocp<7.9" numpy
    python3 tools/export_sunram4_meshes.py Stormram4.STEP models/sunram4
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
# STEP (y up, needle towards -z, rail along x) -> robot base frame: x_b = -z, y_b = -x, z_b = y
def to_base(P): P=np.atleast_2d(P); return np.stack([-P[:,2],-P[:,0],P[:,1]],1)
it_by={}
for it in items: it_by.setdefault(it['name'],[]).append(it)
def ang(nm): R,_=rot(it_by[nm][0]['loc']); return np.degrees(np.arctan2(R[2,1],R[1,1]))
th1=ang('LifterSide'); th2=ang('Platform_TwoMotors_2')-th1
C_STEP, D_STEP = 82.0, 40.0
A=np.array([-27.5,0,23.2]); B0=np.array([22.5,0,23.2])        # joint axes (along y) at zero
def Ry_up(deg):  # pitch-up rotation: about -y
    a=np.radians(deg); c,s=np.cos(a),np.sin(a); return np.array([[c,0,-s],[0,1,0],[s,0,c]])
def T(R,p): M=np.eye(4); M[:3,:3]=R; M[:3,3]=p; return M
def about(Pt,R): return T(np.eye(3),Pt)@T(R,np.zeros(3))@T(np.eye(3),-Pt)
def poses(c,t1,t2,d):
    cart=T(np.eye(3),[0,c,0]); lifter=cart@about(A,Ry_up(t1)); platform=lifter@about(B0,Ry_up(t2)); holder=platform@T(np.eye(3),[d,0,0])
    return dict(cart=cart,lifter=lifter,platform=platform,holder=holder,base=np.eye(4))
P=poses(C_STEP,th1,th2,D_STEP)
print('theta1 %.4f theta2 %.4f'%(th1,th2))
owner={'Base':'base','BasePlate':'base','GroundRail':'base',
 'Cart3_MotorRoom':'cart','Cart3_MoonRail':'cart','Linear_Piston':'cart','Seal10x10':'cart','LinearMotorHalfCap_Cart3':'cart','GroundGuideRim':'cart',
 'LifterSide':'lifter','LifterCover':'lifter','Lifter_Moon':'lifter',
 'Platform_TwoMotors_2':'platform','Platform_TwoMotors_Cap':'platform','Platform_SideMotor':'platform','Platform_SideMotor_Cap':'platform',
 'SimpleNeedleHolder':'holder','SimpleNeedleHolderCap':'holder','Needle_75mm':'needle'}
# Separate files by look: racks (moons) and acrylic parts get their own colours.
fileof={'Cart3_MoonRail':'cartRack','Lifter_Moon':'lifterRack','Base':'baseRail','BasePlate':'basePlate','GroundRail':'baseRail','SimpleNeedleHolder':'holderRack'}
def tris(shape, loc, defl, angd=0.35):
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
    nm=it['name']; body=owner[nm]; f=fileof.get(nm, body)
    Tb=to_base(tris(it['shape'],it['loc'],0.15,0.5).reshape(-1,3))
    Minv=np.linalg.inv(P['holder' if body=='needle' else body])
    loc=(Tb@Minv[:3,:3].T+Minv[:3,3]).reshape(-1,3,3)
    bodies.setdefault(f,[]).append(loc)
tot=0
for b,parts in sorted(bodies.items()):
    Tr=np.concatenate(parts).astype(np.float32)
    n=np.cross(Tr[:,1]-Tr[:,0],Tr[:,2]-Tr[:,0]); n/=np.maximum(np.linalg.norm(n,axis=1,keepdims=True),1e-12)
    with open(f'{OUT}/{b}.stl','wb') as fh:
        fh.write(b'SunramSim '+b.encode().ljust(70)[:70]); fh.write(struct.pack('<I',len(Tr)))
        rec=np.zeros(len(Tr),dtype=[('n','<f4',3),('v','<f4',(3,3)),('a','<u2')]); rec['n']=n; rec['v']=Tr; fh.write(rec.tobytes())
    tot+=len(Tr); print(b,len(Tr))
print('total',tot)
tip=to_base(np.array([-59.5,73.45,-94.61]))[0]; Hinv=np.linalg.inv(P['holder']); print('needle tip in holder frame',(Hinv[:3,:3]@tip+Hinv[:3,3]).round(3))
back=to_base(np.array([-59.5,68.57,-34.81]))[0]; print('needle back in holder frame',(Hinv[:3,:3]@back+Hinv[:3,3]).round(3))
