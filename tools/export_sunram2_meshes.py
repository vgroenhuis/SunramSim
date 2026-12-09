#!/usr/bin/env python3
"""Export the Sunram 2 CAD model (SolidWorks STEP export, "Stormram2.STEP") as per-body STL meshes
for the simulator, in the body frames that js/robots/sunram2Visual.js expects:
  base            robot base frame (origin on the floor under the stand, +x needle, +z up)
  motorK, rackK   origin at the leg's base ball (motor) or holder joint (rack), +z along the leg
  ringK           resin ring of rack K round its compound ball (same frame as rackK)
  holder, needle  holder frame (origin at the front ball, +x along the needle, +y hinge axis)

Requires the OpenCascade Python bindings:  pip install "cadquery-ocp<7.9" numpy
    python3 tools/export_sunram2_meshes.py Stormram2.STEP models/sunram2
Joint centres are hard-coded below as read from this model (see js/robots/sunram2.js).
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
# STEP -> robot base frame: x_b = z_s - zc, y_b = x_s - xc, z_b = y_s - yc
XC,YC,ZC=91.849,32.24,-21.143
def to_base(P): P=np.atleast_2d(P); return np.stack([P[:,2]-ZC,P[:,0]-XC,P[:,1]-YC],1)
def dir_base(v): return np.array([v[2],v[0],v[1]])
M_s=[np.array(v) for v in [(131.849,105.454,1.357),(131.849,105.454,-43.643),(51.849,105.454,-43.643),(51.849,105.454,1.357),(91.849,95.454,-80.643)]]
F_s=np.array((92.334,153.724,1.453)); R_s=np.array((91.231,153.98,-43.533)); E_s=np.array((91.43,143.789,-13.082))
d=(F_s-R_s)/np.linalg.norm(F_s-R_s); a=np.array((0.9994,0.026,-0.0244)); a=a-d*(a@d); a/=np.linalg.norm(a)
ends=[F_s,R_s,R_s,F_s,E_s]
M=[to_base(m)[0] for m in M_s]; P=[to_base(e)[0] for e in ends]
MATE={0:3,3:0,1:2,2:1}  # racks sharing a compound ball joint
def leg_frame(k):
    # Same definition as FiveRackRobot.legFrame: a rack pair's flat faces lie in the pair's plane.
    u=P[k]-M[k]; u/=np.linalg.norm(u)
    ref=dir_base(a) if k==4 else np.array([1.,0,0])
    x=ref-u*(ref@u); x/=np.linalg.norm(x)
    if k in MATE:
        j=MATE[k]; v=P[j]-M[j]; v/=np.linalg.norm(v); n=np.cross(u,v); n/=np.linalg.norm(n)
        x=n if n@x>=0 else -n
    y=np.cross(u,x)
    return np.stack([x,y,u],1)
# platform frame (holder) at STEP pose, in base coordinates
Rp=np.stack([dir_base(d),dir_base(a),np.cross(dir_base(d),dir_base(a))],1); Fb=to_base(F_s)[0]
def tris(shape, loc, defl):
    s=shape.Moved(loc); BRepMesh_IncrementalMesh(s,defl,False,0.35)
    out=[]; e=TopExp_Explorer(s,TopAbs_FACE)
    from OCP.TopAbs import TopAbs_REVERSED
    while e.More():
        f=TopoDS.Face_s(e.Current()); l=TopLoc_Location(); tri=BRep_Tool.Triangulation_s(f,l)
        if tri:
            T=l.Transformation(); rev=f.Orientation()==TopAbs_REVERSED
            nodes=[tri.Node(i).Transformed(T) for i in range(1,tri.NbNodes()+1)]
            nodes=np.array([(p.X(),p.Y(),p.Z()) for p in nodes])
            for i in range(1,tri.NbTriangles()+1):
                a1,b1,c1=tri.Triangle(i).Get()
                idx=(a1,c1,b1) if rev else (a1,b1,c1)
                out.append(nodes[[j-1 for j in idx]])
        e.Next()
    return np.array(out)
bodies={}
def add(body, pts_base_tris): bodies.setdefault(body,[]).append(pts_base_tris)
groove_owner={'NAUO16':0,'NAUO17':3,'NAUO18':1,'NAUO19':2}
orack_owner={'NAUO10':0,'NAUO9':1,'NAUO8':2,'NAUO11':3}
motor_owner={'NAUO1':0,'NAUO2':1,'NAUO3':2,'NAUO4':3,'NAUO5':4}
for it in items:
    nm,inst=it['name'],it['inst']
    T=tris(it['shape'],it['loc'],0.25 if nm=='exp_Stand3BackBall' else 0.12)
    Tb=to_base(T.reshape(-1,3)).reshape(-1,3,3)
    if nm=='exp_Stand3BackBall': add('base',Tb)
    elif nm=='exp_BallMotor': k=motor_owner[inst]; add(f'motor{k+1}',(Tb-M[k])@leg_frame(k))
    elif nm=='exp_O_Rack': k=orack_owner[inst]; add(f'rack{k+1}',(Tb-P[k])@leg_frame(k))
    elif nm=='exp_Leg_Groove_Small': k=groove_owner[inst]; add(f'ring{k+1}',(Tb-P[k])@leg_frame(k))
    elif nm=='exp_Ring_Rack': add('rack5',(Tb-P[4])@leg_frame(4))
    elif nm=='exp_Needle_2_2mm': add('needle',(Tb-Fb)@Rp)
    else: add('holder',(Tb-Fb)@Rp)
total=0
for b,parts in bodies.items():
    T=np.concatenate(parts).astype(np.float32)
    n=np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); n/=np.maximum(np.linalg.norm(n,axis=1,keepdims=True),1e-12)
    with open(f'{OUT}/{b}.stl','wb') as f:
        f.write(b'SunramSim '+b.encode().ljust(70)[:70]); f.write(struct.pack('<I',len(T)))
        rec=np.zeros(len(T),dtype=[('n','<f4',3),('v','<f4',(3,3)),('a','<u2')]); rec['n']=n; rec['v']=T
        f.write(rec.tobytes())
    total+=len(T); print(b,len(T))
print('total',total)
print('M base',np.round(M,3).tolist()); print('P base (STEP pose)',np.round(P,3).tolist())
print('F base',Fb.round(3),'Rp',Rp.round(4).tolist())
