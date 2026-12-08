#!/usr/bin/env python3
"""Export the Sunram 3 CAD model (SolidWorks STEP export, "Stormram3_Assembly.STEP") as per-body
STL meshes for the simulator, in the body frames of FiveRackRobot.bodyPoses (js/robots/fiveRackRobot.js):
  base                          robot base frame (origin on the floor, +x needle at home, +z up)
  middleFront/Rear, middle5     carriers of the first universal-joint axes
  motorK, rackK, ringK          leg frame: origin at the universal joint (motor) or holder joint (rack)
  centerJoint                   at the hinge/eye centre
  holder, needle                holder frame (origin at the front ball, +x along the needle)

Requires the OpenCascade Python bindings:  pip install "cadquery-ocp<7.9" numpy
    python3 tools/export_sunram3_meshes.py Stormram3_Assembly.STEP models/sunram3
The universal-joint centres (intersections of the two joint axes) are computed from the model.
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

def axes_of(it, dirsel, rmin=0):
    _,cyl,_=faces(it['shape'],it['loc'])
    out=[]
    for c in cyl:
        d=np.array(c[3:6]); 
        if abs(abs(d@dirsel)-1)<1e-3 and c[6]>=rmin: out.append((np.array(c[:3]),c[6]))
    return out
def line_fit(pts, d):
    # all axis points of coaxial cylinders: return mean point projected perpendicular to d
    P=np.array(pts); c=P.mean(0); return c, np.max(np.linalg.norm((P-c)-np.outer((P-c)@d,d),axis=1))
def closest(p1,d1,p2,d2):
    w=p1-p2; A=np.array([[d1@d1,-d1@d2],[d1@d2,-d2@d2]]); b=np.array([-(w@d1),-(w@d2)])
    s,t=np.linalg.solve(A,b); return p1+s*d1, p2+t*d2
mids=[it for it in items if 'MiddleCylinder' in it['name']]
blues=[it for it in items if it['name']=='Blue_v2']
x=np.array([1.,0,0])
for m in mids:
    ax=axes_of(m,x); c,spread=line_fit([a[0] for a in ax],x)
    m['A1']=(c,x)
U=[]
for bl in blues:
    _,cyl,_=faces(bl['shape'],bl['loc'])
    from collections import Counter
    cnt=Counter(tuple(np.round(np.array(c[3:6])*np.sign(c[3:6][np.argmax(np.abs(c[3:6]))]),3)) for c in cyl)
    d2=np.array(cnt.most_common(1)[0][0]); d2/=np.linalg.norm(d2)
    pts=[np.array(c[:3]) for c in cyl if abs(abs(np.array(c[3:6])@d2)-1)<1e-3]
    c2,spread=line_fit(pts,d2)
    # nearest middle cylinder
    m=min(mids,key=lambda m: np.linalg.norm(np.cross(c2-m['A1'][0],x)))
    p,q=closest(m['A1'][0],x,c2,d2)
    U.append(dict(center=(p+q)/2,gap=np.linalg.norm(p-q),A2=d2,mid=m['inst']+m['name'][-6:]))

OUT=sys.argv[2]
# STEP (y up, needle towards -z) -> robot base frame: x_b = -(z - ZC), y_b = -(x - XC), z_b = y - YF
XC,YF,ZC=-6.777,-26.74,-28.7305
def to_base(P): P=np.atleast_2d(P); return np.stack([-(P[:,2]-ZC),-(P[:,0]-XC),P[:,1]-YF],1)
def dir_base(v): return np.array([-v[2],-v[0],v[1]])
nz=lambda v: v/np.linalg.norm(v)
def frame_xz(x,z): y=np.cross(z,x); return np.stack([x,y,z],1)
U_s=np.array([u['center'] for u in U])
legU=[1,3,2,0,4]                                  # leg k -> U index in the STEP list
F_s=np.array((-9.666,80.451,-46.878)); R_s=np.array((-11.796,73.697,7.664)); E_s=np.array((-10.53,65.213,-29.64))
d_s=nz(F_s-R_s); b_s=np.array((0.9992,-0.0143,0.0373)); b_s=nz(b_s-d_s*(b_s@d_s))
M=[to_base(U_s[i])[0] for i in legU]; P=[to_base(e)[0] for e in [F_s,R_s,R_s,F_s,E_s]]
a1=np.array([0.,1,0])
U=[nz(P[k]-M[k]) for k in range(5)]
leg=[frame_xz(nz(np.cross(a1,U[k])),U[k]) for k in range(5)]
mid={'middleFront':(np.array([27.5,0,60.]),0),'middleRear':(np.array([-27.5,0,60.]),1),'middle5':(np.array([-82.5,0,60.]),4)}
def mid_frame(k): x=nz(np.cross(a1,U[k])); return frame_xz(x,np.cross(x,a1))
xp=dir_base(d_s); yp=dir_base(-b_s); Rp=np.stack([xp,yp,np.cross(xp,yp)],1); Fb=P[0]
bw=yp; eye=np.cross(a1,U[4]); eye=nz(eye-bw*(eye@bw)); Rcj=frame_xz(bw,np.cross(bw,eye))
def tris(shape, loc, defl, ang=0.35):
    from OCP.BRepTools import BRepTools
    s=shape.Moved(loc); BRepTools.Clean_s(s); BRepMesh_IncrementalMesh(s,defl,False,ang)
    out=[]; e=TopExp_Explorer(s,TopAbs_FACE)
    from OCP.TopAbs import TopAbs_REVERSED
    while e.More():
        f=TopoDS.Face_s(e.Current()); l=TopLoc_Location(); tri=BRep_Tool.Triangulation_s(f,l)
        if tri:
            T=l.Transformation(); rev=f.Orientation()==TopAbs_REVERSED
            nodes=np.array([(lambda p:(p.X(),p.Y(),p.Z()))(tri.Node(i).Transformed(T)) for i in range(1,tri.NbNodes()+1)])
            for i in range(1,tri.NbTriangles()+1):
                a,b,c=tri.Triangle(i).Get(); idx=(a,c,b) if rev else (a,b,c)
                out.append(nodes[[j-1 for j in idx]])
        e.Next()
    return np.array(out)
bodies={}
def add(f,T): bodies.setdefault(f,[]).append(T)
def nearest_leg(pt): return int(np.argmin([np.linalg.norm(pt-m) for m in M]))
last_motor=None; pending_ring=None
for it in items:
    nm=it['name']
    if nm=='Piston': continue   # inside the motor block, never visible
    T=tris(it['shape'],it['loc'],0.4,0.6) if ('Base' in nm or nm=='Blue_v2') else tris(it['shape'],it['loc'],0.12)
    Tb=to_base(T.reshape(-1,3)).reshape(-1,3,3); c=Tb.reshape(-1,3).mean(0)
    loc=lambda frame,org: (Tb-org)@frame
    if 'Base_0.51' in nm: add('base',Tb)
    elif 'MiddleCylinder' in nm:
        key=min(mid,key=lambda kk: np.linalg.norm(c-mid[kk][0])); o,k=mid[key]; add(key,loc(mid_frame(k),o))
    elif nm=='Blue_v2':
        R_,p_=rot(it['loc']); k=nearest_leg(to_base(p_)[0]); last_motor=k; add(f'motor{k+1}',loc(leg[k],M[k]))
    elif nm=='20160315_Leg_Small': pending_ring=Tb
    elif nm=='20160321_Rack_Leg':
        v=Tb.reshape(-1,3); cc=v.mean(0); u=np.linalg.svd(v-cc)[2][0]
        k=int(np.argmin([np.linalg.norm((m-cc)-u*((m-cc)@u)) for m in M[:4]]))
        add(f'rack{k+1}',loc(leg[k],P[k])); add(f'ring{k+1}',(pending_ring-P[k])@leg[k]); pending_ring=None
    elif nm=='Rack_Eye': add('rack5',loc(leg[4],P[4]))
    elif 'CenterJoint' in nm: add('centerJoint',loc(Rcj,P[4]))
    elif nm=='needle': add('needle',loc(Rp,Fb))
    else: add('holder',loc(Rp,Fb))
tot=0
for b,parts in sorted(bodies.items()):
    T=np.concatenate(parts).astype(np.float32)
    n=np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); n/=np.maximum(np.linalg.norm(n,axis=1,keepdims=True),1e-12)
    with open(f'{OUT}/{b}.stl','wb') as f:
        f.write(b'SunramSim '+b.encode().ljust(70)[:70]); f.write(struct.pack('<I',len(T)))
        rec=np.zeros(len(T),dtype=[('n','<f4',3),('v','<f4',(3,3)),('a','<u2')]); rec['n']=n; rec['v']=T; f.write(rec.tobytes())
    tot+=len(T); print(b,len(T))
print('total',tot)
print('M',np.round(M,3).tolist()); print('P (STEP pose)',np.round(P,3).tolist())
