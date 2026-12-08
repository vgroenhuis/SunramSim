#!/usr/bin/env python3
"""Export the Sunram 6 ("Sunram6.STEP") or Sunram 7 ("S7_Assembly.STEP") CAD model as per-body STL
meshes for the simulator, in the zero-joint body frames of SerialNeedleRobot.bodyPoses
(js/robots/serialRobot.js): base, cart, turntable, lifter, platform, holder, the two halves of the
pneumatic biopsy gun and the inner and outer needles. The parts are modelled in a common frame at
the CAD pose `q` below (found from the relative transforms of consecutive parts).
With a fourth argument, the Sunram 7 export also writes Sunram 5's needles (it uses the same ones).

Requires the OpenCascade Python bindings:  pip install "cadquery-ocp<7.9" numpy
    python3 tools/export_sunram67_meshes.py Sunram6.STEP sunram6 models/sunram6
    python3 tools/export_sunram67_meshes.py S7_Assembly.STEP sunram7 models/sunram7 models/sunram5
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
np.set_printoptions(precision=3, suppress=True)
WHICH, OUT = sys.argv[2], sys.argv[3]
S5OUT = sys.argv[4] if len(sys.argv) > 4 else None
# Per robot: world (STEP, y up) -> robot base frame  x_b = -(z - zc), y_b = -(x - xc), z_b = y - yf,
# the joint values of the CAD pose, the joint axes at zero joints (base frame) and the part owners.
# cock: shifts (mm, along the needle) that move each gun piston, with its needle, from its place in the
# model back against the rear wall of its chamber in the holder (the cocked gun). Each piston has a
# 21 mm stroke: from the rear wall until its shoulder reaches the front wall.
CFG = {
 'sunram6': dict(xc=-20.404, zc=-4.608, yf=-0.2, q=[-12.0576, 15.4850, 15.2568, -15.3333, 10.502],
   turn=[-230.0, 0.0], A=[-318.0, 0, 25.2], B=[-248.0, 0, 25.2], holder='S6_NeedleHolder', cock={'needle':-20.0,'outerNeedle':-20.0},
   owner={'S6_Base':'base','S6_Carrier':'cart','S6_TurnClip':'cart','S6_Turntable':'turntable','S6_Lifter':'lifter',
          'S6_Platform':'platform','S6_NeedleHolder':'holder','S6_FrontGun':'outerNeedle','S6_RearGun':'needle',
          'S6_InnerNeedle':'needle','S6_OuterNeedle':'outerNeedle'},
   files={'S6_FrontGun':'guns','S6_RearGun':'gunsRear','S6_InnerNeedle':'needle','S6_OuterNeedle':'outerNeedle'}),
 'sunram7': dict(xc=0.0, zc=-240.0, yf=-4.0, q=[1.9873, -0.9293, 34.3929, -42.1915, -20.727],
   turn=[-228.0, 0.0], A=[-298.0, 0, 30.25], B=[-238.0, 0, 30.25], holder='S7_BiopsyGun', cock={'needle':-8.79,'outerNeedle':-3.38},
   owner={'S7_Base':'base','S7_Cart':'cart','Cycloid1eq':'cart','S7_Turntable':'turntable','S7_Lifter':'lifter',
          'S7_Platform':'platform','S7_BiopsyGun':'holder','S7_FrontGun':'outerNeedle','S7_RearGun':'needle',
          'S7_InnerNeedle':'needle','S7_OuterNeedle':'outerNeedle'},
   files={'S7_FrontGun':'guns','S7_RearGun':'gunsRear','S7_InnerNeedle':'needle','S7_OuterNeedle':'outerNeedle'}),
}[WHICH]
def to_base(P): P=np.atleast_2d(P); return np.stack([-(P[:,2]-CFG['zc']),-(P[:,0]-CFG['xc']),P[:,1]-CFG['yf']],1)
def Ry_up(deg):
    a=np.radians(deg); c,s=np.cos(a),np.sin(a); return np.array([[c,0,-s],[0,1,0],[s,0,c]])
def Rz(deg):
    a=np.radians(deg); c,s=np.cos(a),np.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
def T(R,p): M=np.eye(4); M[:3,:3]=R; M[:3,3]=p; return M
def about(Pt,R): return T(np.eye(3),Pt)@T(R,np.zeros(3))@T(np.eye(3),-np.asarray(Pt))
def poses(q):
    sw,yw,t1,t2,d=q
    cart=T(Rz(sw),[0,0,0]); turn=cart@about([CFG['turn'][0],CFG['turn'][1],0],Rz(yw))
    lifter=turn@about(CFG['A'],Ry_up(t1)); platform=lifter@about(CFG['B'],Ry_up(t2)); holder=platform@T(np.eye(3),[d,0,0])
    return dict(base=np.eye(4),cart=cart,turntable=turn,lifter=lifter,platform=platform,holder=holder,needle=holder,outerNeedle=holder)
P=poses(CFG['q'])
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
def owner_of(nm):
    for k,v in CFG['owner'].items():
        if nm.startswith(k): return k,v
    return None,None
bodies={}
for it in items:
    key,body=owner_of(it['name'])
    if body is None: print('skipped',it['name']); continue
    Tb=to_base(tris(it['shape'],it['loc'],0.3 if body=='base' else 0.12).reshape(-1,3))
    Minv=np.linalg.inv(P[body]); f=CFG['files'].get(key,body)
    v=Tb@Minv[:3,:3].T+Minv[:3,3]+np.array([CFG['cock'].get(body,0.0),0,0])
    bodies.setdefault(f,[]).append(v.reshape(-1,3,3))
def write(dirn, name, Tr):
    Tr=np.asarray(Tr,dtype=np.float32)
    n=np.cross(Tr[:,1]-Tr[:,0],Tr[:,2]-Tr[:,0]); n/=np.maximum(np.linalg.norm(n,axis=1,keepdims=True),1e-12)
    with open(f'{dirn}/{name}.stl','wb') as fh:
        fh.write(b'SunramSim '+name.encode().ljust(70)[:70]); fh.write(struct.pack('<I',len(Tr)))
        rec=np.zeros(len(Tr),dtype=[('n','<f4',3),('v','<f4',(3,3)),('a','<u2')]); rec['n']=n; rec['v']=Tr; fh.write(rec.tobytes())
tot=0
for b,parts in sorted(bodies.items()):
    Tr=np.concatenate(parts); write(OUT,b,Tr); tot+=len(Tr); print(b,len(Tr))
print('total',tot)
inner=np.concatenate(bodies['needle']).reshape(-1,3); outer=np.concatenate(bodies['outerNeedle']).reshape(-1,3)
tip=inner[np.argmax(inner[:,0])]; print('inner needle tip (holder frame, zero joints)',tip.round(3),' outer front x',outer[:,0].max().round(3))
if S5OUT:
    # Sunram 5 uses the same needles and the same pistons (its blue inner and outer bases): seat each
    # needle in its piston as in Sunram 7, on Sunram 5's needle axis (y -25, z 49.2). Sunram 5's inner
    # piston sits 9.85 mm and its outer piston 1.96 mm further forward in the holder than Sunram 7's
    # (matched on the pistons' faces); cocked, they are 19.37 and 6.07 mm behind their model places
    # (see tools/export_sunram5_meshes.py).
    for name,src,dx in [('needle','S7_InnerNeedle',9.85-19.37),('outerNeedle','S7_OuterNeedle',1.96-6.07)]:
        it=[i for i in items if i['name'].startswith(src)][0]
        Tb=to_base(tris(it['shape'],it['loc'],0.12).reshape(-1,3)); Minv=np.linalg.inv(P['holder'])
        v=(Tb@Minv[:3,:3].T+Minv[:3,3])
        v=v+np.array([dx, -25.0-(-13.507), 49.2-44.736])
        write(S5OUT,name,v.reshape(-1,3,3)); print('sunram5',name,'x',v[:,0].min().round(2),'..',v[:,0].max().round(2))
