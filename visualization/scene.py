import streamlit as st
import numpy as np
import plotly.graph_objects as go
import trimesh
from core import model
from core.frames import apply
from core.forward_kinematics import chain,fk

COLORS=["#374552","#526C7C","#C4A370","#658393","#AC865A","#596B76"]
VIEWS={"等轴测":(1.5,-1.65,1.05),"正视":(0,-2.2,0),"侧视":(2.2,0,0),"顶视":(0,0,2.2)}


@st.cache_resource(show_spinner=False)
def meshes():
    grouped=[[] for _ in COLORS]
    for part in model.manifest["parts"]:
        file=model.ROOT/part["mesh"]
        if not file.is_file(): raise FileNotFoundError(f"缺少网格 {file.name}，请检查部署资源")
        mesh=trimesh.load_mesh(file,process=False)
        mesh.apply_transform(model.B @ np.array(part["T_S_local"]))
        grouped[part["group"]].append(mesh)
    return [trimesh.util.concatenate(g) for g in grouped]


def posed(q):
    transforms=chain(q) @ np.linalg.inv(model.home)
    return [apply(T,m.vertices) for T,m in zip(transforms,meshes())]


def scene(q,view="等轴测",axes=True):
    fig=go.Figure()
    for mesh,v,color,name in zip(meshes(),posed(q),COLORS,model.manifest["groups"]):
        fig.add_mesh3d(x=v[:,0],y=v[:,1],z=v[:,2],i=mesh.faces[:,0],j=mesh.faces[:,1],k=mesh.faces[:,2],
                       color=color,name=name,showlegend=True,hoverinfo="name",lighting=dict(ambient=.58,diffuse=.8,specular=.18))
    fig.add_scatter3d(x=[-65,65,65,-65,-65],y=[-65,-65,65,65,-65],z=[0]*5,mode="lines",name="安装面 z=0",line=dict(color="#84908d",width=2))
    if axes:
        for i,T in enumerate(chain(q)):
            o=T[:3,3]
            for k,c in enumerate(["#B85140","#329763","#376AA5"]):
                line=np.array([o,o+T[:3,k]*(30 if k==2 else 14)])
                label=("B / J1" if i==0 else f"J{i+1}" if i<5 else "DH5") if k==2 else ""
                fig.add_scatter3d(x=line[:,0],y=line[:,1],z=line[:,2],text=["",label],mode="lines+text",showlegend=False,line=dict(color=c,width=4),hoverinfo="skip")
    p=fk(q)[:3,3]
    fig.add_scatter3d(x=[p[0]],y=[p[1]],z=[p[2]],mode="markers",marker=dict(color="#C04437",size=5),name="TCP")
    eye=dict(zip("xyz",VIEWS[view]))
    up=dict(x=0,y=1,z=0) if view=="顶视" else dict(x=0,y=0,z=1)
    fig.update_layout(height=600,margin=dict(l=0,r=0,b=0,t=10),legend=dict(orientation="h"),uirevision=view,
        scene=dict(aspectmode="data",camera=dict(eye=eye,up=up),**{k+"axis_title":k.upper()+" / mm" for k in "xyz"}))
    return fig


def animation(qs,ts):
    fig=scene(qs[0],axes=False)
    coords=np.array([fk(q)[:3,3] for q in qs])
    fig.add_scatter3d(x=[],y=[],z=[],name="TCP 轨迹",mode="lines",line=dict(color="#bf4936",width=5))
    frames=[]
    low=np.full(3,np.inf); high=-low
    for i in np.unique(np.linspace(0,len(qs)-1,min(24,len(qs)),dtype=int)):
        vs=posed(qs[i])
        for v in vs:
            low=np.minimum(low,v.min(0)); high=np.maximum(high,v.max(0))
        parts=[go.Mesh3d(x=v[:,0].astype("f4"),y=v[:,1].astype("f4"),z=v[:,2].astype("f4")) for v in vs]
        for v in (coords[i:i+1],coords[:i+1]):
            parts.append(go.Scatter3d(x=v[:,0],y=v[:,1],z=v[:,2]))
        frames.append(go.Frame(data=parts,traces=[0,1,2,3,4,5,7,8],name=str(i)))
    fig.frames=frames
    for k,lo,hi in zip("xyz",low,high):
        fig.layout.scene[k+"axis"].range=[min(lo,-65 if k!="z" else 0)-5,max(hi,65 if k!="z" else 0)+5]
    fig.update_layout(updatemenus=[dict(type="buttons",buttons=[
        dict(label="播放",method="animate",args=[None,dict(frame=dict(duration=1000*(ts[-1]-ts[0])/(len(frames)-1),redraw=True),fromcurrent=True)]),
        dict(label="暂停",method="animate",args=[[None],dict(mode="immediate",frame=dict(duration=0,redraw=False))])])])
    return fig

