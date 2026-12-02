import json
import time
from datetime import datetime
import numpy as np
import pandas as pd
import streamlit as st
import plotly.graph_objects as go
from scipy.spatial import ConvexHull,QhullError
from core import model
from core.forward_kinematics import fk,chain,rigid_chain
from core.inverse_kinematics import solve
from core.jacobian import jacobian,spectrum
from core.experiments import trajectory,CASES
from classroom import cached_workspace, show_tour, start
from visualization.scene import scene,animation,VIEWS

st.set_page_config(page_title="RobotLab · 空间机械臂运动学实验室",layout="wide")
ss=st.session_state
pages=["机械臂三维仿真","正运动学","逆运动学","轨迹规划","工作空间","雅可比与奇异性","数学实验"]
page=st.sidebar.radio("实验页面",pages)
mode=st.sidebar.selectbox("驱动模式",["实机资料（待确认）","几何实验 · 三轴","几何实验 · 五轴"])
demo=st.sidebar.checkbox("放大模型与预设构型")
active=0 if mode.startswith("实机") else 3 if "三轴" in mode else 5
st.sidebar.caption("实验模式按共轴接口运动。角域为课堂假设，未校核碰撞、驱动与实机限位。")
limit=st.sidebar.slider("实验半角域 / °",10,180,90,5)
values=np.asarray(ss.get("pose",[0.]*5),float)
values=np.clip(values,-limit,limit)
values[active:]=0
if st.sidebar.button("回到装配零位"):
    values[:]=0
    for key in list(ss):
        if key.startswith(("slide_","num_","lock_")): del ss[key]
if demo and active:
    preset=st.sidebar.selectbox("课堂构型",CASES.keys())
    if st.sidebar.button("载入构型"):
        target=np.clip(CASES[preset],-limit,limit)
        for j in range(active):
            if not ss.get(f"lock_{j}",False):
                values[j]=float(target[j])
                ss[f"slide_{j}"]=ss[f"num_{j}"]=float(target[j])
mask=np.zeros(5,bool)
def sync(src,dst):
    ss[dst]=ss[src]
for i in range(active):
    a,b=f"slide_{i}",f"num_{i}"
    if a not in ss or ss[a]!=values[i] and ss.get("previous_mode")!=mode:
        ss[a]=ss[b]=float(values[i])
    ss[a]=float(np.clip(ss[a],-limit,limit))
    ss[b]=float(np.clip(ss.get(b,ss[a]),-limit,limit))
    mask[i]=not st.sidebar.checkbox(f"锁定 J{i+1}",key=f"lock_{i}")
    values[i]=st.sidebar.slider(f"J{i+1} / °",-float(limit),float(limit),key=a,step=.5,disabled=not mask[i],on_change=sync,args=(a,b))
    if not demo: st.sidebar.number_input(f"J{i+1} 精确输入 / °",-float(limit),float(limit),step=.1,key=b,disabled=not mask[i],on_change=sync,args=(b,a))
ss.pose=values.tolist()
ss.previous_mode=mode
q=np.deg2rad(values)
bounds=np.deg2rad(np.tile([[-limit],[limit]],(1,5)))
T=fk(q)
if page==pages[0]:
    st.title("RobotLab")
    st.write("RobotLab空间机械臂运动学实验室，以真实机械臂CAD模型为基础，实现D-H参数建模、正逆运动学、轨迹规划、工作空间分析和交互式三维仿真。")
    if "tour_index" in ss:
        show_tour()
        st.stop()
    st.button("开始演示",type="primary",on_click=start)
    with st.expander("使用说明"):
        st.write("打开侧栏选择实验页面。在几何实验模式中拖动关节滑块，或点开始演示自动观看。拖动模型旋转，滚轮或双指缩放；图表工具栏可平移和导出图片。")
else:
    ss.pop("tour_index",None)
    ss.tour_playing=False
    st.title("RobotLab · "+page)
st.caption(f"{mode}　｜　B 系 · mm　｜　TCP 为两指尖端面中心的中点")
def chart(fig):
    st.plotly_chart(fig,width="stretch",config=dict(displaylogo=False,toImageButtonOptions=dict(scale=2)))

def download(frame,name):
    st.download_button("导出 "+name,frame.to_csv(index=False).encode("utf-8-sig"),name,"text/csv",on_click="ignore")

def pose_plot(q,view="等轴测",axes=True):
    try:
        fig=scene(q,view,axes)
        if demo: fig.update_layout(height=760)
        chart(fig)
    except FileNotFoundError as exc: st.error(str(exc))

def data_table(qs,p):
    return pd.DataFrame(np.column_stack((np.rad2deg(qs),p)),columns=[f"J{i+1}_deg" for i in range(5)]+["X_mm","Y_mm","Z_mm"])

def read_pose(text):
    vals=np.array([float(item) for item in text.replace("，",",").split(",")])
    if len(vals)!=5 or not np.isfinite(vals).all() or np.any(abs(vals)>limit) or not np.allclose(vals[~mask],values[~mask]):
        raise ValueError("每行输入五个角度。角度须在实验范围内，锁定轴须保持当前值。")
    return np.deg2rad(vals)

if page==pages[0]:
    col,option=st.columns([2,1])
    view=col.selectbox("观察方向",VIEWS.keys())
    axes=option.checkbox("显示关节坐标系",True)
    pose_plot(q,view,axes)
    st.write("TCP (X, Y, Z) / mm",np.round(T[:3,3],3).tolist())
    if active==0: st.info("展示关节运动时，请在左侧选择三轴或五轴几何实验。")
elif page==pages[1]:
    st.subheader("工具到基座的齐次变换")
    st.dataframe(T)
    for i,A in enumerate(chain(q)):
        with st.expander(f"B ← DH {i}"): st.dataframe(A)
    st.write("标准 D-H 参数（rad、mm）")
    st.dataframe(pd.DataFrame(model.rows,columns=model.dh["columns"]))
elif page==pages[2]:
    xyz=[c.number_input(k+" / mm",value=float(v),format="%.5f") for c,k,v in zip(st.columns(3),"XYZ",T[:3,3])]
    if st.button("搜索位置逆解"):
        sols,err=solve(xyz,q,mask,bounds)
        if sols:
            st.success(f"找到 {len(sols)} 组满足 0.0001 mm 回代容差的解")
            df=data_table(sols,[fk(s)[:3,3] for s in sols])
            df["误差_mm"]=np.linalg.norm(df[["X_mm","Y_mm","Z_mm"]]-np.asarray(xyz),axis=1)
            st.dataframe(df); download(df,"IK.csv"); pose_plot(sols[0])
        else: st.warning(f"当前锁定状态和角域内未找到满足容差的解。最小残差 {err:.5g} mm。")
elif page==pages[3]:
    st.write("每行一个目标构型，按 J1 至 J5 输入角度。第一行作为起点。")
    end=values.copy(); end[mask]=np.clip(end[mask]+20,-limit,limit)
    fmt=lambda row:", ".join(f"{v:g}" for v in row)
    text=st.text_area("轨迹节点 / °",fmt(values)+"\n"+fmt(end),key=f"path_{mode}_{limit}")
    c1,c2,c3=st.columns(3)
    kind=c1.selectbox("插值",["五次","三次","直线"])
    duration=c2.number_input("总时长 / s",.2,60.,4.)
    count=c3.number_input("采样数",2,501,61)
    if st.button("生成轨迹与动画"):
        try:
            nodes=[read_pose(row) for row in text.splitlines() if row.strip()]
            t,qs=trajectory(nodes,duration,count,kind)
            p=np.array([fk(s)[:3,3] for s in qs])
            fig=animation(qs,t)
            chart(fig)
            df=data_table(qs,p); df.insert(0,"t_s",t)
            st.line_chart(df,x="t_s",y=list(df.columns[1:6])); download(df,"trajectory.csv")
            st.dataframe(data_table(nodes,[fk(s)[:3,3] for s in nodes]))
        except (ValueError,FileNotFoundError) as exc: st.error(str(exc))
elif page==pages[4]:
    n=st.slider("采样点数",100,5000,1000,100)
    compare=st.checkbox("对比半宽角域")
    hull=st.checkbox("显示采样凸包（可能包含不可达点）")
    if st.button("计算工作空间"):
        fig=go.Figure(); tables=[]
        for scale in ([1,.5] if compare else [1]):
            qs,p,s=cached_workspace(q,mask,bounds*scale,n)
            fig.add_scatter3d(x=p[:,0],y=p[:,1],z=p[:,2],mode="markers",name=f"±{limit*scale:g}°",marker=dict(size=2))
            if hull and np.linalg.matrix_rank(p-p[0])==3:
                try:
                    f=ConvexHull(p).simplices
                    fig.add_mesh3d(x=p[:,0],y=p[:,1],z=p[:,2],i=f[:,0],j=f[:,1],k=f[:,2],opacity=.12)
                except QhullError: st.warning("采样点退化，无法构造三维凸包。")
            df=data_table(qs,p); df[["rank","sigma_min","condition"]]=s; df["range_deg"]=limit*scale; tables.append(df)
        fig.update_layout(scene=dict(aspectmode="data",xaxis_title="X / mm",yaxis_title="Y / mm",zaxis_title="Z / mm"))
        chart(fig); download(pd.concat(tables),"workspace.csv")
elif page==pages[5]:
    J=jacobian(q)[:,mask]
    if J.shape[1]:
        st.write("几何雅可比，上三行为 mm/rad，下三行为角速度映射")
        st.dataframe(J)
        r,s,c=spectrum(J[:3]); st.write("位置雅可比秩",r,"　条件数",float(c))
        st.bar_chart(pd.Series(s,index=[f"σ{i+1}" for i in range(len(s))]))
        j=st.selectbox("扫描关节",np.flatnonzero(mask),format_func=lambda i:f"J{i+1}")
        rows=[]
        for v in np.linspace(-limit,limit,81):
            sample=q.copy(); sample[j]=np.deg2rad(v)
            r,s,c=spectrum(jacobian(sample)[:3,mask]); rows.append([v,r,s[-1],c])
        df=pd.DataFrame(rows,columns=["角度_deg","秩","最小奇异值","条件数"]); st.line_chart(df,x="角度_deg",y="条件数"); download(df,"singularities.csv")
    else: st.info("当前全部关节锁定。请切换几何实验模式并解锁待分析的关节。")
else:
    name=st.text_input("实验记录名称","课堂实验")
    case=st.selectbox("构型案例",["当前构型",*CASES])
    sample=q.copy()
    if case in CASES: sample[mask]=np.deg2rad(np.clip(CASES[case],-limit,limit))[mask]
    if st.button("执行并记录"):
        start=time.perf_counter()
        A=fk(sample); direct=rigid_chain(sample)[-1]@model.tcp0
        seed=q.copy(); seed[mask]=0
        sols,e=solve(A[:3,3],seed,mask,bounds)
        record=dict(name=name,case=case,date=datetime.now().isoformat(),mode=mode,angles_deg=np.rad2deg(sample).tolist(),
            T_B_TCP=A.tolist(),direct_error_mm=float(np.linalg.norm(A[:3,3]-direct[:3,3])),ik_residual_mm=float(e),
            solutions=len(sols),runtime_s=time.perf_counter()-start)
        ss.setdefault("records",[]).append(record)
    if ss.get("records"):
        st.dataframe(pd.DataFrame(ss.records).drop(columns=["T_B_TCP"]))
        st.json(ss.records[-1])
        records=pd.json_normalize(ss.records)
        download(records,"experiments.csv")
        trace=go.Figure(go.Scatter(y=records["direct_error_mm"],mode="lines+markers",name="TCP 对照误差"))
        trace.update_layout(xaxis_title="记录序号（从 0 开始）",yaxis_title="TCP 误差 / mm")
        chart(trace)
        st.download_button("导出实验记录 JSON",json.dumps(ss.records,ensure_ascii=False,indent=2),"experiments.json")


