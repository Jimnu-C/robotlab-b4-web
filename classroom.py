"""A session-local presentation using the same CAD scene and kinematics as manual mode."""
import numpy as np
import streamlit as st
from core.experiments import CASES, trajectory, workspace
from core.forward_kinematics import fk
from visualization.scene import scene


@st.cache_data(max_entries=12, show_spinner=False)
def cached_workspace(q, mask, bounds, count):
    return workspace(q, mask, bounds, count)


@st.cache_data(show_spinner=False)
def presentation_frames():
    zero, shoulder, wrist = np.deg2rad(list(CASES.values()))
    frames = []
    def hold(label, pose, count):
        frames.extend((label, pose) for _ in range(count))
    hold("原始装配零位", zero, 3)
    _, motion = trajectory([zero, shoulder], 3, 7, "五次")
    frames.extend(("肩肘联动", pose) for pose in motion[1:])
    hold("TCP 位置变化", shoulder, 3)
    hold("正运动学 · 工具齐次矩阵", shoulder, 4)
    _, motion = trajectory([shoulder, wrist], 5, 10, "五次")
    frames.extend(("TCP 轨迹", pose) for pose in motion)
    hold("三轴工作空间", wrist, 5)
    _, motion = trajectory([wrist, zero], 3, 7, "五次")
    frames.extend(("回到零位", pose) for pose in motion[1:])
    tcp = np.array([fk(pose)[:3, 3] for _, pose in frames])
    return frames, tcp


def start():
    st.session_state.tour_index = 0
    st.session_state.tour_playing = True


def show_tour():
    state = st.session_state
    frames, tcp = presentation_frames()
    playing = state.get("tour_playing", False)
    controls = st.columns(4)
    if controls[0].button("暂停", disabled=not playing):
        state.tour_playing = False
        st.rerun()
    if controls[1].button("继续", disabled=playing or state.tour_index >= len(frames)-1):
        state.tour_playing = True
        st.rerun()
    if controls[2].button("重置"):
        state.tour_index = 0
        state.tour_playing = False
        st.rerun()
    if controls[3].button("退出演示"):
        del state.tour_index
        state.tour_playing = False
        st.rerun()

    # Initial full run displays the current frame. Only timed fragment reruns advance.
    first_render = True
    @st.fragment(run_every=0.85 if playing else None)
    def render():
        nonlocal first_render
        if not first_render and state.tour_playing:
            state.tour_index = min(state.tour_index+1, len(frames)-1)
        first_render = False
        index = state.tour_index
        stage, pose = frames[index]
        st.subheader(stage)
        fig = scene(pose, axes=False)
        if stage == "TCP 轨迹":
            start_index = next(i for i,(name,_) in enumerate(frames) if name == stage)
            path = tcp[start_index:index+1]
            fig.add_scatter3d(x=path[:,0], y=path[:,1], z=path[:,2], mode="lines",
                              name="TCP 轨迹", line=dict(color="#b94535", width=6))
        if stage == "三轴工作空间":
            zero = np.zeros(5)
            _, points, _ = cached_workspace(zero, np.array([1,1,1,0,0],bool),
                                            np.tile([[-np.pi/2],[np.pi/2]],(1,5)), 700)
            fig.add_scatter3d(x=points[:,0],y=points[:,1],z=points[:,2],mode="markers",
                              marker=dict(size=2,opacity=.35,color="#519798"),name="三轴采样 · ±90°")
        st.plotly_chart(fig, key="tour_scene", width="stretch", config={"displaylogo":False})
        st.write("TCP / mm", np.round(tcp[index],2).tolist())
        if stage.startswith("正运动学"):
            st.dataframe(fk(pose))
        if index == len(frames)-1 and state.tour_playing:
            state.tour_playing = False
            st.rerun()
    render()

