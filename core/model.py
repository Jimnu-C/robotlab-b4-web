from pathlib import Path
import json
import streamlit as st
import numpy as np

ROOT=Path(__file__).resolve().parents[1]


@st.cache_data(show_spinner=False)
def read(name):
    return json.loads((ROOT/"data"/(name+".json")).read_text(encoding="utf8"))


manifest=read("component_manifest")
B=np.array(read("base_frame")["T_BS"])
joints=read("joint_config")
points=np.array([j["point_B"] for j in joints])
axes=np.array([j["axis_B"] for j in joints])
dh=read("dh_parameters")
rows=np.array(dh["rows"])
home=np.array(dh["frames_B0"])
tool=read("tcp_parameters")
tcp0=np.array(tool["T_B_TCP0"])
offset=np.array(tool["T_5_TCP"])

