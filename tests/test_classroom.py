import numpy as np
from classroom import presentation_frames
from core.forward_kinematics import fk
from streamlit.testing.v1 import AppTest


def test_tour_stages_and_tcp():
    frames,tcp=presentation_frames()
    assert np.allclose(frames[0][1],0) and np.allclose(frames[-1][1],0)
    assert len(dict.fromkeys(stage for stage,_ in frames))==7
    assert np.allclose(tcp,[fk(q)[:3,3] for _,q in frames])
    assert np.linalg.norm(tcp.max(axis=0)-tcp.min(axis=0))>10


def test_manual_pose_survives_tour():
    app=AppTest.from_file("../app.py",default_timeout=40).run()
    app.sidebar.selectbox[0].select("几何实验 · 三轴").run()
    app.sidebar.slider[1].set_value(17.).run()
    def click(label):
        next(b for b in app.main.button if b.label==label).click().run()
        assert not app.exception
    for label in ["开始演示","暂停","继续","重置","退出演示"]:
        click(label)
    assert app.session_state["pose"]==[17.,0.,0.,0.,0.]

