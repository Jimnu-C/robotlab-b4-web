from streamlit.testing.v1 import AppTest


def test_pages_and_actions():
    app=AppTest.from_file("../app.py",default_timeout=60).run()
    assert not app.exception
    app.sidebar.selectbox[0].select("几何实验 · 三轴").run()
    app.sidebar.slider[1].set_value(17.).run()
    assert app.session_state["pose"][0]==17
    for page in app.sidebar.radio[0].options[1:]:
        app.sidebar.radio[0].set_value(page).run()
        assert not app.exception
        if page in ("逆运动学","工作空间","数学实验","轨迹规划"):
            app.main.button[0].click().run()
            assert not app.exception


