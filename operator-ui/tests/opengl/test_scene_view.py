"""3D 화면을 실제로 그려 본다 — OpenGL 이 없는 곳(offscreen)에서는 원래 그림으로 돌아가는지만 본다."""

from dataclasses import replace

import numpy as np
import pytest
from PyQt6.QtCore import QEvent, QPointF, Qt
from PyQt6.QtGui import QMouseEvent
from PyQt6.QtWidgets import QApplication

from smr_operator_ui_opengl import main_screen
from smr_operator_ui_opengl import view as view_module
from smr_operator_ui_opengl.app import SceneOperatorWindow
from smr_operator_ui_opengl.demo import Demo
from smr_operator_ui_opengl.view import QR_STAND_HEIGHT, SceneView, opengl_problem


def make(qtbot):
    w = SceneOperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(w)
    return w


def test_without_opengl_the_two_drawings_come_back(qtbot, monkeypatch):
    monkeypatch.setattr(main_screen, "opengl_problem", lambda: "시험")
    w = make(qtbot)
    assert w.main_screen.scene is None and not w._scene_timer.isActive()
    assert not w.main_screen.orbit_view.isHidden() and not w.main_screen.rect_view.isHidden()
    assert "원래 그림" in w.main_screen.activity_label.text()
    w.close()


def test_a_failure_while_drawing_also_falls_back(qtbot):
    if opengl_problem():
        pytest.skip("OpenGL 없음")
    w = make(qtbot)
    w.main_screen.scene.failed.emit("시험")
    qtbot.waitUntil(lambda: w.main_screen.scene is None, timeout=2000)
    assert not w.main_screen.orbit_view.isHidden()
    w.refresh_scene()                                    # 그 뒤에 값이 와도 문제없다
    w.close()


def test_the_demo_draws_the_current_zone(qtbot):
    if opengl_problem():
        pytest.skip("OpenGL 없음")
    w = make(qtbot)
    w.setAttribute(Qt.WidgetAttribute.WA_DontShowOnScreen)
    w.resize(1024, 768)
    w.show()
    demo, view = Demo(w), w.main_screen.scene
    while not (view.state.scanning and len(view.state.trail) > 80):
        demo.step()
    view.snap_view()
    image = view.grabFramebuffer()
    ratio = view.devicePixelRatio()
    at = view.on_screen(view._area_point(*view.state.spot, out=0.02))
    color = image.pixelColor(int(at.x() * ratio), int(at.y() * ratio))
    assert color.red() > 200 and color.blue() < 90, "현재 위치에 주황 점이 있다"
    assert w.main_screen.segment_total.text() == "/ 17"
    w.close()


def test_touch_buttons_choose_what_a_drag_does(qtbot):
    """현장은 터치 모니터뿐이다 — 누르고 끄는 것(왼쪽 단추)만으로 돌리고 옮기고 키운다."""
    if opengl_problem():
        pytest.skip("OpenGL 없음")
    w = make(qtbot)
    w.setAttribute(Qt.WidgetAttribute.WA_DontShowOnScreen)
    w.resize(1024, 768)
    w.show()
    main, view = w.main_screen, w.main_screen.scene
    left = Qt.MouseButton.LeftButton

    def drag():
        before = view._camera.copy()
        view._glide.stop()
        for kind, x, buttons in ((QEvent.Type.MouseButtonPress, 250, left), (QEvent.Type.MouseMove, 300, left),
                                 (QEvent.Type.MouseButtonRelease, 300, Qt.MouseButton.NoButton)):
            at = QPointF(x, 220)
            QApplication.sendEvent(view, QMouseEvent(kind, at, view.mapToGlobal(at), left, buttons,
                                                     Qt.KeyboardModifier.NoModifier))
        moved = abs(view._camera - before) > 1e-6
        return bool(moved[:3].any()), bool(moved[4:].any())

    turn, shift = main.drag_buttons["회전"], main.drag_buttons["이동"]
    view.snap_view()
    assert drag() == (False, False), "단추를 안 켰으면 잘못 건드려도 그대로다"
    turn.click()
    assert drag() == (True, False)
    shift.click()
    assert not turn.isChecked() and drag() == (False, True)
    shift.click()
    assert drag() == (False, False), "다시 누르면 꺼진다"
    before = view._camera[3]
    main.zoom_buttons[0].click()
    assert view._camera[3] < before
    main.zoom_buttons[1].click()
    assert view._camera[3] == pytest.approx(before)
    turn.click()
    main.view_buttons.buttons()[0].click()
    assert not turn.isChecked() and not view._hand, "시점 단추를 누르면 자동으로 돌아간다"
    w.close()


@pytest.mark.parametrize("mount, out", [(410.0, 0.0), (0.0, 0.1)])
def test_the_qr_stand_is_on_the_floor_below_the_workpiece(qtbot, mount, out):
    """QR 은 모재에 붙지 않고 아래 바닥에 따로 선다. 거치 높이가 낮으면 모재를 뚫지 않게 앞으로 낸다."""
    if opengl_problem():
        pytest.skip("OpenGL 없음")
    view = SceneView()
    qtbot.addWidget(view)
    view.set_state(replace(view.state, mount=mount, diameter=3000.0))
    at = view._qr_stand_matrix()[:3, 3]
    assert at[2] == 0.0 and np.allclose(at, view.wall.point(0.0, 0.0, out))
    assert out or QR_STAND_HEIGHT < view.wall.bottom, "모재 아래 끝보다 낮다"


def _scene(qtbot, monkeypatch, light):
    if opengl_problem():
        pytest.skip("OpenGL 없음")
    monkeypatch.setattr(view_module, "drawn_by_cpu", lambda: light)
    view = SceneView()
    qtbot.addWidget(view)
    view.setAttribute(Qt.WidgetAttribute.WA_DontShowOnScreen)
    view.resize(420, 300)
    view.show()
    view.snap_view()
    return view


def test_the_machine_moves_smoothly_between_two_values(qtbot, monkeypatch):
    """값은 0.1 초마다 온다 — 그 사이를 이어 그리고, 끝은 받은 값과 똑같다."""
    view = _scene(qtbot, monkeypatch, False)
    first = view.state
    goal = replace(first, vehicle_x=100.0, lift=50.0, joints=tuple(q + 0.1 for q in first.joints), outrigger=True)
    view.set_state(goal)
    assert view.state.vehicle_x == 0.0 and view.state.outrigger, "켜짐 · 꺼짐은 바로 바뀐다"
    view._ease(view._ease_at + view._ease_s / 2)
    s = view.state
    assert (s.vehicle_x, s.lift) == pytest.approx((50, 25)) and s.joints[0] == pytest.approx(first.joints[0] + 0.05)
    view._hand = True                                    # 손으로 돌려 둔 동안에도 끝까지 간다
    qtbot.waitUntil(lambda: view.state == goal, timeout=2000)
    qtbot.waitUntil(lambda: not view._glide.isActive(), timeout=3000)


def test_a_jump_is_drawn_at_once(qtbot, monkeypatch):
    """원점 초기화 · 이음매를 넘을 때 차량이 화면을 가로질러 미끄러지지 않는다. 다른 구역의 현재 위치도 같다."""
    view = _scene(qtbot, monkeypatch, False)
    view.set_state(replace(view.state, vehicle_x=5000.0, spot=(10.0, 0.0)))
    assert view.state.vehicle_x == 5000.0 and view.state.spot == (10.0, 0.0)
    view.set_state(replace(view.state, vehicle_x=0.0, area=(600.0, 0.0, 600.0, 400.0), spot=(20.0, 0.0)))
    assert view.state.vehicle_x == 0.0 and view.state.spot == (20.0, 0.0) and not view._ease_from


def test_without_a_gpu_it_draws_less(qtbot, monkeypatch):
    view = _scene(qtbot, monkeypatch, True)
    drawn = []
    monkeypatch.setattr(view, "update", lambda: drawn.append(1))
    qtbot.wait(150)
    drawn.clear()
    for n in range(40):
        view.set_state(replace(view.state, vehicle_x=float(n + 1)))
        assert view.state.vehicle_x == n + 1, "이어 그리지 않는다"
        qtbot.wait(10)
    assert 2 <= len(drawn) <= 15, len(drawn)
    qtbot.waitUntil(lambda: not view._owed and not view._rest.isActive(), timeout=1000)


def test_the_kind_of_drawing_can_be_forced(monkeypatch):
    for value in ("1", "0"):
        monkeypatch.setenv("SMR_3D_LIGHT", value)
        view_module.drawn_by_cpu.cache_clear()
        assert view_module.drawn_by_cpu() is (value == "1")
    view_module.drawn_by_cpu.cache_clear()


def test_an_error_while_painting_keeps_the_rcs_running(qtbot, monkeypatch, caplog):
    window = make(qtbot)
    window.show()
    qtbot.waitExposed(window)
    scene = window.main_screen.scene
    monkeypatch.setattr(scene, "_draw_robot", lambda: 1 / 0)
    scene.update()
    qtbot.waitUntil(lambda: window.main_screen.scene is None, timeout=5000)
    assert window.isVisible() and window.main_screen.orbit_view.isVisibleTo(window)
    assert "ZeroDivisionError" in caplog.text
    qtbot.wait(250)
    assert not window._scene_timer.isActive()


def test_an_error_while_reading_the_scene_keeps_the_rcs_running(qtbot, monkeypatch, caplog):
    window = make(qtbot)
    monkeypatch.setattr(window.collector, "collect", lambda: {}["없음"])
    qtbot.waitUntil(lambda: window.main_screen.scene is None, timeout=5000)
    assert "KeyError" in caplog.text


def test_stalls_are_counted(monkeypatch, caplog):
    from smr_operator_ui_opengl import watch
    now = [100.0]
    monkeypatch.setattr(watch.time, "monotonic", lambda: now[0])
    pace = watch.Pace(0.1)
    with caplog.at_level("INFO", logger="smr_rcs_3d"):
        for step in [0.1] * 300 + [0.9] + [0.1] * 300:
            now[0] += step
            pace.frame()
            pace.tick()
    assert "1번, 가장 길게 0.80초" in caplog.text
