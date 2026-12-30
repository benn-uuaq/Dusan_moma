"""RCS 3D 시험판 창 — `OperatorWindow` 를 그대로 쓰고 메인 화면만 바꾼다."""

from __future__ import annotations

import os
import sys
import tempfile

from PyQt6.QtCore import QTimer

from smr_operator_ui import app as rcs

from smr_operator_ui_opengl.main_screen import SceneMainScreen
from smr_operator_ui_opengl.state import SceneCollector
from smr_operator_ui_opengl.watch import log, log_to_file


class SceneOperatorWindow(rcs.OperatorWindow):
    """원본 RCS 창 + 3D 메인 화면."""

    #: 장면을 다시 읽는 간격 [ms] — 로봇 값이 10 Hz 로 온다. 바뀐 것이 없으면 그리지 않는다.
    REFRESH_MS = 100

    def __init__(self, **options) -> None:
        self._thickness: tuple[dict, float] | None = None
        # 원본 창은 자기 모듈의 MainScreen 을 만든다 — 만드는 동안만 바꿔 둔다.
        original, rcs.MainScreen = rcs.MainScreen, SceneMainScreen
        try:
            super().__init__(**options)
        finally:
            rcs.MainScreen = original
        self.setWindowTitle(self.windowTitle() + " — 3D 시험판")
        self._watch_thickness()
        self.main_screen.watch_grid(self._grid_known)
        self.collector = SceneCollector(self)
        self._scene_timer = QTimer(self)
        self._scene_timer.setInterval(self.REFRESH_MS)
        self._scene_timer.timeout.connect(self.refresh_scene)
        if self.main_screen.scene is not None:
            self.refresh_scene()
            self.main_screen.scene.snap_view()
            self._scene_timer.start()
        else:
            self.main_screen.show_activity(
                f"3D 화면을 쓸 수 없어 원래 그림으로 보입니다 — {self.main_screen.scene_problem}")

    def refresh_scene(self) -> None:
        """장면을 다시 읽는다. 여기서 난 오류로 RCS 가 꺼지지 않게, 적어 두고 원래 그림으로 돌아간다."""
        scene = self.main_screen.scene
        if scene is None or scene.broken:
            self._scene_timer.stop()
            return
        try:
            self.main_screen.show_scene(self.collector.collect())
            scene.pace.note = f"{scene.width()}x{scene.height()} · {scene.renderer}"
            scene.pace.tick()
        except Exception as error:               # noqa: BLE001 — 그림 때문에 작업이 멈추면 안 된다
            scene.broken = True
            log.exception("3D 장면 읽기 오류")
            scene.failed.emit(f"장면 읽기 오류 ({type(error).__name__})")

    def _grid_known(self) -> bool:
        """구간 · 행 수를 아는가 — ERUT 구역 배치를 받았거나 작업이 도는 중."""
        return self._zone_plan_layout() is not None or self._job_running() or self._erut_layout() is not None

    # ---- 모재 두께 -----------------------------------------------------------------
    def _watch_thickness(self) -> None:
        """ERUT geometry.thickness 를 기억한다 — 원본 RCS 는 옆면 검사에서 두께를 쓰지 않아 버린다."""
        session = self.erut_session
        read = session._read_geometry

        def read_and_keep(content, *args, **kwargs):
            geometry, code, reason = read(content, *args, **kwargs)
            if geometry and not code:
                raw = content["geometry"].get("thickness")
                if isinstance(raw, (int, float)):
                    self._thickness = (dict(geometry), float(raw))
            return geometry, code, reason

        session._read_geometry = read_and_keep

    def target_thickness_mm(self) -> float | None:
        """지금 검사 대상의 벽 두께 [mm]. 받은 적이 없거나 다른 모재 것이면 None."""
        top = self.main_screen.orbit_view.target_thickness()      # 상단면은 RCS 가 두께를 갖고 있다
        if top > 0:
            return top * 1000.0
        if self._thickness is None:
            return None
        geometry, thickness = self._thickness
        now = self._target_geometry()
        same = geometry.get("shape") == now["shape"] and all(
            abs(float(geometry.get(k) or 0.0) - float(now.get(k) or 0.0)) <= 0.5 for k in ("diameter", "height", "width"))
        return thickness if same else None


def main() -> int:
    demo = "--demo" in sys.argv
    if "--offscreen" in sys.argv:
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    if not demo:
        log_to_file()
        application = rcs.create_application()
        window = SceneOperatorWindow()
        window.show_fitted()
        return application.exec()
    # 시연 — 장비 · ERUT 에 붙지 않고, 설정과 기록도 임시 폴더에 둔다.
    with tempfile.TemporaryDirectory(prefix="smr_scene_demo_") as folder:
        os.environ["SMR_SETTINGS_FILE"] = os.path.join(folder, "settings.json")
        os.environ["SMR_DATA_DIR"] = os.path.join(folder, "data")
        os.environ["SMR_ROBOT_CONFIG_DIR"] = os.path.join(folder, "robot_config")
        os.environ.pop("SMR_DATABASE_URL", None)
        from smr_operator_ui_opengl.demo import Demo

        application = rcs.create_application()
        window = SceneOperatorWindow(start_ros=False, start_erut=False)
        window.demo = Demo(window)
        window.show_fitted()
        window.demo.start()
        return application.exec()
