from pathlib import Path

from PyQt5.QtCore import QDateTime, QTimer, Qt, pyqtSignal
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (
    QFrame, QGraphicsDropShadowEffect, QGridLayout, QHBoxLayout, QLabel,
    QMainWindow, QPushButton, QScrollArea, QSizePolicy, QStackedWidget,
    QVBoxLayout, QWidget,
)
from ament_index_python.packages import get_package_share_directory
from slam_experiment_gui.session_manager import workspace_from_environment

from .managers.process_manager import ProcessManager
from .managers.rviz_layout import free_side, positioned_config, screen_split
from .managers.ugv_sender import UGVPathSender
from .mission.gps_path import datum_from_environment, waypoint_document
from .mission.mission_context import MissionContext
from .mission.recording import record_command
from .mission.state_machine import (
    DISPLAY_TEXT, PRE_SLAM_NEXT, STAGE_HOLD_MS, MissionState, MissionStateMachine,
)
from .ros.marker_adapter import aligned_positions_by_role
from .ros.ros_bridge import RosBridge
from .widgets.confirm_card import ConfirmCard
from .widgets.event_log import EventLog
from .widgets.metric_card import MetricCard
from .widgets.mission_progress import MissionProgress
from .widgets.map_view_2d import MapView2D
from .widgets.notice_card import NoticeCard
from .widgets.rviz_embedder import RvizEmbedder
from .voice import MissionVoice
from .voice.phrases import PROCESS_SPEECH, spoken_state


PROGRESS_STEPS = (
    (MissionState.DISTRESS_RECEIVED, "통신 연결"),
    (MissionState.UAV_SEARCHING, "UAV 탐색"),
    (MissionState.MAPPING, "Visual SLAM"),
    (MissionState.FINAL_MAP, "맵 후처리"),
    (MissionState.PATH_VIEW, "Global Path"),
    (MissionState.GPS_CONFIRM, "UGV 전달"),
)

PILL_TEXT = {"idle": "● 대기 중", "live": "● 임무 진행 중", "error": "● 오류"}

THEME = """
QWidget {
    color: #191F28;
    font-family: "Pretendard", "Noto Sans CJK KR", "Noto Sans KR", sans-serif;
    font-size: 26px;
}
QMainWindow, #page, #sidebar { background: #F2F4F6; }
#sidebarScroll, #sidebarScroll > QWidget > QWidget { background: #F2F4F6; }
QScrollBar:vertical { background: transparent; width: 10px; margin: 4px 0; }
QScrollBar::handle:vertical { background: #D4DAE0; border-radius: 5px;
                              min-height: 40px; }
QScrollBar::handle:vertical:hover { background: #B0B8C1; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical { background: none; }
/* A background on the QWidget rule would paint a grey block behind every
   label sitting on a white card, so text stays transparent by default. */
QLabel { background: transparent; }

#brand { border: 0; background: transparent; color: #3182F6;
         font-size: 44px; font-weight: 800; text-align: left; padding: 0; }
#brandSub { color: #8B95A1; font-size: 19px; font-weight: 700; letter-spacing: 2px; }
#clock { color: #4E5968; font-size: 28px; font-weight: 700; }
#pill { background: #FFFFFF; color: #8B95A1; font-size: 22px; font-weight: 700;
        border-radius: 12px; padding: 5px 12px; }
#pill[tone="live"] { background: #E8F3FF; color: #1B64DA; }
#pill[tone="error"] { background: #FEECEE; color: #E02D3C; }

#card { background: #FFFFFF; border-radius: 20px; }
#eyebrow { color: #8B95A1; font-size: 22px; font-weight: 700; letter-spacing: 1px; }
#elapsed { color: #4E5968; font-size: 24px; font-weight: 700; }
#missionId { color: #B0B8C1; font-size: 20px; font-weight: 700; letter-spacing: 1px; }
#hero { color: #191F28; font-size: 42px; font-weight: 800; line-height: 148%; }
#hero[tone="error"] { color: #E02D3C; }

#metricName { color: #8B95A1; font-size: 24px; font-weight: 700; letter-spacing: 1px; }
#metricValue { color: #191F28; font-size: 52px; font-weight: 800; }
#metricUnit { color: #8B95A1; font-size: 26px; font-weight: 700; }
#metricState { color: #8B95A1; font-size: 24px; font-weight: 700; }
#metricState[tone="live"] { color: #048848; }
#metricState[tone="error"] { color: #E02D3C; }
#metricDot { color: #D4DAE0; font-size: 24px; }
#metricDot[tone="live"] { color: #048848; }
#metricDot[tone="error"] { color: #E02D3C; }

#cardTitle { color: #191F28; font-size: 28px; font-weight: 800; }
#stepCounter { background: #F2F4F6; color: #8B95A1; font-size: 24px; font-weight: 800;
               border-radius: 11px; padding: 4px 11px; }

#eventTime { color: #B0B8C1; font-size: 22px; font-weight: 700; }
#eventText { color: #8B95A1; font-size: 24px; font-weight: 600; }
#eventText[tone="latest"] { color: #4E5968; font-weight: 700; }

#viewerCard { background: #FFFFFF; border-radius: 20px; border: 1px solid #E5E8EB; }
QStackedWidget { background: #FFFFFF; }
#rvizHost { background: #FFFFFF; }
#rvizPlaceholder { color: #4E5968; font-size: 28px; font-weight: 800; }
#rvizHint { color: #8B95A1; font-size: 23px; font-weight: 600; }
#rvizGlyph { background: #E8F3FF; color: #3182F6; font-size: 44px;
             border-radius: 22px; min-width: 64px; min-height: 64px; }
#mapView3d { background: #FFFFFF; }
#mapView2d { background: #FFFFFF; }
#mapPair { background: #E5E8EB; }
#mapCaption { color: #191F28; font-size: 30px; font-weight: 800; }
#mapMeta { background: #F2F4F6; color: #4E5968; font-size: 25px; font-weight: 700;
           border-radius: 17px; padding: 4px 11px; }
#mapButton { background: #F2F4F6; border: 0; border-radius: 14px; padding: 7px 14px;
             color: #4E5968; font-size: 23px; font-weight: 700; }
#mapButton:hover { background: #E8F3FF; color: #1B64DA; }
#mapButton:pressed { background: #D6E9FF; }

#overlay { background: rgba(242, 244, 246, 0.94); }
#overlayCard { background: #FFFFFF; border-radius: 28px; border: 1px solid #E5E8EB; }
#overlayCard[tone="alert"] { background: #F04452; border: 0; }
#overlayBadge { color: #8B95A1; font-size: 22px; font-weight: 800; letter-spacing: 3px; }
#overlayBadge[tone="alert"] { color: rgba(255, 255, 255, 0.9); }
#overlayText { color: #191F28; font-size: 44px; font-weight: 800; }
#overlayText[tone="alert"] { color: #FFFFFF; }

#confirmCard { background: #FFFFFF; border: 2px solid #3182F6; border-radius: 20px; }
#noticeCard { border-radius: 20px; }
#noticeCard[tone="good"] { background: #048848; }
#noticeCard[tone="alert"] { background: #E02D3C; }
#noticeBadge { color: rgba(255, 255, 255, 0.88); font-size: 22px; font-weight: 800;
               letter-spacing: 3px; }
#noticeText { color: #FFFFFF; font-size: 34px; font-weight: 800; }
#confirmTitle { color: #191F28; font-size: 28px; font-weight: 800; }
#confirmBody { color: #4E5968; font-size: 22px; line-height: 150%; }
#countdown { color: #3182F6; font-size: 52px; font-weight: 800; }
#primary { background: #3182F6; color: #FFFFFF; border: 0; border-radius: 16px;
           padding: 16px 20px; font-size: 24px; font-weight: 700; }
#primary:hover { background: #1B64DA; }
#primary:pressed { background: #1957C2; }
"""


def repolish(widget):
    """Re-evaluate the property selectors after a tone/state change."""
    widget.style().unpolish(widget)
    widget.style().polish(widget)


def card_shadow(widget):
    """QSS has no box-shadow, so the soft card lift is a graphics effect.

    Never attach one to a widget holding the VTK view: a graphics effect
    routes painting through an offscreen pixmap that native children skip.
    """
    effect = QGraphicsDropShadowEffect(widget)
    effect.setBlurRadius(28)
    effect.setColor(QColor(20, 30, 45, 26))
    effect.setOffset(0, 5)
    widget.setGraphicsEffect(effect)




class MissionWindow(QMainWindow):
    rates_ready = pyqtSignal(dict)
    marker_ready = pyqtSignal(object)
    path_ready = pyqtSignal(object)
    costmap_ready = pyqtSignal(object)

    def __init__(self):
        super().__init__()
        self.setWindowTitle("CO-UV Mission Control")
        self.resize(1440, 810)
        self.workspace = workspace_from_environment()
        self.context = None
        self.fsm = MissionStateMachine(self._state_changed)
        self.processes = ProcessManager(self)
        self.processes.finished.connect(self._process_finished)
        self.processes.output.connect(self._process_output)
        self.processes.started.connect(self._process_started)
        self.rates = {"color": 0.0, "depth": 0.0, "odom": 0.0}
        self._slam_process_started = False
        self._closing = False
        self.map_view = None
        self._progress_state = MissionState.IDLE
        self._confirm_handler = None
        self._step_times = [""] * len(PROGRESS_STEPS)
        self._started_at = None
        self._path_poses = []
        self._path_frame = "map"
        self._waypoints = None
        self.ugv = UGVPathSender()
        self._build_ui()
        self.voice = MissionVoice(self)
        self.voice.unavailable.connect(
            lambda reason: self._log(f"음성 안내 사용 불가: {reason}"))
        self.voice.start()
        self.rates_ready.connect(self._set_rates)
        self.marker_ready.connect(self._on_marker)
        self.path_ready.connect(self._path_received)
        self.costmap_ready.connect(self._costmap_received)
        self.ros = RosBridge(self.rates_ready.emit, self.marker_ready.emit,
                             self.path_ready.emit, self.costmap_ready.emit)
        try:
            self.ros.start()
        except (ImportError, RuntimeError) as error:
            self._log(f"ROS monitor unavailable: {error}")
        self.clock = QTimer(self)
        self.clock.timeout.connect(self._tick_clock)
        self.clock.start(1000)
        self.health = QTimer(self)
        self.health.timeout.connect(self._check_slam_ready)
        self.health.start(250)
        self._log("시스템 준비 완료")
        self.voice.say("임무 통제 시스템이 준비되었습니다")
        self._start_decompressor()

    def _build_ui(self):
        root = QWidget()
        root.setObjectName("page")
        root_layout = QHBoxLayout(root)
        root_layout.setContentsMargins(22, 20, 22, 20)
        root_layout.setSpacing(20)

        sidebar = QWidget()
        sidebar.setObjectName("sidebar")
        sidebar.setMinimumWidth(360)
        side = QVBoxLayout(sidebar)
        side.setContentsMargins(0, 0, 0, 0)
        side.setSpacing(14)
        # Stretch factors, not fixed heights: the cards share the column so
        # the panel stays balanced at any window size.
        side.addLayout(self._build_brand_row())
        # The confirmation takes the hero slot instead of covering the window,
        # so the map and the ArUco debug view stay usable while it counts down.
        self.hero_stack = QStackedWidget()
        self.hero_stack.addWidget(self._build_hero_card())
        self.confirm = ConfirmCard()
        self.confirm.confirmed.connect(self._confirmed)
        self.hero_stack.addWidget(self.confirm)
        self.notice = NoticeCard()
        self.notice.expired.connect(self._notice_expired)
        self.hero_stack.addWidget(self.notice)
        side.addWidget(self.hero_stack, 3)
        side.addLayout(self._build_metric_grid(), 5)
        self.progress = MissionProgress([label for _state, label in PROGRESS_STEPS])
        side.addWidget(self.progress, 5)
        self.event = EventLog()
        side.addWidget(self.event, 3)

        # Live SLAM still needs an RViz process; the finished map and the
        # global path are drawn in-process by MapView3D.
        self.rviz_host = RvizEmbedder()
        self.map_2d = MapView2D()
        self.viewer = QStackedWidget()
        self.viewer.addWidget(self.rviz_host)
        viewer_card = QFrame()
        viewer_card.setObjectName("viewerCard")
        viewer_layout = QVBoxLayout(viewer_card)
        viewer_layout.setContentsMargins(1, 1, 1, 1)
        viewer_layout.addWidget(self.viewer)

        # Even split: controls on the left, the map view on the right.
        # Scrollable so a large type scale can never cut the panel off on a
        # shorter screen; with room to spare the cards still stretch to fill.
        panel = QScrollArea()
        panel.setObjectName("sidebarScroll")
        panel.setWidget(sidebar)
        panel.setWidgetResizable(True)
        panel.setFrameShape(QFrame.NoFrame)
        panel.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        root_layout.addWidget(panel, 1)
        root_layout.addWidget(viewer_card, 1)
        self.setCentralWidget(root)
        self._build_overlay(root)
        self.setStyleSheet(THEME)

    def _build_brand_row(self):
        row = QHBoxLayout()
        row.setContentsMargins(4, 2, 4, 0)
        row.setSpacing(12)
        brand = QVBoxLayout()
        brand.setSpacing(2)
        self.logo = QPushButton("CO-UV")
        self.logo.setObjectName("brand")
        self.logo.setFlat(True)
        self.logo.setCursor(Qt.PointingHandCursor)
        self.logo.clicked.connect(self._logo_clicked)
        subtitle = QLabel("MISSION CONTROL")
        subtitle.setObjectName("brandSub")
        brand.addWidget(self.logo)
        brand.addWidget(subtitle)
        status = QVBoxLayout()
        status.setSpacing(8)
        self.time_label = QLabel(alignment=Qt.AlignRight)
        self.time_label.setObjectName("clock")
        self.system_pill = QLabel(PILL_TEXT["idle"])
        self.system_pill.setObjectName("pill")
        self.system_pill.setProperty("tone", "idle")
        status.addWidget(self.time_label)
        status.addWidget(self.system_pill, 0, Qt.AlignRight)
        row.addLayout(brand)
        row.addStretch()
        row.addLayout(status)
        return row

    def _build_hero_card(self):
        card = QFrame()
        card.setObjectName("card")
        card.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Expanding)
        layout = QVBoxLayout(card)
        layout.setContentsMargins(30, 18, 30, 18)
        layout.setSpacing(12)
        head = QHBoxLayout()
        eyebrow = QLabel("현재 상태")
        eyebrow.setObjectName("eyebrow")
        self.elapsed = QLabel("--:--")
        self.elapsed.setObjectName("elapsed")
        head.addWidget(eyebrow)
        head.addStretch()
        head.addWidget(self.elapsed)
        layout.addLayout(head)
        layout.addStretch()
        self.status = QLabel(DISPLAY_TEXT[MissionState.IDLE])
        self.status.setObjectName("hero")
        self.status.setProperty("tone", "normal")
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        layout.addStretch()
        self.mission_id = QLabel("MISSION  —")
        self.mission_id.setObjectName("missionId")
        layout.addWidget(self.mission_id)
        card_shadow(card)
        return card

    def _build_metric_grid(self):
        grid = QGridLayout()
        grid.setSpacing(12)
        self.metrics = {}
        for index, (key, title, unit) in enumerate((
            ("color", "COLOR", "Hz"),
            ("depth", "DEPTH", "Hz"),
            ("odom", "VO ODOM", "Hz"),
            ("slam", "SLAM", ""),
        )):
            card = MetricCard(title, unit)
            card_shadow(card)
            self.metrics[key] = card
            grid.addWidget(card, index // 2, index % 2)
        return grid

    def _build_overlay(self, root):
        self.overlay = QWidget(root)
        self.overlay.setObjectName("overlay")
        layout = QVBoxLayout(self.overlay)
        layout.setContentsMargins(72, 72, 72, 72)
        self.overlay_card = QFrame()
        self.overlay_card.setObjectName("overlayCard")
        self.overlay_card.setProperty("tone", "normal")
        card_layout = QVBoxLayout(self.overlay_card)
        card_layout.setContentsMargins(48, 44, 48, 44)
        card_layout.setSpacing(16)
        self.overlay_badge = QLabel("MISSION", alignment=Qt.AlignCenter)
        self.overlay_badge.setObjectName("overlayBadge")
        self.overlay_badge.setProperty("tone", "normal")
        self.overlay_text = QLabel(alignment=Qt.AlignCenter)
        self.overlay_text.setObjectName("overlayText")
        self.overlay_text.setProperty("tone", "normal")
        self.overlay_text.setWordWrap(True)
        card_layout.addWidget(self.overlay_badge)
        card_layout.addWidget(self.overlay_text)
        layout.addStretch()
        layout.addWidget(self.overlay_card)
        layout.addStretch()
        self.overlay.hide()

    def _start_decompressor(self):
        """Own the decompressed camera stream for the whole session.

        The rate cards read these topics from the moment the window opens, and
        restarting the decompressor mid-mission would drop the SLAM input, so
        it runs here rather than inside the SLAM launch.
        """
        try:
            self.processes.start(
                "decompressor", "ros2",
                ["launch", "uav_camera_receiver", "uav_camera_receiver.launch.py"])
        except (RuntimeError, KeyError) as error:
            self._log(f"압축 해제 노드를 시작할 수 없습니다: {error}")
            return
        self._log("압축 해제 노드 시작")

    def _logo_clicked(self):
        if self.fsm.state == MissionState.IDLE:
            self.start_mission()
        elif self.fsm.state in (
            MissionState.SLAM_STARTING,
            MissionState.MAPPING,
            MissionState.RETURNING,
        ):
            # Hidden operator control: finish the live mapping stage, not the
            # application. The normal SLAM exit callback verifies the DB and
            # continues into map post-processing.
            self.flight_complete()

    def start_mission(self):
        if self.fsm.state != MissionState.IDLE:
            return
        self.fsm.transition(MissionState.DISTRESS_RECEIVED)
        self._hold_then_advance(MissionState.DISTRESS_RECEIVED)

    def _hold_then_advance(self, state):
        following = PRE_SLAM_NEXT.get(state)
        if following is not None:
            QTimer.singleShot(STAGE_HOLD_MS[state],
                              lambda: self._advance_show(following))

    def _advance_show(self, state):
        if state == MissionState.POLYGON_SETTING:
            self.overlay.hide()
        self.fsm.transition(state)
        self._hold_then_advance(state)
        if state == MissionState.SLAM_STARTING:
            self._start_slam()

    #: Route the mission's plan must pass through, as JSON [[x, y], ...] in
    #: the aligned map frame. Laid out per site, so it lives beside the other
    #: workspace config rather than in the code.
    VIA_POINTS_FILE = Path("config") / "via_points.json"

    def _start_slam(self):
        via_points = MissionContext.load_via_points(
            self.workspace / self.VIA_POINTS_FILE)
        self.context = MissionContext.create(
            self.workspace / "missions", via_points)
        if via_points:
            self._log(f"경유점 {len(via_points)}개 적용")
        self.mission_id.setText(f"MISSION  {self.context.mission_id}")
        # decompress:=false - the GUI already owns that node, and launching a
        # second one would fight the first for the same output topics.
        args = ["launch", "uav_slam", "slam_bringup.launch.py", "decompress:=false", "rviz:=false",
                f"database_path:={self.context.database}", "delete_db_on_start:=true"]
        self.processes.start("slam", "ros2", args)
        self._slam_process_started = True
        self._start_recording()
        slam_share = Path(get_package_share_directory("uav_slam"))
        rviz_config = positioned_config(
            slam_share / "rviz" / "camera_only_slam.rviz",
            *self._rviz_area(),
        )
        self.processes.start(
            "live_rviz", "rviz2",
            ["-d", str(rviz_config)])

    def _rviz_area(self):
        """Where to put the SLAM RViz window: opposite this one."""
        screen = self.screen() if hasattr(self, "screen") else None
        if screen is None:
            from PyQt5.QtWidgets import QApplication
            screen = QApplication.primaryScreen()
        if screen is None:
            return (0, 0, 1100, 850)
        area = screen.availableGeometry()
        beside = free_side(area, self.frameGeometry())
        if beside is not None:
            return beside
        # The dashboard covers the screen; fall back to the planned split.
        rviz, _dashboard = screen_split(area, self.minimumSizeHint().width())
        return rviz

    def _start_recording(self):
        """Record everything the UAV sends, plus the ArUco debug view."""
        bag = self.context.bag
        try:
            self.processes.start("bag", "ros2", record_command(bag))
        except (RuntimeError, KeyError) as error:
            self._log(f"녹화를 시작할 수 없습니다: {error}")
            return
        self.context.outputs["bag"] = str(bag)
        self.context.save()
        self._log(f"녹화 시작: {bag.name}")

    def _check_slam_ready(self):
        if self.fsm.state == MissionState.SLAM_STARTING and self._slam_process_started and all(v > 0 for v in self.rates.values()):
            self.fsm.transition(MissionState.MAPPING)
            self._set_metric("slam", "활성", "매핑 중", "live")

    def _on_marker(self, marker):
        if not self.context:
            return
        if marker.marker_type == "vehicle":
            self.context.vehicle_position_map = marker.position_map
            self._notify("차량 확인",
                         f"차량 마커 인식 완료\nID {marker.marker_id}", "good")
        elif marker.marker_type == "victim":
            self.context.victim_position_map = marker.position_map
            self._notify("조난자 발견",
                         f"조난자 마커 인식 완료  ID {marker.marker_id}\n"
                         "나머지 비행을 완료한 후 복귀합니다.", "alert")
            if self.fsm.state == MissionState.MAPPING:
                self.fsm.transition(MissionState.RETURNING)
        self.context.save()

    def _notify(self, badge, text, tone):
        """Left-panel notice. A pending confirmation outranks it: that one is
        waiting on the operator, so it must not be covered."""
        self._log(text.replace("\n", "  "))
        if self.hero_stack.currentWidget() is self.confirm:
            return
        self.notice.show_notice(badge, text, tone)
        self.hero_stack.setCurrentWidget(self.notice)

    def _notice_expired(self):
        if self.hero_stack.currentWidget() is self.notice:
            self.hero_stack.setCurrentIndex(0)

    def flight_complete(self):
        """Stable integration point for the future UAV flight-state topic."""
        if self.fsm.state in (
            MissionState.SLAM_STARTING,
            MissionState.MAPPING,
            MissionState.RETURNING,
        ):
            self.fsm.transition(MissionState.MAP_SAVING)
            self.processes.stop("slam")
            # The UAV stream stops mattering once the flight is over.
            self.processes.stop("bag")

    def _process_finished(self, name, code):
        if name == "bag" and not self._closing:
            self._log(f"녹화 종료 ({code})")
        if name == "decompressor" and not self._closing:
            self._log(f"압축 해제 노드가 종료되었습니다 ({code})")
        if name == "slam" and self.fsm.state == MissionState.MAP_SAVING:
            # ros2 launch may report the SIGINT-derived status even though
            # RTAB-Map completed its normal database flush.
            if code in (0, 2, 130, -2) and self.context.database.is_file():
                self.processes.stop("live_rviz")
                self.fsm.transition(MissionState.MAP_PROCESSING)
                self.processes.start("postprocess", "ros2", ["run", "co_uv_mission_gui", "mission_map_postprocess", str(self.context.database), str(self.context.root)])
            else:
                self.fsm.transition(MissionState.ERROR, "RTAB-Map DB 저장 실패")
        elif name == "postprocess" and self.fsm.state == MissionState.MAP_PROCESSING:
            manifest = self.context.root / "map" / "postprocess.json"
            if code != 0 or not manifest.is_file():
                reason = "맵 후처리 실패"
            else:
                # Drawn before the transition: FINAL_MAP has no edge to ERROR,
                # so a rendering failure has to be reported from here.
                reason = self._show_final_map(manifest)
            if reason:
                self.fsm.transition(MissionState.ERROR, reason)
            else:
                self.fsm.transition(MissionState.FINAL_MAP)
                # The map is already on screen; this pause only lets the
                # operator read it before the path prompt covers it.
                QTimer.singleShot(1500, self._show_path_confirmation)
        elif name == "path" and self.fsm.state == MissionState.PATH_GENERATING:
            self.fsm.transition(MissionState.ERROR, f"Planner가 경로 생성 전에 종료됨 ({code})")

    def _ensure_map_view(self):
        if self.map_view is None:
            try:
                from .widgets.map_view_3d import MapView3D
                self.map_view = MapView3D()
            except Exception as error:  # VTK or OpenGL unavailable
                self._log(f"3D 뷰 사용 불가: {error}")
                return None
            maps = QWidget()
            maps.setObjectName("mapPair")
            # Stacked, not side by side: the 3-D map on top, the 2-D
            # navigation grid under it.
            layout = QVBoxLayout(maps)
            layout.setContentsMargins(0, 0, 0, 0)
            layout.setSpacing(1)
            layout.addWidget(self.map_view, 1)
            layout.addWidget(self.map_2d, 1)
            self.viewer.addWidget(maps)
            self._map_pair = maps
        return self.map_view

    def _show_final_map(self, manifest):
        """Render the finished map in-process; returns a reason on failure."""
        view = self._ensure_map_view()
        if view is None:
            return "3D 뷰를 초기화할 수 없습니다"
        try:
            markers = view.load_manifest(manifest)
        except Exception as error:
            return f"최종 맵 표시 실패: {error}"
        self.viewer.setCurrentWidget(self._map_pair)
        # The path is planned on the grid built from the levelled cloud, so
        # the aligned marker positions are the ones a request may use.
        aligned = aligned_positions_by_role(markers)
        self.context.vehicle_position_aligned = aligned.get("vehicle")
        self.context.victim_position_aligned = aligned.get("victim")
        self.context.save()
        self.map_2d.set_markers(aligned)
        try:
            import json
            payload = json.loads(Path(manifest).read_text(encoding="utf-8"))
            self.map_2d.load_static_map(payload["map_yaml"])
        except Exception as error:
            # The 3-D view still carries the mission; say so and move on.
            self._log(f"2D 맵을 불러오지 못했습니다: {error}")
        self._log(
            f"최종 맵 표시 완료 (마커 {len(markers)}개, "
            f"정합 좌표 {len(aligned)}개)")
        return None

    def _ask(self, title, body, button, handler, seconds=30):
        self._confirm_handler = handler
        self.confirm.ask(title, body, button, seconds)
        self.hero_stack.setCurrentWidget(self.confirm)

    def _confirmed(self):
        self.hero_stack.setCurrentIndex(0)
        handler, self._confirm_handler = self._confirm_handler, None
        if handler:
            handler()

    def _show_path_confirmation(self):
        if self.fsm.state != MissionState.FINAL_MAP:
            return
        self.fsm.transition(MissionState.PATH_CONFIRM)
        self._ask("Global Path 생성",
                  "UGV 위치에서 조난자 위치까지 경로를 생성합니다.\n"
                  "미선택 시 30초 후 자동으로 시작됩니다.",
                  "경로 생성", self._generate_path)

    def _generate_path(self):
        if not self.context or not self._path_endpoints():
            self.fsm.transition(
                MissionState.ERROR, "정합된 차량/조난자 좌표가 없습니다")
            return
        self.fsm.transition(MissionState.PATH_GENERATING)
        # Nav2 planner is retained as the real planner. Its launch result is not
        # considered path success; /mission/global_path integration is next.
        maps = list((self.context.root / "navigation").glob("**/nav2_map.yaml"))
        if not maps:
            self.fsm.transition(MissionState.ERROR, "2D map이 없습니다")
            return
        self.processes.start("path", "ros2", ["launch", "ugv_bringup", "ugv_nav2_planning.launch.py", f"map:={maps[0]}", "launch_rviz:=false"])
        self._path_attempts = 0
        self.path_request_timer = QTimer(self)
        self.path_request_timer.timeout.connect(self._request_path_again)
        self.path_request_timer.start(1000)

    def _path_endpoints(self):
        """Start and goal in the aligned frame Nav2's map was built in."""
        start = self.context.vehicle_position_aligned
        goal = self.context.victim_position_aligned
        return (start, goal) if start and goal else None

    def _request_path_again(self):
        if self.fsm.state != MissionState.PATH_GENERATING:
            self.path_request_timer.stop()
            return
        self._path_attempts += 1
        self.ros.request_path(*self._path_endpoints(),
                              via_points=self.context.via_points)
        if self._path_attempts >= 30:
            self.path_request_timer.stop()
            self.processes.stop("path")
            self.fsm.transition(MissionState.ERROR, "Nav2 경로 생성 시간 초과")

    def _path_received(self, message):
        if self.fsm.state != MissionState.PATH_GENERATING:
            return
        import json
        self.path_request_timer.stop()
        poses = [[p.pose.position.x, p.pose.position.y, p.pose.position.z]
                 for p in message.poses]
        path_file = self.context.root / "navigation" / "global_path.json"
        path_file.write_text(json.dumps({"frame_id": message.header.frame_id,
                                         "poses": poses}, indent=2) + "\n",
                             encoding="utf-8")
        self.context.outputs["global_path"] = str(path_file)
        self.context.save()
        if self.map_view is not None:
            self.map_view.show_path(poses)
        self.map_2d.set_path(poses)
        self._path_poses = poses
        self._path_frame = message.header.frame_id
        self.fsm.transition(MissionState.PATH_VIEW)
        # The path is on both maps now; this pause is for reading it before
        # the conversion stage takes the status card.
        QTimer.singleShot(2500, self._convert_to_gps)

    # The conversion stage is on screen this long before the hand-off is
    # offered, matching the pace of the other scripted stages.
    GPS_CONVERT_MS = 3000

    def _convert_to_gps(self):
        """Turn the planned path into the GNSS waypoint list for the UGV.

        The document is written either way. With no datum configured it carries
        map coordinates and says so, rather than inventing a latitude.
        """
        if self.fsm.state != MissionState.PATH_VIEW:
            return
        import json

        self.fsm.transition(MissionState.GPS_CONVERTING)
        datum = datum_from_environment()
        document = waypoint_document(self.context.mission_id, self._path_frame,
                                     self._path_poses, datum)
        target = self.context.root / "navigation" / "ugv_waypoints.json"
        target.write_text(
            json.dumps(document, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8")
        self.context.outputs["ugv_waypoints"] = str(target)
        self.context.save()
        self._waypoints = document
        count = document["waypoint_count"]
        if document["converted"]:
            self._log(f"GPS 좌표 변환 완료: waypoint {count}개")
        else:
            self._log(f"GNSS 기준점(CO_UV_MAP_DATUM) 미설정 · 맵 좌표로 저장 "
                      f"(waypoint {count}개)")
        QTimer.singleShot(self.GPS_CONVERT_MS, self._show_gps_confirmation)

    def _show_gps_confirmation(self):
        if self.fsm.state != MissionState.GPS_CONVERTING:
            return
        self.fsm.transition(MissionState.GPS_CONFIRM)
        self._ask("UGV 경로 전달",
                  f"변환된 waypoint {self._waypoints['waypoint_count']}개를 "
                  "UGV에 전달합니다.\n미선택 시 30초 후 자동으로 전달됩니다.",
                  "UGV로 전달", self._send_to_ugv)

    def _send_to_ugv(self):
        result = self.ugv.send(self._waypoints)
        count = result.get("waypoint_count", 0)
        if result.get("sent"):
            self._log(f"UGV 전달 완료: waypoint {count}개")
        else:
            self._log(f"UGV 전달 (화면 표시 전용): waypoint {count}개 · "
                      f"{result.get('endpoint')}")
        self.fsm.transition(MissionState.COMPLETE)

    def _costmap_received(self, message):
        """The planner's own costmap, inflation layer included."""
        try:
            self.map_2d.set_costmap(message)
        except Exception as error:
            self._log(f"코스트맵 표시 실패: {error}")

    def _set_rates(self, rates):
        self.rates = rates
        for key, value in rates.items():
            live = value > 0
            self._set_metric(
                key, f"{value:.1f}",
                "수신 중" if live else "연결 끊김",
                "live" if live else "off", sample=value)

    def _set_metric(self, key, value, state, tone, sample=None):
        self.metrics[key].set_reading(value, state, tone, sample)

    def _state_changed(self, _old, new, detail):
        if new is MissionState.ERROR:
            self.notice.cancel()
            self.confirm.cancel()
            self._confirm_handler = None
            self.hero_stack.setCurrentIndex(0)
        text = detail or DISPLAY_TEXT[new]
        self.status.setText(text)
        self.status.setProperty(
            "tone", "error" if new is MissionState.ERROR else "normal")
        repolish(self.status)
        tone = ("error" if new is MissionState.ERROR else
                "idle" if new is MissionState.IDLE else "live")
        self.system_pill.setText(PILL_TEXT[tone])
        self.system_pill.setProperty("tone", tone)
        repolish(self.system_pill)
        self.voice.say(spoken_state(new))
        if new == MissionState.DISTRESS_RECEIVED:
            self._started_at = QDateTime.currentDateTime()
            self._show_overlay(DISPLAY_TEXT[new], alert=True)
        self._update_progress(new)
        self._log(text)

    def _show_overlay(self, text, alert=False):
        tone = "alert" if alert else "normal"
        for widget in (self.overlay_card, self.overlay_badge, self.overlay_text):
            widget.setProperty("tone", tone)
            repolish(widget)
        self.overlay_badge.setText("긴급 상황" if alert else "MISSION")
        self.overlay_text.setText(text)
        self.overlay.setGeometry(self.centralWidget().rect())
        self.overlay.raise_()
        self.overlay.show()

    def _update_progress(self, state):
        """ERROR is the last enum member, so it cannot stand in for progress:
        the run is pinned at the step it failed on instead."""
        failed = state is MissionState.ERROR
        if not failed:
            self._progress_state = state
        rank = list(MissionState).index(self._progress_state)
        states = []
        marked = False
        for index, (milestone, _label) in enumerate(PROGRESS_STEPS):
            target = list(MissionState).index(milestone)
            if rank > target:
                states.append("done")
                if not self._step_times[index]:
                    self._step_times[index] = QDateTime.currentDateTime().toString("HH:mm")
            elif failed and not marked:
                states.append("error")
                marked = True
            elif rank == target:
                states.append("current")
            else:
                states.append("todo")
        pending = {"current": "진행 중", "error": "실패", "todo": "대기"}
        notes = [self._step_times[index] if state_name == "done"
                 else pending[state_name]
                 for index, state_name in enumerate(states)]
        self.progress.set_states(states, notes)

    def _process_output(self, name, output):
        line = output.strip().splitlines()
        if line:
            self._log(f"{name}: {line[-1]}")

    def _log(self, text):
        self.event.append(QDateTime.currentDateTime().toString("HH:mm:ss"), text)

    def _tick_clock(self):
        self.time_label.setText(QDateTime.currentDateTime().toString("HH:mm:ss"))
        if self._started_at is not None:
            seconds = self._started_at.secsTo(QDateTime.currentDateTime())
            self.elapsed.setText(
                f"경과 {seconds // 60:02d}:{seconds % 60:02d}")

    def _process_started(self, name, pid):
        self.voice.say(PROCESS_SPEECH.get(name))
        if name == "live_rviz":
            self.viewer.setCurrentWidget(self.rviz_host)
            self.rviz_host.attach_process(pid)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, "overlay"):
            self.overlay.setGeometry(self.centralWidget().rect())

    def closeEvent(self, event):
        if self._closing:
            event.accept()
            return
        self._closing = True
        self.voice.shutdown()
        self.rviz_host.detach()
        if self.map_view is not None:
            self.map_view.shutdown()
        # Generous SIGINT window: closing mid-mapping gives RTAB-Map time to
        # flush its database before the escalation reaches it.
        self.processes.shutdown(grace_ms=8000)
        self.ros.shutdown()
        event.accept()
