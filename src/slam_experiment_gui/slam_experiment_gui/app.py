"""PyQt5 dashboard for repeatable camera-only SLAM experiments."""

import json
import queue
import sys
import time
from collections import Counter
from datetime import datetime
from pathlib import Path
from typing import Optional

from PyQt5.QtCore import QProcess, QTimer, QUrl, Qt
from PyQt5.QtGui import QColor, QDesktopServices, QFont
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QSpinBox,
    QSplitter,
    QStatusBar,
    QTextEdit,
    QTreeWidget,
    QTreeWidgetItem,
    QVBoxLayout,
    QWidget,
)

from .db_analyzer import analyze_database
from .event_detector import EventDetector
from .models import RosSignal, SessionPaths, SlamEvent
from .process_manager import SlamProcessManager
from .rate_card import RateCard
from .ros_monitor import RosMonitor
from .session_manager import (
    create_session_paths,
    load_existing_session_paths,
    validate_map_name,
    workspace_from_environment,
    write_json,
)
from .theme import (
    SEVERITY_COLOURS,
    STYLESHEET,
    TEXT_SUBTLE,
    card_shadow,
    repolish,
)
from .topic_rates import STAGES, reading

#: How often the rate cards redraw. Faster than this only adds sparkline
#: samples that carry no new shape, since the rate window itself is 3 s.
RATE_REFRESH_MS = 500


def field_label(text: str) -> QLabel:
    """A form caption: muted, so the value beside it carries the emphasis."""
    label = QLabel(text)
    label.setObjectName("fieldLabel")
    return label


def reset_countdown_spin() -> QSpinBox:
    """Consecutive VO failures tolerated before odometry resets.

    The range starts at 0, which is RTAB-Map's own default and could not be
    asked for here before. A diagnostic run wants it; a mission does not,
    and the tooltip says why.
    """
    spin = QSpinBox()
    spin.setRange(0, 100)
    spin.setValue(10)
    spin.setToolTip(
        "연속 등록 실패가 이 횟수에 닿으면 odometry를 reset합니다. "
        "reset은 map_id를 쪼개지만 매핑은 계속됩니다.\n\n"
        "회복되는 실패는 3~4프레임 안에 돌아오고 그 이상은 돌아오지 "
        "않으므로, 10이면 이미 충분히 기다립니다.\n\n"
        "0 = reset 안 함. 한 번 추적을 잃으면 그 비행 내내 죽습니다 "
        "(같은 bag 재생에서 2.5초 만에 죽고 남은 58초를 전부 잃었습니다). "
        "진단 목적으로만 쓰세요."
    )
    return spin


class MapCloudViewerDialog(QDialog):
    """Settings used when exporting all map IDs to RViz."""

    def __init__(self, database: Path, parent=None) -> None:
        super().__init__(parent)
        self.database = database
        self.setWindowTitle("전체 Map ID RViz 설정")
        self.setMinimumWidth(1100)
        layout = QVBoxLayout(self)
        description = QLabel(
            f"DB: {database}\n\n"
            "DB의 유효한 map_id를 각각 포인트클라우드로 조립합니다. "
            "자동 수평 정합을 사용하면 map별 바닥면을 따로 수평화하고 "
            "연속 map의 경계 pose를 자동으로 접합합니다."
        )
        description.setWordWrap(True)
        description.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(description)

        form = QFormLayout()
        self.optimization_combo = QComboBox()
        self.optimization_combo.addItem("원시 Odometry pose (권장)", 3)
        self.optimization_combo.addItem("전체 그래프 최적화", 0)
        self.optimization_combo.addItem("반복 그래프 최적화", 1)
        self.optimization_combo.addItem("DB에 저장된 최적화 pose", 2)
        form.addRow("Pose 방식", self.optimization_combo)

        self.horizontal_check = QCheckBox("Map ID별 자동 수평 정합")
        self.horizontal_check.setChecked(True)
        self.horizontal_check.setToolTip(
            "단일 노드 map은 제외하고, 각 map의 평면을 자동 추정해 수평화한 뒤 "
            "마지막/첫 odometry pose를 같은 위치로 접합합니다."
        )
        self.horizontal_check.toggled.connect(self._horizontal_toggled)
        form.addRow("자동 정합", self.horizontal_check)
        self._horizontal_toggled(True)

        self.decimation_spin = QSpinBox()
        self.decimation_spin.setRange(1, 16)
        self.decimation_spin.setValue(4)
        self.decimation_spin.setToolTip("Depth 이미지 샘플링 간격. 작을수록 조밀하고 느립니다.")
        form.addRow("Depth decimation", self.decimation_spin)

        self.voxel_spin = QDoubleSpinBox()
        self.voxel_spin.setRange(0.0, 0.5)
        self.voxel_spin.setDecimals(3)
        self.voxel_spin.setSingleStep(0.01)
        self.voxel_spin.setSuffix(" m")
        self.voxel_spin.setValue(0.03)
        self.voxel_spin.setToolTip("0이면 voxel filtering을 사용하지 않습니다.")
        form.addRow("Voxel 크기", self.voxel_spin)

        self.range_spin = QDoubleSpinBox()
        self.range_spin.setRange(0.0, 50.0)
        self.range_spin.setDecimals(1)
        self.range_spin.setSingleStep(0.5)
        self.range_spin.setSuffix(" m")
        self.range_spin.setValue(5.0)
        self.range_spin.setToolTip("0이면 최대 depth 제한을 사용하지 않습니다.")
        form.addRow("최대 Depth", self.range_spin)

        self.regenerate_check = QCheckBox("기존 cloud 캐시를 무시하고 다시 생성")
        self.regenerate_check.setChecked(False)
        form.addRow("재생성", self.regenerate_check)
        layout.addLayout(form)

        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.button(QDialogButtonBox.Ok).setText("생성 후 RViz 열기")
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def command_arguments(self):
        arguments = [
            "run",
            "slam_experiment_gui",
            "slam_map_viewer",
            str(self.database),
            "--optimization",
            str(self.optimization_combo.currentData()),
            "--decimation",
            str(self.decimation_spin.value()),
            "--voxel",
            f"{self.voxel_spin.value():.3f}",
            "--max-range",
            f"{self.range_spin.value():.3f}",
        ]
        if self.regenerate_check.isChecked():
            arguments.append("--regenerate")
        if self.horizontal_check.isChecked():
            arguments.append("--horizontal-align")
        return arguments

    def _horizontal_toggled(self, enabled: bool) -> None:
        if enabled:
            self.optimization_combo.setCurrentIndex(0)
        self.optimization_combo.setEnabled(not enabled)


class SlamExperimentWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.workspace = workspace_from_environment()
        self.maps_root = self.workspace / "maps"
        self.process_messages: "queue.Queue[dict]" = queue.Queue()
        self.ros_signals: "queue.Queue[RosSignal]" = queue.Queue()
        self.process_manager = SlamProcessManager(self.process_messages)
        self.ros_monitor = RosMonitor(self.ros_signals)
        self.detector = EventDetector()
        self.session: Optional[SessionPaths] = None
        self.event_handle = None
        self.event_counts: Counter[str] = Counter()
        self.started_monotonic: Optional[float] = None
        self.stop_requested_monotonic: Optional[float] = None
        self.odom_lost = False
        self.no_odom_warned = False

        self.setWindowTitle("Camera-Only SLAM Experiment Manager")
        self.resize(2740, 1700)
        self.setStyleSheet(STYLESHEET)
        self._build_ui()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(100)
        # Separate from the 100 ms event tick: the cards are a 500 ms readout
        # and redrawing six sparklines ten times a second is wasted paint.
        self.rate_timer = QTimer(self)
        self.rate_timer.timeout.connect(self._update_rates)
        self.rate_timer.start(RATE_REFRESH_MS)

    def _build_ui(self) -> None:
        root = QWidget(self)
        root.setObjectName("page")
        layout = QVBoxLayout(root)
        layout.setContentsMargins(36, 26, 36, 20)
        layout.setSpacing(24)

        layout.addLayout(self._build_brand_row())
        layout.addWidget(self._build_rate_box())

        session_box = QGroupBox("실험 세션")
        session_layout = QGridLayout(session_box)
        session_layout.setHorizontalSpacing(22)
        session_layout.setVerticalSpacing(18)
        self.name_edit = QLineEdit()
        self.name_edit.setPlaceholderText("예: yaw_test_01")
        self.name_edit.textChanged.connect(self._update_path_preview)
        self.path_label = QLabel(str(self.maps_root / "<맵이름>" / "rtabmap.db"))
        self.path_label.setObjectName("pathLabel")
        self.path_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.resume_check = QCheckBox("동일 이름의 기존 DB 이어서 사용")
        self.start_button = QPushButton("SLAM 시작")
        self.start_button.setObjectName("primary")
        self.start_button.clicked.connect(self._start_session)
        self.stop_button = QPushButton("정상 종료")
        self.stop_button.setObjectName("danger")
        self.stop_button.setEnabled(False)
        self.stop_button.clicked.connect(self._stop_session)
        self.load_button = QPushButton("기존 맵 폴더 불러오기")
        self.load_button.setToolTip(
            "maps 폴더 아래의 기존 실험 폴더를 선택해 rtabmap.db를 불러옵니다. "
            "원본 DB는 수정하지 않습니다."
        )
        self.load_button.clicked.connect(self._load_existing_map)
        self.folder_button = QPushButton("저장 폴더")
        self.folder_button.setEnabled(False)
        self.folder_button.clicked.connect(self._open_folder)
        self.viewer_button = QPushButton("전체 맵 RViz")
        self.viewer_button.setToolTip(
            "모든 map_id를 원시 odometry pose 기준으로 합쳐 RViz에 표시합니다."
        )
        self.viewer_button.setEnabled(False)
        self.viewer_button.clicked.connect(self._open_viewer)
        self.map_2p5d_button = QPushButton("2.5D 맵 RViz")
        self.map_2p5d_button.setToolTip(
            "Map ID별 자동 수평 정합 후 5 cm elevation map을 생성해 "
            "RViz에 바로 표시합니다."
        )
        self.map_2p5d_button.setEnabled(False)
        self.map_2p5d_button.clicked.connect(self._open_2p5d_viewer)
        self.nav2_plan_button = QPushButton("UGV Nav2 경로")
        self.nav2_plan_button.setToolTip(
            "수평 정합 기반 2D 점유 지도를 생성한 뒤 RViz에서 시작 위치와 "
            "ArUco 목표 위치를 찍어 Nav2 글로벌 경로를 계산합니다."
        )
        self.nav2_plan_button.setEnabled(False)
        self.nav2_plan_button.clicked.connect(self._open_nav2_planner)

        session_layout.addWidget(field_label("맵 이름"), 0, 0)
        session_layout.addWidget(self.name_edit, 0, 1, 1, 3)
        session_layout.addWidget(self.start_button, 0, 4)
        session_layout.addWidget(self.stop_button, 0, 5)
        session_layout.addWidget(self.load_button, 0, 6, 1, 2)
        session_layout.addWidget(field_label("DB 경로"), 1, 0)
        session_layout.addWidget(self.path_label, 1, 1, 1, 3)
        session_layout.addWidget(self.folder_button, 1, 4)
        session_layout.addWidget(self.viewer_button, 1, 5)
        session_layout.addWidget(self.map_2p5d_button, 1, 6)
        session_layout.addWidget(self.nav2_plan_button, 1, 7)
        session_layout.addWidget(self.resume_check, 2, 1, 1, 3)
        session_layout.setColumnStretch(3, 1)
        layout.addWidget(card_shadow(session_box))

        options_box = QGroupBox("실행 옵션")
        options_layout = QHBoxLayout(options_box)
        options_layout.setSpacing(26)
        self.decompress_check = QCheckBox("압축 해제")
        self.decompress_check.setChecked(True)
        self.registration_check = QCheckBox("Depth registration")
        self.registration_check.setChecked(True)
        self.rviz_check = QCheckBox("RViz")
        self.rviz_check.setChecked(True)
        self.monitor_check = QCheckBox("RGB-D stamp monitor")
        self.monitor_check.setChecked(True)
        self.sync_spin = QDoubleSpinBox()
        self.sync_spin.setRange(0.001, 0.5)
        self.sync_spin.setDecimals(3)
        self.sync_spin.setSingleStep(0.005)
        self.sync_spin.setValue(0.05)
        self.queue_spin = QSpinBox()
        self.queue_spin.setRange(2, 100)
        self.queue_spin.setValue(10)
        self.reset_spin = reset_countdown_spin()
        for widget in (
            self.decompress_check,
            self.registration_check,
            self.rviz_check,
            self.monitor_check,
        ):
            options_layout.addWidget(widget)
        options_layout.addStretch(1)
        options_layout.addWidget(field_label("Sync(s)"))
        options_layout.addWidget(self.sync_spin)
        options_layout.addWidget(field_label("Queue"))
        options_layout.addWidget(self.queue_spin)
        options_layout.addWidget(field_label("Reset countdown"))
        options_layout.addWidget(self.reset_spin)
        layout.addWidget(card_shadow(options_box))

        # Side by side: both are per-run experiment settings, both are short
        # rows with empty space to their right, and stacking them cost the
        # log panes a whole card of height.
        per_run = QHBoxLayout()
        per_run.setSpacing(16)
        per_run.addWidget(card_shadow(self._build_imu_box()))
        per_run.addWidget(card_shadow(self._build_marker_box()), 1)
        layout.addLayout(per_run)

        status_row = QHBoxLayout()
        status_row.setContentsMargins(8, 0, 8, 0)
        status_row.setSpacing(28)
        self.elapsed_label = QLabel("실행시간 00:00")
        self.elapsed_label.setObjectName("statChip")
        self.map_label = QLabel("현재 Map ID: -")
        self.map_label.setObjectName("statChip")
        self.summary_label = QLabel("Reset 0 · Loop 0 · 경고 0")
        self.summary_label.setObjectName("statChipMuted")
        self.clear_button = QPushButton("화면 지우기")
        self.clear_button.setToolTip(
            "화면만 비웁니다. 디스크의 로그와 이벤트 기록은 유지됩니다."
        )
        self.clear_button.clicked.connect(self._clear_display)
        status_row.addWidget(self.elapsed_label)
        status_row.addWidget(self.map_label)
        status_row.addStretch(1)
        status_row.addWidget(self.summary_label)
        status_row.addWidget(self.clear_button)
        layout.addLayout(status_row)

        splitter = QSplitter(Qt.Horizontal)
        self.log_view = QTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.document().setMaximumBlockCount(7000)
        fixed_font = QFont("Monospace")
        fixed_font.setStyleHint(QFont.TypeWriter)
        fixed_font.setPointSize(19)
        self.log_view.setFont(fixed_font)

        self.event_view = QTreeWidget()
        self.event_view.setHeaderLabels(["시각", "등급", "이벤트", "설명"])
        self.event_view.setColumnWidth(0, 165)
        self.event_view.setColumnWidth(1, 170)
        self.event_view.setColumnWidth(2, 600)
        self.event_view.setAlternatingRowColors(True)
        self.event_view.setRootIsDecorated(False)
        splitter.addWidget(self._labeled_panel("원본 ROS 로그", self.log_view))
        splitter.addWidget(
            self._labeled_panel("해석된 SLAM 이벤트", self.event_view)
        )
        splitter.setSizes([980, 1620])
        splitter.setChildrenCollapsible(False)
        layout.addWidget(splitter, 1)

        self.setCentralWidget(root)
        self.setStatusBar(QStatusBar())
        self.statusBar().showMessage(
            "맵 이름을 입력해 SLAM을 시작하거나 기존 맵 폴더를 불러오세요."
        )

    def _build_brand_row(self) -> QHBoxLayout:
        row = QHBoxLayout()
        row.setContentsMargins(8, 0, 8, 0)
        row.setSpacing(20)
        title = QLabel("CAMERA-ONLY SLAM")
        title.setStyleSheet(
            "font-size: 46px; font-weight: 800; color: #3182F6;"
        )
        subtitle = QLabel("EXPERIMENT MANAGER")
        subtitle.setStyleSheet(
            f"font-size: 24px; font-weight: 800; letter-spacing: 3px;"
            f" color: {TEXT_SUBTLE};"
        )
        # The pill carries the run state. It used to be a coloured dot and a
        # word in the status strip, below three cards and a form, where it was
        # the last thing read; at the top it is the first.
        self.run_status = QLabel("● IDLE")
        self.run_status.setObjectName("pill")
        self.run_status.setProperty("tone", "idle")
        row.addWidget(title)
        row.addWidget(subtitle, 0, Qt.AlignBottom)
        row.addStretch(1)
        row.addWidget(self.run_status)
        return row

    def _build_rate_box(self) -> QGroupBox:
        """A card per pipeline stage, in the order data flows through it.

        Reading left to right, the first card at zero is the stage to fix:
        everything upstream of it is arriving and everything downstream is
        starved. That ordering is the whole point of showing six rates
        instead of one health light.
        """
        box = QGroupBox("파이프라인 수신 상태")
        row = QHBoxLayout(box)
        row.setSpacing(16)
        self.rate_cards = {}
        for stage in STAGES:
            card = RateCard(stage)
            self.rate_cards[stage.key] = card
            row.addWidget(card, 1)
        return card_shadow(box)

    @staticmethod
    def _labeled_panel(title: str, child: QWidget) -> QWidget:
        panel = QWidget()
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(12)
        label = QLabel(title)
        label.setObjectName("panelTitle")
        layout.addWidget(label)
        layout.addWidget(child)
        return panel

    def _update_rates(self) -> None:
        for key, (hz, seen) in self.ros_monitor.rate_snapshot().items():
            card = self.rate_cards.get(key)
            if card is None:
                continue
            value, state, tone = reading(hz, seen)
            card.set_reading(value, state, tone, sample=hz)

    def _update_path_preview(self, text: str) -> None:
        name = text.strip() or "<맵이름>"
        self.path_label.setText(str(self.maps_root / name / "rtabmap.db"))
        if (
            not self.process_manager.running
            and self.session is not None
            and text.strip() != self.session.name
        ):
            self.session = None
            self._set_running_ui(False)

    def _load_existing_map(self) -> None:
        selected = QFileDialog.getExistingDirectory(
            self,
            "기존 RTAB-Map 맵 폴더 선택",
            str(self.maps_root),
            QFileDialog.ShowDirsOnly,
        )
        if not selected:
            return
        try:
            session = load_existing_session_paths(
                self.maps_root, Path(selected)
            )
            summary = analyze_database(session.database)
        except Exception as error:
            QMessageBox.warning(self, "기존 맵 불러오기 실패", str(error))
            return

        self.session = session
        self.name_edit.setText(session.name)
        self.path_label.setText(str(session.database))
        self._set_running_ui(False)
        self._show_db_summary(summary, prefix="기존 DB 불러옴")

    def _clear_display(self) -> None:
        self.log_view.clear()
        self.event_view.clear()
        self.statusBar().showMessage(
            "로그와 이벤트 화면을 비웠습니다. 저장된 기록은 유지됩니다."
        )

    def _start_session(self) -> None:
        try:
            name = validate_map_name(self.name_edit.text())
            candidate_db = self.maps_root / name / "rtabmap.db"
            if candidate_db.exists() and not self.resume_check.isChecked():
                QMessageBox.warning(
                    self,
                    "기존 DB 보호",
                    "같은 이름의 DB가 이미 있습니다. 다른 이름을 사용하거나 "
                    "'기존 DB 이어서 사용'을 선택하세요.",
                )
                return
            self.session = create_session_paths(self.maps_root, name)
            self.event_handle = self.session.events.open(
                "a", encoding="utf-8", buffering=1
            )
            options = self._launch_arguments(self.session.database)
            metadata = {
                "name": name,
                "started_at": datetime.now().isoformat(),
                "database": str(self.session.database),
                "resume_existing": self.resume_check.isChecked(),
                "launch_arguments": options,
            }
            write_json(self.session.metadata, metadata)

            self.detector = EventDetector()
            self.ros_monitor.reset_session()
            # The whole pipeline restarts with the launch, decompressor
            # included, so the previous run's traces describe nothing.
            for card in self.rate_cards.values():
                card.reset()
            self.event_counts.clear()
            self.event_view.clear()
            self.log_view.clear()
            self.odom_lost = False
            self.no_odom_warned = False
            self.stop_requested_monotonic = None
            self.process_manager.start(
                options, self.session.log, self.workspace
            )
            self.started_monotonic = time.monotonic()
            self._set_running_ui(True)
            self._emit_event(
                SlamEvent(
                    kind="session_started",
                    severity="info",
                    title="SLAM 실험 시작",
                    detail=f"{name} → {self.session.database}",
                    source="gui",
                    confidence="confirmed",
                )
            )
        except Exception as error:
            if self.event_handle:
                self.event_handle.close()
                self.event_handle = None
            QMessageBox.critical(self, "시작 실패", str(error))

    def _build_imu_box(self) -> QGroupBox:
        """The IMU is an experiment axis, so it gets its own switch.

        Two independent mechanisms hang off these two widgets, and the whole
        point of putting them on screen is being able to run them apart:

          * the checkbox makes visual odometry wait for the IMU and start
            its odom frame levelled, instead of inheriting whatever attitude
            the vehicle held at the first frame,
          * sigma adds a gravity constraint to every node of the pose graph,
            so a rotation error is pulled back continuously rather than only
            at startup. Zero turns that half off and leaves the first.

        Gravity fixes roll and pitch. Yaw has no gravity reference, so a
        heading error survives both of these untouched.
        """
        box = QGroupBox("IMU / 중력")
        row = QHBoxLayout(box)
        row.setSpacing(18)

        self.imu_check = QCheckBox("IMU 사용")
        self.imu_check.setChecked(True)
        self.imu_check.setToolTip(
            "FC IMU(/uav/imu)를 중력 기준으로 사용합니다. 자세·각속도만 쓰고 "
            "가속도는 융합하지 않으므로 위치 추정에는 관여하지 않습니다.\n\n"
            "끄면 종전 camera-only 동작과 완전히 동일합니다."
        )
        self.imu_check.toggled.connect(self._imu_toggled)

        self.gravity_sigma_spin = QDoubleSpinBox()
        self.gravity_sigma_spin.setRange(0.0, 1.0)
        self.gravity_sigma_spin.setDecimals(2)
        self.gravity_sigma_spin.setSingleStep(0.05)
        self.gravity_sigma_spin.setValue(0.30)
        self.gravity_sigma_spin.setToolTip(
            "그래프 최적화가 수평을 얼마나 강하게 유지할지. 작을수록 강합니다.\n"
            "RTAB-Map 권장 범위 0.1~0.3, 기본 0.3.\n"
            "0이면 그래프 중력 구속만 끄고 VO 수평 초기화는 남습니다."
        )
        self.gravity_sigma_spin.valueChanged.connect(self._update_imu_summary)

        self.imu_summary = QLabel("")
        self.imu_summary.setObjectName("fieldLabel")

        row.addWidget(self.imu_check)
        row.addWidget(field_label("중력 구속 σ"))
        row.addWidget(self.gravity_sigma_spin)
        row.addWidget(self.imu_summary)
        row.addStretch(1)
        self._imu_toggled(True)
        return box

    def _imu_toggled(self, enabled: bool) -> None:
        self.gravity_sigma_spin.setEnabled(enabled)
        self._update_imu_summary()

    def _update_imu_summary(self) -> None:
        """Spell out which of the two mechanisms this combination runs.

        Three switch positions produce three genuinely different runs, and
        which one you are about to record is not obvious from a checkbox and
        a number.
        """
        if not self.imu_check.isChecked():
            text = "→ 카메라 전용 (종전 동작)"
        elif self.gravity_sigma_spin.value() <= 0.0:
            text = "→ VO 수평 초기화만, 그래프 구속 없음"
        else:
            text = "→ VO 수평 초기화 + 그래프 중력 구속"
        self.imu_summary.setText(text)

    def _imu_arguments(self):
        """Launch arguments for this run's gravity configuration."""
        if not self.imu_check.isChecked():
            return ["imu:=false"]
        return [
            "imu:=true",
            f"gravity_sigma:={self.gravity_sigma_spin.value():.2f}",
        ]

    def _build_marker_box(self) -> QGroupBox:
        """Marker identity has to be set per mission, so it belongs on screen.

        Three facts about the printed marker decide whether a sighting is
        usable, and all three are properties of the paper rather than of the
        code: which dictionary it was generated from, its id, and the length
        of its outer black border. A wrong dictionary detects nothing at all,
        a wrong id stores the sighting under role "unknown" which no later
        step can recover, and a wrong length scales every PnP range by
        exactly that ratio.

        The mission currently carries one marker, on the UGV. The survivor
        marker was removed from the hardware, so detecting a second role here
        would only invite a misread to be filed as a survivor.
        """
        box = QGroupBox("ArUco 마커")
        row = QHBoxLayout(box)
        row.setSpacing(18)

        self.aruco_check = QCheckBox("검출 실행")
        self.aruco_check.setChecked(True)
        self.aruco_check.setToolTip(
            "SLAM과 함께 ArUco 검출 노드를 실행합니다. 이 노드는 TF를 발행하지 "
            "않으므로 odometry나 매핑에 영향을 주지 않습니다."
        )
        self.aruco_check.toggled.connect(self._aruco_toggled)

        self.marker_dict_combo = QComboBox()
        for name in ("DICT_4X4_50", "DICT_4X4_100", "DICT_5X5_50",
                     "DICT_6X6_50", "DICT_6X6_250", "DICT_7X7_50"):
            self.marker_dict_combo.addItem(name)
        self.marker_dict_combo.setCurrentText("DICT_4X4_50")
        self.marker_dict_combo.setToolTip(
            "인쇄된 마커를 생성한 사전. 다르면 한 장도 검출되지 않습니다 -- "
            "오검출이 아니라 완전한 무반응으로 나타납니다."
        )

        self.ugv_id_spin = QSpinBox()
        self.ugv_id_spin.setRange(0, 999)
        self.ugv_id_spin.setValue(1)
        self.ugv_id_spin.setToolTip("UGV에 부착한 마커의 인쇄된 ID.")

        self.marker_length_spin = QDoubleSpinBox()
        self.marker_length_spin.setRange(0.01, 2.0)
        self.marker_length_spin.setDecimals(3)
        self.marker_length_spin.setSingleStep(0.005)
        self.marker_length_spin.setSuffix(" m")
        self.marker_length_spin.setValue(0.22)
        self.marker_length_spin.setToolTip(
            "인쇄된 마커의 바깥 검은 테두리 한 변 길이. 실측값과 다르면 PnP "
            "거리가 정확히 그 비율만큼 틀어집니다."
        )

        self.marker_hold_spin = QDoubleSpinBox()
        self.marker_hold_spin.setRange(0.0, 30.0)
        self.marker_hold_spin.setDecimals(1)
        self.marker_hold_spin.setSingleStep(0.5)
        self.marker_hold_spin.setSuffix(" s")
        self.marker_hold_spin.setValue(0.0)
        self.marker_hold_spin.setToolTip(
            "이 시간만큼 연속으로 검출되어야 최종 검출로 인정합니다.\n"
            "0이면 인식되는 즉시 기록합니다 (오독도 함께 기록되므로 "
            "'지정 ID만'을 켜두는 것을 권장합니다)."
        )

        self.marker_restrict_check = QCheckBox("지정 ID만")
        self.marker_restrict_check.setChecked(False)
        self.marker_restrict_check.setToolTip(
            "체크하면 위 ID 외의 마커는 무시합니다. 해제하면 모든 ID를 "
            "검출하되 역할은 'unknown'으로 기록됩니다."
        )

        self.marker_warning = QLabel("")
        self.marker_warning.setObjectName("warning")

        row.addWidget(self.aruco_check)
        row.addWidget(field_label("사전"))
        row.addWidget(self.marker_dict_combo)
        row.addWidget(field_label("UGV ID"))
        row.addWidget(self.ugv_id_spin)
        row.addWidget(self.marker_restrict_check)
        row.addWidget(field_label("마커 한 변"))
        row.addWidget(self.marker_length_spin)
        row.addWidget(field_label("확정 시간"))
        row.addWidget(self.marker_hold_spin)
        row.addWidget(self.marker_warning)
        row.addStretch(1)
        self._update_marker_warning()
        return box

    def _aruco_toggled(self, enabled: bool) -> None:
        for widget in (
            self.marker_dict_combo,
            self.ugv_id_spin,
            self.marker_restrict_check,
            self.marker_length_spin,
            self.marker_hold_spin,
        ):
            widget.setEnabled(enabled)
        self._update_marker_warning()

    def _update_marker_warning(self) -> None:
        """Kept as the single owner of the start button's enabled state.

        It carried an id-clash warning while the mission ran two markers.
        With one marker there is nothing left to clash, but the start button
        is still gated here so that adding a check later has one place to go.
        """
        self.marker_warning.setText("")
        self.start_button.setEnabled(not self.process_manager.running)

    def _marker_arguments(self):
        """Launch arguments describing this mission's one marker.

        The dictionary goes out from here too. It used to be left to the
        launch default, which meant the GUI silently ran whatever the launch
        file happened to say -- the same trap the marker length fell into.
        """
        if not self.aruco_check.isChecked():
            return ["aruco:=false"]
        ugv = self.ugv_id_spin.value()
        allowed = str(ugv) if self.marker_restrict_check.isChecked() else "-1"
        return [
            "aruco:=true",
            f"marker_dictionary:={self.marker_dict_combo.currentText()}",
            f"marker_roles:={ugv}:ugv",
            f"allowed_ids:={allowed}",
            f"marker_length:={self.marker_length_spin.value():.3f}",
            f"marker_hold_seconds:={self.marker_hold_spin.value():.1f}",
        ]

    def _launch_arguments(self, database: Path):
        def boolean(value: bool) -> str:
            return "true" if value else "false"

        return [
            f"database_path:={database}",
            "delete_db_on_start:=false",
            f"decompress:={boolean(self.decompress_check.isChecked())}",
            f"register_depth:={boolean(self.registration_check.isChecked())}",
            f"rviz:={boolean(self.rviz_check.isChecked())}",
            f"stamp_monitor:={boolean(self.monitor_check.isChecked())}",
            f"approx_sync_max_interval:={self.sync_spin.value():.3f}",
            f"sync_queue_size:={self.queue_spin.value()}",
            f"odom_reset_countdown:={self.reset_spin.value()}",
        ] + self._imu_arguments() + self._marker_arguments()

    def _stop_session(self) -> None:
        if not self.process_manager.running:
            return
        if self.stop_requested_monotonic is None:
            self.stop_requested_monotonic = time.monotonic()
            self.process_manager.request_stop()
            self.stop_button.setText("종료 대기 중...")
            self.stop_button.setEnabled(False)
            self.statusBar().showMessage("SIGINT 전송됨: RTAB-Map DB 저장을 기다립니다.")
            self._emit_event(
                SlamEvent(
                    kind="stop_requested",
                    severity="info",
                    title="정상 종료 요청",
                    detail=(
                        "Ctrl+C와 동일한 SIGINT를 전체 launch process "
                        "group에 전송했습니다."
                    ),
                    source="gui",
                    confidence="confirmed",
                )
            )
        else:
            answer = QMessageBox.warning(
                self,
                "강제 종료",
                "강제 종료하면 DB가 손상될 수 있습니다. 계속할까요?",
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.No,
            )
            if answer == QMessageBox.Yes:
                self.process_manager.force_stop()

    def _tick(self) -> None:
        self._drain_process_messages()
        self._drain_ros_signals()
        self._update_elapsed()
        self._check_odom_health()
        if (
            self.stop_requested_monotonic is not None
            and self.process_manager.running
            and time.monotonic() - self.stop_requested_monotonic > 15.0
            and not self.stop_button.isEnabled()
        ):
            self.stop_button.setText("강제 종료")
            self.stop_button.setEnabled(True)
            self.statusBar().showMessage(
                "정상 종료가 15초 이상 걸립니다. 필요할 때만 강제 종료하세요."
            )

    def _drain_process_messages(self) -> None:
        while True:
            try:
                message = self.process_messages.get_nowait()
            except queue.Empty:
                return
            if message["type"] == "line":
                line = str(message["text"])
                clean = self.detector.clean_line(line)
                self.log_view.append(clean)
                for event in self.detector.parse(line):
                    self._emit_event(event)
                self.map_label.setText(
                    f"현재 Map ID: {self.detector.current_map_id}"
                )
            elif message["type"] == "exit":
                self._on_process_exit(int(message["return_code"]))

    def _drain_ros_signals(self) -> None:
        while True:
            try:
                signal_message = self.ros_signals.get_nowait()
            except queue.Empty:
                return
            if signal_message.kind == "ref":
                event = self.detector.update_map_from_info(
                    signal_message.map_id, signal_message.ref_id
                )
                self.map_label.setText(
                    f"현재 Map ID: {self.detector.current_map_id}"
                )
                if event:
                    self._emit_event(event)
            elif signal_message.kind in {"loop", "proximity"}:
                self._emit_event(
                    self.detector.loop_event(
                        signal_message.ref_id,
                        signal_message.related_id,
                        proximity=signal_message.kind == "proximity",
                    )
                )
            elif signal_message.kind == "loop_rejected":
                self._emit_event(
                    self.detector.rejected_loop_event(
                        signal_message.ref_id,
                        signal_message.related_id,
                        signal_message.detail,
                    )
                )

    def _check_odom_health(self) -> None:
        if (
            not self.process_manager.running
            or self.started_monotonic is None
            or self.stop_requested_monotonic is not None
        ):
            return
        seen, last_odom = self.ros_monitor.odom_snapshot()
        now = time.monotonic()
        if not seen:
            if now - self.started_monotonic > 15.0 and not self.no_odom_warned:
                self.no_odom_warned = True
                self._emit_event(
                    SlamEvent(
                        kind="odom_not_started",
                        severity="warning",
                        title="Visual odometry 대기 중",
                        detail="시작 후 15초 동안 /vo/odom이 수신되지 않았습니다.",
                        source="/vo/odom",
                        confidence="high",
                    )
                )
            return
        assert last_odom is not None
        silent = now - last_odom
        if silent > 1.5 and not self.odom_lost:
            self.odom_lost = True
            self._emit_event(
                SlamEvent(
                    kind="odom_lost",
                    severity="critical",
                    title="Odometry Lost",
                    detail=f"/vo/odom이 {silent:.1f}초 동안 수신되지 않았습니다.",
                    source="/vo/odom",
                    confidence="high",
                )
            )
        elif silent < 0.5 and self.odom_lost:
            self.odom_lost = False
            self._emit_event(
                SlamEvent(
                    kind="odom_recovered",
                    severity="success",
                    title="Odometry 복구",
                    detail="/vo/odom 발행이 다시 시작됐습니다.",
                    source="/vo/odom",
                    confidence="confirmed",
                )
            )

    def _emit_event(self, event: SlamEvent) -> None:
        self.event_counts[event.kind] += 1
        # Seconds resolution on screen. The millisecond precision is kept
        # in the events JSONL, where it is actually used for correlation.
        clock = event.timestamp.split("T")[-1][:8]
        item = QTreeWidgetItem(
            [clock, event.severity.upper(), event.title, event.detail]
        )
        color = SEVERITY_COLOURS.get(event.severity, QColor(TEXT_SUBTLE))
        for column in range(4):
            item.setForeground(column, color)
        item.setToolTip(3, event.raw or event.detail)
        self.event_view.addTopLevelItem(item)
        self.event_view.scrollToBottom()
        if self.event_handle:
            self.event_handle.write(
                json.dumps(event.to_dict(), ensure_ascii=False) + "\n"
            )
        self._update_summary_label()

    def _on_process_exit(self, return_code: int) -> None:
        was_stopping = self.stop_requested_monotonic is not None
        severity = (
            "success" if return_code == 0 or was_stopping else "critical"
        )
        self._emit_event(
            SlamEvent(
                kind="process_exit",
                severity=severity,
                title="SLAM 종료",
                detail=f"launch process 종료 코드: {return_code}",
                source="process",
                confidence="confirmed",
            )
        )
        self._set_running_ui(False)
        self.stop_requested_monotonic = None
        if self.event_handle:
            self.event_handle.close()
            self.event_handle = None
        if self.session and self.session.database.exists():
            try:
                summary = analyze_database(self.session.database)
                summary["event_counts"] = dict(self.event_counts)
                write_json(self.session.summary, summary)
                self._show_db_summary(summary)
                self.viewer_button.setEnabled(True)
                self.map_2p5d_button.setEnabled(True)
                self.nav2_plan_button.setEnabled(True)
            except Exception as error:
                self.statusBar().showMessage(f"DB 분석 실패: {error}")

    def _show_db_summary(self, summary, prefix: str = "DB 저장 완료") -> None:
        connected = [
            f"{item['left_map']}↔{item['right_map']}"
            for item in summary["cross_map_links"]
        ]
        self.map_label.setText(
            f"Map {summary['map_count']}개 / 노드 {summary['node_count']}개"
        )
        self.statusBar().showMessage(
            f"{prefix}: reset {summary['reset_count']}회, "
            f"map 연결 {', '.join(connected) if connected else '없음'}"
        )

    def _update_elapsed(self) -> None:
        if self.started_monotonic is None:
            return
        elapsed = int(time.monotonic() - self.started_monotonic)
        self.elapsed_label.setText(
            f"실행시간 {elapsed // 60:02d}:{elapsed % 60:02d}"
        )

    def _update_summary_label(self) -> None:
        resets = self.event_counts["odom_reset"]
        loops = self.event_counts["loop_accepted"]
        warnings = sum(
            count
            for kind, count in self.event_counts.items()
            if kind
            in {
                "registration_failed",
                "loop_rejected",
                "sync_degraded",
                "stamp_order",
                "tf_extrapolation",
                "odom_lost",
            }
        )
        self.summary_label.setText(
            f"Reset {resets} · Loop {loops} · 경고 {warnings}"
        )

    def _set_running_ui(self, running: bool) -> None:
        # Marker settings only take effect at launch, so freeze them while a
        # run owns them; the warning check owns the start button.
        self.imu_check.setEnabled(not running)
        self._imu_toggled(self.imu_check.isChecked() and not running)
        self.aruco_check.setEnabled(not running)
        self._aruco_toggled(self.aruco_check.isChecked() and not running)
        self._update_marker_warning()
        self.name_edit.setEnabled(not running)
        self.resume_check.setEnabled(not running)
        self.load_button.setEnabled(not running)
        self.stop_button.setEnabled(running)
        self.stop_button.setText("정상 종료")
        self.folder_button.setEnabled(self.session is not None)
        self.viewer_button.setEnabled(
            not running
            and self.session is not None
            and self.session.database.exists()
        )
        self.map_2p5d_button.setEnabled(
            not running
            and self.session is not None
            and self.session.database.exists()
        )
        self.nav2_plan_button.setEnabled(
            not running
            and self.session is not None
            and self.session.database.exists()
        )
        if running:
            self.run_status.setText("● RUNNING")
            self.run_status.setProperty("tone", "live")
        else:
            self.run_status.setText("● IDLE")
            self.run_status.setProperty("tone", "idle")
        repolish(self.run_status)

    def _open_folder(self) -> None:
        if self.session:
            QDesktopServices.openUrl(
                QUrl.fromLocalFile(str(self.session.directory))
            )

    def _open_viewer(self) -> None:
        if self.session and self.session.database.exists():
            dialog = MapCloudViewerDialog(self.session.database, self)
            if dialog.exec_() != QDialog.Accepted:
                return
            result = QProcess.startDetached("ros2", dialog.command_arguments())
            started = result[0] if isinstance(result, tuple) else result
            if started:
                mode = (
                    "map_id별 자동 수평 정합"
                    if dialog.horizontal_check.isChecked()
                    else "전체 map_id cloud 생성"
                )
                self.statusBar().showMessage(f"{mode} 중입니다. 완료되면 RViz가 열립니다.")
            else:
                QMessageBox.critical(
                    self,
                    "RViz 실행 실패",
                    "slam_map_viewer 프로세스를 시작하지 못했습니다. "
                    "워크스페이스를 다시 빌드하고 source했는지 확인하세요.",
                )

    def _open_2p5d_viewer(self) -> None:
        if not self.session or not self.session.database.exists():
            return
        arguments = [
            "run",
            "slam_experiment_gui",
            "slam_map_viewer",
            str(self.session.database),
            "--map-2p5d",
        ]
        result = QProcess.startDetached("ros2", arguments)
        started = result[0] if isinstance(result, tuple) else result
        if started:
            self.statusBar().showMessage(
                "자동 수평 정합과 5 cm 2.5D 맵 생성 중입니다. "
                "완료되면 RViz가 열립니다."
            )
        else:
            QMessageBox.critical(
                self,
                "2.5D RViz 실행 실패",
                "2.5D 맵 생성 프로세스를 시작하지 못했습니다. "
                "워크스페이스를 다시 빌드하고 source했는지 확인하세요.",
            )

    def _open_nav2_planner(self) -> None:
        if not self.session or not self.session.database.exists():
            return
        arguments = [
            "run",
            "slam_experiment_gui",
            "slam_map_viewer",
            str(self.session.database),
            "--nav2-plan",
        ]
        result = QProcess.startDetached("ros2", arguments)
        started = result[0] if isinstance(result, tuple) else result
        if started:
            QMessageBox.information(
                self,
                "Nav2 글로벌 경로",
                "맵 생성 후 RViz가 열립니다.\n\n"
                "1. 상단의 '2D Pose Estimate'로 UGV 초기 위치와 방향 지정\n"
                "2. '2D Goal Pose'로 ArUco 목표 위치와 접근 방향 지정\n"
                "3. 청록색 /planned_path가 자동 생성됩니다.\n\n"
                "흰색 연결 영역 안을 선택하세요. 검정은 장애물, 회색은 미지 영역입니다.",
            )
            self.statusBar().showMessage(
                "Nav2용 2D 점유 지도 생성 중입니다. 완료되면 RViz가 열립니다."
            )
        else:
            QMessageBox.critical(
                self,
                "Nav2 실행 실패",
                "Nav2 경로 계획 프로세스를 시작하지 못했습니다. "
                "워크스페이스를 다시 빌드하고 source했는지 확인하세요.",
            )

    def closeEvent(self, event) -> None:
        if self.process_manager.running:
            answer = QMessageBox.question(
                self,
                "SLAM 실행 중",
                "SLAM을 정상 종료하고 GUI를 닫을까요?",
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.No,
            )
            if answer != QMessageBox.Yes:
                event.ignore()
                return
            self.process_manager.request_stop()
            QMessageBox.information(
                self,
                "종료 요청됨",
                "DB 저장을 위해 SLAM이 종료된 뒤 창을 다시 닫아주세요.",
            )
            event.ignore()
            return
        self.rate_timer.stop()
        self.ros_monitor.shutdown()
        event.accept()


def main() -> None:
    application = QApplication(sys.argv)
    window = SlamExperimentWindow()
    window.show()
    sys.exit(application.exec_())


if __name__ == "__main__":
    main()
