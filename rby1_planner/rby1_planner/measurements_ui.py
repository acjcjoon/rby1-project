"""Measurements tab: tag-to-tag relative pose, base odometry delta, tag yaw.

The tag-to-tag and odometry measurements never command the robot: the tag
measurement only keeps the chosen camera's AprilTag detection running while it
samples; the odometry measurement only reads ``/rby1/odom``.

The tag-yaw row does move the robot, always through the planner TaskRunner
(so Stop, stream handling and the one-Task-at-a-time rule are the usual ones):
``Measurement Ready Pose`` runs the ``measurement_ready_pose`` Task from
task.py, and ``Align`` runs a one-step in-place base rotation.

Results are appended to CSV files under ``~/rby1_measurements/``.
"""
from __future__ import annotations

import csv
from datetime import datetime
import math
from pathlib import Path
import time
from typing import Callable, List, Optional, Tuple

from .camera import ObservationUnavailable
from .measurements import (
    OdometryDelta,
    TagRelativeResult,
    TagYawResult,
    average_relative_pose,
    average_tag_yaw,
    fold_angle_deg,
    format_odometry_delta,
    format_tag_result,
    format_tag_yaw,
    parse_tag_name,
    yaw_correction_deg,
)
from .observation import ObjectObservation
from .qt_compat import (
    QApplication,
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QTimer,
    QVBoxLayout,
    QWidget,
)
from .scenario_ui import ScenarioPanel
from .task_commands import Task
from .task_lifecycle import TaskRunStatus
from .task_registry import load_tasks_from_source


CAMERA_CHOICES = (
    ('D405 (right hand)', 'd405_right'),
    ('D405 (left hand)', 'd405_left'),
    ('D435 (head)', 'd435'),
)
VISION_OWNER = 'measurements'
RESULT_DIR = Path.home() / 'rby1_measurements'
TAG_CSV = 'tag_relative.csv'
ODOM_CSV = 'base_odometry.csv'

TAG_SAMPLE_COUNT = 20
TAG_OUTLIER_COUNT = 2
TAG_MIN_SAMPLES = 5
TAG_SAMPLING_TIMEOUT_SEC = 6.0
# Both tags must come from (nearly) the same camera frame to be paired.
TAG_PAIR_MAX_SKEW_NS = 60_000_000
VISION_START_TIMEOUT_SEC = 15.0
ODOM_STALE_SEC = 1.0

# --- Tag yaw detect / align ------------------------------------------------
# Task in task.py run by the 'Measurement Ready Pose' button.
READY_TASK_NAME = 'measurement_ready_pose(LH1_1)'
YAW_DEFAULT_CAMERA = 'd405_left'
YAW_DEFAULT_TAG = 'tag11'
YAW_VISION_OWNER = 'measurements_yaw'
YAW_CSV = 'tag_yaw.csv'
YAW_SAMPLE_COUNT = 20
YAW_OUTLIER_COUNT = 2
YAW_MIN_SAMPLES = 5
YAW_SAMPLING_TIMEOUT_SEC = 6.0
YAW_ALIGN_TASK_NAME = 'measurement_yaw_align'
# Refuse larger corrections: the robot should already be roughly aligned.
YAW_ALIGN_MAX_DEG = 15.0
YAW_ALIGN_TIMEOUT_SEC = 20.0
# rby1_navigation yaw_tolerance (navigation.yaml): smaller errors do not move.
NAV_YAW_TOLERANCE_DEG = 1.0
# Wait after the rotation before re-measuring.
YAW_SETTLE_SEC = 0.5
OWN_TASK_RESULT_GRACE_SEC = 1.0


def _append_csv(name: str, header: List[str], row: List[object]) -> Path:
    RESULT_DIR.mkdir(parents=True, exist_ok=True)
    path = RESULT_DIR / name
    new_file = not path.exists()
    with path.open('a', newline='') as stream:
        writer = csv.writer(stream)
        if new_file:
            writer.writerow(header)
        writer.writerow(row)
    return path


class MeasurementsPanel(QWidget):
    TICK_MS = 50

    def __init__(
        self,
        backend,
        *,
        on_log: Callable[[str, str], None],
        parent=None,
    ) -> None:
        super().__init__(parent)
        self.backend = backend
        self.on_log = on_log
        self.cameras = getattr(backend, 'cameras', {}) or {}
        self.vision = getattr(backend, 'vision', None)
        self.odometry = getattr(backend, 'base_odometry', None)

        # Tag measurement state machine: idle -> starting -> sampling.
        self._tag_state = 'idle'
        self._tag_request: Optional[Tuple[str, str, str]] = None
        self._tag_deadline = 0.0
        self._tag_marker = 0
        self._tag_pairs: List[Tuple[ObjectObservation, ObjectObservation]] = []
        self._tag_seen: set = set()

        # Tag yaw sampling: idle -> starting -> sampling. _yaw_job says what
        # the samples are for: 'detect', 'align_measure' or 'align_verify'.
        self.runner = getattr(backend, 'task_runner', None)
        self._yaw_state = 'idle'
        self._yaw_job = ''
        self._yaw_request: Optional[Tuple[str, str]] = None
        self._yaw_deadline = 0.0
        self._yaw_marker = 0
        self._yaw_samples: List[ObjectObservation] = []
        self._yaw_seen: set = set()
        self._last_yaw: Optional[TagYawResult] = None
        # Align: idle -> measuring -> rotating -> settling -> verifying.
        self._align_state = 'idle'
        self._align_target = 0.0
        self._align_before: Optional[TagYawResult] = None
        self._align_correction = 0.0
        self._align_settle_until = 0.0
        # Task this panel started ('' = none) and its result. The runner calls
        # on_finished from the ROS thread, so the result is only stored there
        # and handled in the Qt timer.
        self._own_task = ''
        self._own_task_result = None
        self._own_task_idle_since: Optional[float] = None
        self._hook_runner_finished()

        self._build_ui()
        self.timer = QTimer(self)
        self.timer.setInterval(self.TICK_MS)
        self.timer.timeout.connect(self._tick)
        self.timer.start()
        self._odom_refresh_counter = 0
        self._refresh_odometry()

    # ------------------------------------------------------------------
    # Layout
    # ------------------------------------------------------------------
    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(8)
        top = QHBoxLayout()
        top.setSpacing(8)
        root.addLayout(top, 3)

        # --- 1. Tag-to-tag relative pose ----------------------------------
        tag_group = QGroupBox('Tag-to-Tag Relative Pose')
        tag_layout = QVBoxLayout(tag_group)
        grid = QGridLayout()
        self.camera_combo = QComboBox()
        for label, source in CAMERA_CHOICES:
            if not self.cameras or source in self.cameras:
                self.camera_combo.addItem(label, source)
        ScenarioPanel._style_combo_popup(self.camera_combo)
        self.tag1_edit = QLineEdit()
        self.tag1_edit.setPlaceholderText('tag5')
        self.tag2_edit = QLineEdit()
        self.tag2_edit.setPlaceholderText('tag6')
        grid.addWidget(QLabel('Camera'), 0, 0)
        grid.addWidget(self.camera_combo, 0, 1)
        grid.addWidget(QLabel('Tag 1 (reference)'), 1, 0)
        grid.addWidget(self.tag1_edit, 1, 1)
        grid.addWidget(QLabel('Tag 2'), 2, 0)
        grid.addWidget(self.tag2_edit, 2, 1)
        tag_layout.addLayout(grid)

        buttons = QHBoxLayout()
        self.tag_measure_button = QPushButton('Measure')
        self.tag_measure_button.clicked.connect(self._start_tag_measurement)
        self.tag_cancel_button = QPushButton('Cancel')
        self.tag_cancel_button.clicked.connect(
            lambda: self._finish_tag('Tag measurement cancelled', 'warning')
        )
        self.tag_cancel_button.setEnabled(False)
        self.tag_copy_button = QPushButton('Copy')
        self.tag_copy_button.clicked.connect(
            lambda: self._copy(self.tag_result_view)
        )
        buttons.addWidget(self.tag_measure_button, 2)
        buttons.addWidget(self.tag_cancel_button, 1)
        buttons.addWidget(self.tag_copy_button, 1)
        tag_layout.addLayout(buttons)

        self.tag_status_label = QLabel(
            'Both tags must be visible to the selected camera. '
            'Keep the robot still while sampling.'
        )
        self.tag_status_label.setObjectName('secondaryNote')
        self.tag_status_label.setWordWrap(True)
        tag_layout.addWidget(self.tag_status_label)
        self.tag_result_view = QPlainTextEdit()
        self.tag_result_view.setReadOnly(True)
        tag_layout.addWidget(self.tag_result_view, 1)
        top.addWidget(tag_group, 1)

        # --- 2. Base odometry delta ---------------------------------------
        odom_group = QGroupBox('Base Odometry Delta')
        odom_layout = QVBoxLayout(odom_group)
        note_row = QHBoxLayout()
        self.odom_note_edit = QLineEdit()
        self.odom_note_edit.setPlaceholderText(
            'note (optional), e.g. station A align'
        )
        note_row.addWidget(QLabel('Note'))
        note_row.addWidget(self.odom_note_edit, 1)
        odom_layout.addLayout(note_row)
        odom_buttons = QHBoxLayout()
        self.odom_start_button = QPushButton('Start Measurement')
        self.odom_start_button.clicked.connect(self._start_odometry)
        self.odom_finish_button = QPushButton('Finish Measurement')
        self.odom_finish_button.clicked.connect(self._finish_odometry)
        self.odom_cancel_button = QPushButton('Cancel')
        self.odom_cancel_button.clicked.connect(self._cancel_odometry)
        self.odom_copy_button = QPushButton('Copy')
        self.odom_copy_button.clicked.connect(
            lambda: self._copy(self.odom_result_view)
        )
        odom_buttons.addWidget(self.odom_start_button, 2)
        odom_buttons.addWidget(self.odom_finish_button, 2)
        odom_buttons.addWidget(self.odom_cancel_button, 1)
        odom_buttons.addWidget(self.odom_copy_button, 1)
        odom_layout.addLayout(odom_buttons)
        self.odom_status_label = QLabel('')
        self.odom_status_label.setObjectName('secondaryNote')
        self.odom_status_label.setWordWrap(True)
        odom_layout.addWidget(self.odom_status_label)
        self.odom_live_label = QLabel('')
        self.odom_live_label.setWordWrap(True)
        odom_layout.addWidget(self.odom_live_label)
        self.odom_result_view = QPlainTextEdit()
        self.odom_result_view.setReadOnly(True)
        odom_layout.addWidget(self.odom_result_view, 1)
        top.addWidget(odom_group, 1)

        # --- 3. Tag yaw detect / align ---------------------------------------
        yaw_row = QHBoxLayout()
        yaw_row.setSpacing(8)
        root.addLayout(yaw_row, 3)
        self._build_yaw_detect(yaw_row)
        self._build_yaw_align(yaw_row)

        # --- History ------------------------------------------------------
        history_group = QGroupBox(f'History (saved to {RESULT_DIR}/)')
        history_layout = QVBoxLayout(history_group)
        self.history_view = QPlainTextEdit()
        self.history_view.setReadOnly(True)
        self.history_view.setMaximumBlockCount(500)
        history_layout.addWidget(self.history_view)
        root.addWidget(history_group, 2)
        self._update_odom_buttons()
        self._update_yaw_buttons()

    def _build_yaw_detect(self, row: QHBoxLayout) -> None:
        group = QGroupBox('Tag Yaw Detect')
        layout = QVBoxLayout(group)
        grid = QGridLayout()
        self.yaw_camera_combo = QComboBox()
        for label, source in CAMERA_CHOICES:
            if not self.cameras or source in self.cameras:
                self.yaw_camera_combo.addItem(label, source)
        index = self.yaw_camera_combo.findData(YAW_DEFAULT_CAMERA)
        if index >= 0:
            self.yaw_camera_combo.setCurrentIndex(index)
        ScenarioPanel._style_combo_popup(self.yaw_camera_combo)
        self.yaw_tag_edit = QLineEdit(YAW_DEFAULT_TAG)
        self.yaw_tag_edit.setPlaceholderText('tag11')
        grid.addWidget(QLabel('Camera'), 0, 0)
        grid.addWidget(self.yaw_camera_combo, 0, 1)
        grid.addWidget(QLabel('Tag'), 1, 0)
        grid.addWidget(self.yaw_tag_edit, 1, 1)
        layout.addLayout(grid)

        buttons = QHBoxLayout()
        self.ready_pose_button = QPushButton('Measurement Ready Pose')
        self.ready_pose_button.setToolTip(
            f'Run Task {READY_TASK_NAME}: pose -> D435 base x/y align -> '
            'left hand over the tag (no gripper, no contact).'
        )
        self.ready_pose_button.clicked.connect(self._start_ready_pose)
        self.yaw_detect_button = QPushButton('Detect')
        self.yaw_detect_button.clicked.connect(self._start_detect)
        self.yaw_cancel_button = QPushButton('Cancel')
        self.yaw_cancel_button.clicked.connect(
            lambda: self._stop_yaw('Yaw measurement cancelled', 'warning')
        )
        buttons.addWidget(self.ready_pose_button, 3)
        buttons.addWidget(self.yaw_detect_button, 2)
        buttons.addWidget(self.yaw_cancel_button, 1)
        layout.addLayout(buttons)

        self.yaw_status_label = QLabel(
            '1) Measurement Ready Pose puts the left hand over the tag. '
            '2) Detect measures the tag yaw in the base frame '
            '(robot does not move).'
        )
        self.yaw_status_label.setObjectName('secondaryNote')
        self.yaw_status_label.setWordWrap(True)
        layout.addWidget(self.yaw_status_label)
        self.yaw_result_view = QPlainTextEdit()
        self.yaw_result_view.setReadOnly(True)
        layout.addWidget(self.yaw_result_view, 1)
        row.addWidget(group, 1)

    def _build_yaw_align(self, row: QHBoxLayout) -> None:
        group = QGroupBox('Yaw Align')
        layout = QVBoxLayout(group)
        target_row = QHBoxLayout()
        self.yaw_target_spin = QDoubleSpinBox()
        self.yaw_target_spin.setRange(-90.0, 90.0)
        self.yaw_target_spin.setDecimals(2)
        self.yaw_target_spin.setSingleStep(0.1)
        self.yaw_target_spin.setSuffix(' deg')
        self.yaw_use_detected_button = QPushButton('Use detected')
        self.yaw_use_detected_button.setToolTip(
            'Copy the last detected yaw into Target yaw.'
        )
        self.yaw_use_detected_button.clicked.connect(self._use_detected_yaw)
        target_row.addWidget(QLabel('Target yaw'))
        target_row.addWidget(self.yaw_target_spin, 1)
        target_row.addWidget(self.yaw_use_detected_button)
        layout.addLayout(target_row)

        buttons = QHBoxLayout()
        self.yaw_align_button = QPushButton('Align')
        self.yaw_align_button.clicked.connect(self._start_align)
        self.yaw_stop_button = QPushButton('Stop')
        self.yaw_stop_button.clicked.connect(self._stop_yaw_motion)
        buttons.addWidget(self.yaw_align_button, 2)
        buttons.addWidget(self.yaw_stop_button, 1)
        layout.addLayout(buttons)

        self.align_status_label = QLabel(
            'Align: measure -> rotate the base in place by the difference '
            f'(max {YAW_ALIGN_MAX_DEG:.0f} deg) -> measure again. '
            f'Navigation stops within {NAV_YAW_TOLERANCE_DEG:.0f} deg. '
            'Run Measurement Ready Pose again afterwards to re-center x/y.'
        )
        self.align_status_label.setObjectName('secondaryNote')
        self.align_status_label.setWordWrap(True)
        layout.addWidget(self.align_status_label)
        self.align_result_view = QPlainTextEdit()
        self.align_result_view.setReadOnly(True)
        layout.addWidget(self.align_result_view, 1)
        row.addWidget(group, 1)

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------
    def _log(self, level: str, message: str) -> None:
        self.on_log(level, f'[Measurements] {message}')

    def _history(self, text: str) -> None:
        stamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        self.history_view.appendPlainText(f'[{stamp}] {text}')

    @staticmethod
    def _copy(view: QPlainTextEdit) -> None:
        clipboard = QApplication.clipboard()
        if clipboard is not None:
            clipboard.setText(view.toPlainText())

    def _tick(self) -> None:
        if self._tag_state != 'idle':
            try:
                self._tag_step()
            except Exception as exc:
                self._finish_tag(f'Tag measurement failed: {exc}', 'error')
        try:
            self._poll_own_task()
            if (
                self._align_state == 'settling'
                and time.monotonic() >= self._align_settle_until
            ):
                self._align_state = 'verifying'
                self._start_yaw_sampling('align_verify')
            if self._yaw_state != 'idle':
                self._yaw_step()
        except Exception as exc:
            self._fail_yaw(str(exc))
        self._update_yaw_buttons()
        self._odom_refresh_counter += 1
        if self._odom_refresh_counter >= 4:
            self._odom_refresh_counter = 0
            self._refresh_odometry()

    # ------------------------------------------------------------------
    # Tag-to-tag relative pose
    # ------------------------------------------------------------------
    def _start_tag_measurement(self) -> None:
        if self._tag_state != 'idle':
            return
        camera = str(self.camera_combo.currentData() or '')
        if camera not in self.cameras:
            self._log('error', f'camera {camera!r} is not available')
            return
        try:
            tag1 = parse_tag_name(self.tag1_edit.text())
            tag2 = parse_tag_name(self.tag2_edit.text())
        except ValueError as exc:
            self.tag_status_label.setText(str(exc))
            self._log('warning', str(exc))
            return
        if tag1 == tag2:
            self.tag_status_label.setText('Tag 1 and Tag 2 must differ.')
            return
        if self.vision is not None:
            try:
                self.vision.hold(VISION_OWNER, camera)
            except Exception as exc:
                self.tag_status_label.setText(str(exc))
                self._log('error', f'tag detection not started: {exc}')
                return
        self._tag_request = (camera, tag1, tag2)
        self._tag_state = 'starting'
        self._tag_deadline = time.monotonic() + VISION_START_TIMEOUT_SEC
        self._tag_pairs = []
        self._tag_seen = set()
        self.tag_measure_button.setEnabled(False)
        self.tag_cancel_button.setEnabled(True)
        self.tag_status_label.setText(f'Starting tag detection on {camera}...')
        self._log('info', f'measuring {tag2} relative to {tag1} on {camera}')

    def _tag_step(self) -> None:
        camera, tag1, tag2 = self._tag_request
        client = self.cameras[camera]
        now = time.monotonic()
        if self._tag_state == 'starting':
            ready, detail = (
                self.vision.ready(camera) if self.vision is not None
                else (True, '')
            )
            if not ready:
                if now > self._tag_deadline:
                    raise RuntimeError(
                        f'tag detection did not start: {detail}'
                    )
                self.tag_status_label.setText(detail)
                return
            self._tag_state = 'sampling'
            self._tag_marker = client.capture_marker()
            self._tag_deadline = now + TAG_SAMPLING_TIMEOUT_SEC
            self.tag_status_label.setText('Sampling...')
            return

        first = client.get_observation(tag1, newer_than_ns=self._tag_marker)
        second = client.get_observation(tag2, newer_than_ns=self._tag_marker)
        if first is not None and second is not None:
            key = (first.stamp_ns, second.stamp_ns)
            if (
                key not in self._tag_seen
                and abs(first.stamp_ns - second.stamp_ns)
                <= TAG_PAIR_MAX_SKEW_NS
            ):
                self._tag_seen.add(key)
                self._tag_pairs.append((first, second))
        count = len(self._tag_pairs)
        self.tag_status_label.setText(
            f'Sampling... {count}/{TAG_SAMPLE_COUNT}'
        )
        if count >= TAG_SAMPLE_COUNT:
            self._complete_tag()
        elif now > self._tag_deadline:
            if count >= TAG_MIN_SAMPLES:
                self._complete_tag()
                return
            missing = [
                tag for tag, obs in ((tag1, first), (tag2, second))
                if obs is None
            ]
            reasons = '; '.join(
                f'{tag}: {client.unavailable_reason(tag) or "not detected"}'
                for tag in missing
            )
            raise ObservationUnavailable(
                f'only {count} paired samples in '
                f'{TAG_SAMPLING_TIMEOUT_SEC:.0f} s'
                + (f' ({reasons})' if reasons else '')
            )

    def _complete_tag(self) -> None:
        camera, _tag1, _tag2 = self._tag_request
        result = average_relative_pose(
            self._tag_pairs,
            camera=camera,
            outlier_count=TAG_OUTLIER_COUNT,
        )
        text = format_tag_result(result)
        self.tag_result_view.setPlainText(text)
        self._history(text)
        self._save_tag(result)
        self._finish_tag(
            f'Done: |d| = {result.distance:.4f} m '
            f'({result.sample_count} samples)',
            'info',
        )
        self._log('info', text.replace('\n', ' |'))

    def _finish_tag(self, message: str, level: str) -> None:
        if self.vision is not None:
            try:
                self.vision.release_owner(VISION_OWNER)
            except Exception as exc:
                self._log('warning', f'tag detection release: {exc}')
        self._tag_state = 'idle'
        self._tag_request = None
        self.tag_measure_button.setEnabled(True)
        self.tag_cancel_button.setEnabled(False)
        self.tag_status_label.setText(message)
        if level != 'info':
            self._log(level, message)

    def _save_tag(self, result: TagRelativeResult) -> None:
        try:
            path = _append_csv(
                TAG_CSV,
                ['time', 'camera', 'tag1', 'tag2', 'x_m', 'y_m', 'z_m',
                 'roll_deg', 'pitch_deg', 'yaw_deg', 'distance_m',
                 'std_x_m', 'std_y_m', 'std_z_m', 'samples'],
                [datetime.now().isoformat(timespec='seconds'),
                 result.camera, result.tag1, result.tag2,
                 *(f'{v:.5f}' for v in result.xyz),
                 *(f'{v:.3f}' for v in result.rpy_deg),
                 f'{result.distance:.5f}',
                 *(f'{v:.5f}' for v in result.xyz_std),
                 result.sample_count],
            )
        except OSError as exc:
            self._log('warning', f'CSV not written: {exc}')
            return
        self._log('info', f'saved to {path}')

    # ------------------------------------------------------------------
    # Base odometry delta
    # ------------------------------------------------------------------
    def _odom_fresh(self) -> bool:
        received = getattr(self.odometry, 'latest_received', None)
        return (
            received is not None
            and time.monotonic() - received <= ODOM_STALE_SEC
        )

    def _update_odom_buttons(self) -> None:
        active = bool(self.odometry is not None and self.odometry.active)
        self.odom_start_button.setEnabled(
            self.odometry is not None and not active
        )
        self.odom_finish_button.setEnabled(active)
        self.odom_cancel_button.setEnabled(active)

    def _refresh_odometry(self) -> None:
        if self.odometry is None:
            self.odom_status_label.setText('Base odometry is unavailable.')
            return
        pose = self.odometry.latest_pose
        if pose is None:
            self.odom_status_label.setText('Waiting for /rby1/odom ...')
        else:
            state = 'live' if self._odom_fresh() else 'STALE'
            self.odom_status_label.setText(
                f'/rby1/odom {state}: x={pose[0]:+.3f} m, '
                f'y={pose[1]:+.3f} m, yaw={math.degrees(pose[2]):+.1f} deg'
            )
        if self.odometry.active:
            delta = self.odometry.current()
            self.odom_live_label.setText(
                f'Measuring: xy = [{delta.x:+.4f}, {delta.y:+.4f}] m'
            )
        self._update_odom_buttons()

    def _start_odometry(self) -> None:
        if self.odometry is None:
            return
        if not self._odom_fresh():
            self._log('error', 'odometry is stale; measurement not started')
            self.odom_live_label.setText(
                'Cannot start: /rby1/odom is not being received.'
            )
            return
        try:
            self.odometry.start()
        except RuntimeError as exc:
            self._log('error', str(exc))
            return
        self.odom_result_view.clear()
        self.odom_live_label.setText('Measuring...')
        self._log('info', 'base odometry measurement started')
        self._update_odom_buttons()

    def _finish_odometry(self) -> None:
        if self.odometry is None or not self.odometry.active:
            return
        stale = not self._odom_fresh()
        delta = self.odometry.finish()
        text = format_odometry_delta(delta)
        if stale:
            text += '\nWARNING: odometry was stale at Finish.'
        note = self.odom_note_edit.text().strip()
        title = 'Base odometry delta' + (f' [{note}]' if note else '')
        self.odom_result_view.setPlainText(text)
        self.odom_live_label.setText('Finished.')
        self._history(f'{title}\n{text}')
        self._log('info', f'{title}: ' + text.replace('\n', ' | '))
        self._save_odometry(delta, note)
        self._update_odom_buttons()

    def _cancel_odometry(self) -> None:
        if self.odometry is None:
            return
        self.odometry.cancel()
        self.odom_live_label.setText('Cancelled.')
        self._log('info', 'base odometry measurement cancelled')
        self._update_odom_buttons()

    def _save_odometry(self, delta: OdometryDelta, note: str) -> None:
        start = delta.start_pose or (math.nan,) * 3
        end = delta.end_pose or (math.nan,) * 3
        try:
            path = _append_csv(
                ODOM_CSV,
                ['time', 'note', 'dx_start_m', 'dy_start_m', 'dyaw_deg',
                 'dx_odom_m', 'dy_odom_m', 'planar_distance_m',
                 'path_length_m', 'duration_s',
                 'start_x', 'start_y', 'start_yaw_deg',
                 'end_x', 'end_y', 'end_yaw_deg',
                 'samples', 'skipped_jumps'],
                [datetime.now().isoformat(timespec='seconds'), note,
                 f'{delta.x:.5f}', f'{delta.y:.5f}',
                 f'{math.degrees(delta.yaw):.3f}',
                 f'{delta.odom_dx:.5f}', f'{delta.odom_dy:.5f}',
                 f'{delta.planar_distance:.5f}',
                 f'{delta.path_length:.4f}', f'{delta.duration_sec:.2f}',
                 f'{start[0]:.5f}', f'{start[1]:.5f}',
                 f'{math.degrees(start[2]):.3f}',
                 f'{end[0]:.5f}', f'{end[1]:.5f}',
                 f'{math.degrees(end[2]):.3f}',
                 delta.sample_count, delta.skipped_jumps],
            )
        except OSError as exc:
            self._log('warning', f'CSV not written: {exc}')
            return
        self._log('info', f'saved to {path}')

    def close_panel(self) -> None:
        self.timer.stop()
        if self._tag_state != 'idle':
            self._finish_tag('closed', 'info')
        if self._yaw_state != 'idle':
            self._release_yaw_camera()

    # ------------------------------------------------------------------
    # Tag yaw: Tasks started from this panel
    # ------------------------------------------------------------------
    def _hook_runner_finished(self) -> None:
        if self.runner is None:
            return
        previous = self.runner.on_finished

        def finished(result, _previous=previous):
            if result.task_name == self._own_task:
                self._own_task_result = result
            _previous(result)

        self.runner.on_finished = finished

    def _runner_active(self) -> bool:
        return bool(self.runner is not None and self.runner.active)

    def _start_own_task(self, task) -> bool:
        if self.runner is None:
            self._log('error', 'Task runner is unavailable')
            return False
        if self.runner.active:
            self._log('warning', 'another Task is running; stop it first')
            return False
        self._own_task = task.name
        self._own_task_result = None
        self._own_task_idle_since = None
        try:
            self.runner.start(task)
        except Exception as exc:
            self._own_task = ''
            self._log('error', f'Task start rejected: {exc}')
            return False
        return True

    def _poll_own_task(self) -> None:
        if not self._own_task:
            return
        result = self._own_task_result
        if result is None:
            if self._runner_active():
                self._own_task_idle_since = None
                return
            # The runner goes inactive just before it reports the result (from
            # the ROS thread); give the report a moment to arrive.
            now = time.monotonic()
            if self._own_task_idle_since is None:
                self._own_task_idle_since = now
            if now - self._own_task_idle_since < OWN_TASK_RESULT_GRACE_SEC:
                return
            message = 'Task ended without a result'
            status = None
        else:
            message = result.message
            status = result.status
        name = self._own_task
        self._own_task = ''
        self._own_task_result = None
        succeeded = status is TaskRunStatus.SUCCEEDED
        if name == YAW_ALIGN_TASK_NAME:
            if not succeeded:
                self._fail_yaw(f'base rotation did not finish: {message}')
                return
            self._align_state = 'settling'
            self._align_settle_until = time.monotonic() + YAW_SETTLE_SEC
            self.align_status_label.setText('Rotation done; re-measuring...')
        else:
            text = (
                f'{name}: done. Now press Detect.' if succeeded
                else f'{name}: {status.value if status else "ended"} - {message}'
            )
            self.yaw_status_label.setText(text)
            self._log('info' if succeeded else 'warning', text)

    def _start_ready_pose(self) -> None:
        if self._yaw_busy():
            return
        try:
            task = load_tasks_from_source().get(READY_TASK_NAME)
        except Exception as exc:
            self._log('error', f'task.py load failed: {exc}')
            return
        if task is None:
            self._log('error', f'Task {READY_TASK_NAME!r} is not registered')
            return
        # Measure the tag/camera the Task's hand step uses.
        hand_steps = [
            step for step in task.commands
            if getattr(step, 'object_id', None)
            and getattr(step, 'camera_source', None)
        ]
        if hand_steps:
            last = hand_steps[-1]
            self.yaw_tag_edit.setText(str(last.object_id).replace('_', ''))
            index = self.yaw_camera_combo.findData(last.camera_source)
            if index >= 0:
                self.yaw_camera_combo.setCurrentIndex(index)
        if self._start_own_task(task):
            self.yaw_status_label.setText(f'Running {READY_TASK_NAME}...')
            self._log('info', f'started {READY_TASK_NAME}')

    # ------------------------------------------------------------------
    # Tag yaw: sampling
    # ------------------------------------------------------------------
    def _yaw_busy(self) -> bool:
        return (
            self._yaw_state != 'idle'
            or self._align_state != 'idle'
            or bool(self._own_task)
        )

    def _update_yaw_buttons(self) -> None:
        busy = self._yaw_busy()
        runner_busy = self._runner_active()
        idle = not busy and not runner_busy
        self.ready_pose_button.setEnabled(idle)
        self.yaw_detect_button.setEnabled(idle)
        self.yaw_align_button.setEnabled(idle)
        self.yaw_cancel_button.setEnabled(
            self._yaw_state != 'idle' and self._align_state == 'idle'
        )
        self.yaw_use_detected_button.setEnabled(self._last_yaw is not None)
        self.yaw_stop_button.setEnabled(
            self._align_state != 'idle' or bool(self._own_task)
        )

    def _start_detect(self) -> None:
        if self._yaw_busy() or self._runner_active():
            return
        try:
            self._start_yaw_sampling('detect')
        except Exception as exc:
            self._fail_yaw(str(exc))

    def _start_yaw_sampling(self, job: str) -> None:
        camera = str(self.yaw_camera_combo.currentData() or '')
        if camera not in self.cameras:
            raise RuntimeError(f'camera {camera!r} is not available')
        tag = parse_tag_name(self.yaw_tag_edit.text())
        if self.vision is not None:
            self.vision.hold(YAW_VISION_OWNER, camera)
        self._yaw_job = job
        self._yaw_request = (camera, tag)
        self._yaw_state = 'starting'
        self._yaw_deadline = time.monotonic() + VISION_START_TIMEOUT_SEC
        self._yaw_samples = []
        self._yaw_seen = set()
        label = (
            self.yaw_status_label if job == 'detect'
            else self.align_status_label
        )
        label.setText(f'Starting tag detection on {camera}...')

    def _yaw_step(self) -> None:
        camera, tag = self._yaw_request
        client = self.cameras[camera]
        now = time.monotonic()
        label = (
            self.yaw_status_label if self._yaw_job == 'detect'
            else self.align_status_label
        )
        if self._yaw_state == 'starting':
            ready, detail = (
                self.vision.ready(camera) if self.vision is not None
                else (True, '')
            )
            if not ready:
                if now > self._yaw_deadline:
                    raise RuntimeError(f'tag detection did not start: {detail}')
                label.setText(detail)
                return
            self._yaw_state = 'sampling'
            self._yaw_marker = client.capture_marker()
            self._yaw_deadline = now + YAW_SAMPLING_TIMEOUT_SEC
            return

        observation = client.get_observation(tag, newer_than_ns=self._yaw_marker)
        if observation is not None and observation.stamp_ns not in self._yaw_seen:
            self._yaw_seen.add(observation.stamp_ns)
            self._yaw_samples.append(observation)
        count = len(self._yaw_samples)
        label.setText(f'Sampling {tag}... {count}/{YAW_SAMPLE_COUNT}')
        if count < YAW_SAMPLE_COUNT:
            if now <= self._yaw_deadline:
                return
            if count < YAW_MIN_SAMPLES:
                reason = client.unavailable_reason(tag) or 'not detected'
                raise ObservationUnavailable(
                    f'only {count} samples of {tag} in '
                    f'{YAW_SAMPLING_TIMEOUT_SEC:.0f} s ({reason})'
                )
        result = average_tag_yaw(
            self._yaw_samples,
            camera=camera,
            outlier_count=min(YAW_OUTLIER_COUNT, count - 1),
        )
        job = self._yaw_job
        self._release_yaw_camera()
        self._yaw_done(job, result)

    def _release_yaw_camera(self) -> None:
        if self.vision is not None:
            try:
                self.vision.release_owner(YAW_VISION_OWNER)
            except Exception as exc:
                self._log('warning', f'tag detection release: {exc}')
        self._yaw_state = 'idle'
        self._yaw_job = ''
        self._yaw_request = None

    def _stop_yaw(self, message: str, level: str) -> None:
        if self._yaw_state != 'idle':
            self._release_yaw_camera()
        self._align_state = 'idle'
        self.yaw_status_label.setText(message)
        if level != 'info':
            self._log(level, message)

    def _fail_yaw(self, message: str) -> None:
        aligning = self._align_state != 'idle'
        if self._yaw_state != 'idle':
            self._release_yaw_camera()
        self._align_state = 'idle'
        if aligning:
            self.align_status_label.setText(f'Align failed: {message}')
            self._log('error', f'yaw align failed: {message}')
        else:
            self.yaw_status_label.setText(f'Failed: {message}')
            self._log('error', f'yaw measurement failed: {message}')

    def _yaw_done(self, job: str, result: TagYawResult) -> None:
        self._last_yaw = result
        text = format_tag_yaw(result)
        if job == 'detect':
            self.yaw_result_view.setPlainText(text)
            self.yaw_status_label.setText(
                f'Done: yaw = {result.yaw_deg:+.2f} deg '
                f'(std {result.std_deg:.2f}, {result.sample_count} samples)'
            )
            self._history(text)
            self._save_yaw('detect', result)
            self._log('info', text.replace('\n', ' |'))
        elif job == 'align_measure':
            self._align_rotate(result)
        elif job == 'align_verify':
            self._align_finish(result)

    # ------------------------------------------------------------------
    # Tag yaw: align
    # ------------------------------------------------------------------
    def _use_detected_yaw(self) -> None:
        if self._last_yaw is not None:
            self.yaw_target_spin.setValue(round(self._last_yaw.yaw_deg, 2))

    def _start_align(self) -> None:
        if self._yaw_busy() or self._runner_active():
            return
        self._align_target = float(self.yaw_target_spin.value())
        self._align_before = None
        self._align_state = 'measuring'
        self.align_result_view.clear()
        try:
            self._start_yaw_sampling('align_measure')
        except Exception as exc:
            self._fail_yaw(str(exc))
            return
        self._log(
            'info', f'yaw align to {self._align_target:+.2f} deg started'
        )

    def _align_rotate(self, before: TagYawResult) -> None:
        self._align_before = before
        correction = yaw_correction_deg(
            before.yaw_deg, self._align_target, before.symmetry_deg
        )
        self._align_correction = correction
        self.align_result_view.setPlainText(
            f'before  yaw = {before.yaw_deg:+.2f} deg '
            f'(std {before.std_deg:.2f})\n'
            f'target  yaw = {self._align_target:+.2f} deg\n'
            f'rotate  base {correction:+.2f} deg (+ = CCW / left)'
        )
        if abs(correction) > YAW_ALIGN_MAX_DEG:
            raise RuntimeError(
                f'correction {correction:+.2f} deg exceeds '
                f'{YAW_ALIGN_MAX_DEG:.0f} deg; align the robot roughly first'
            )
        if abs(correction) < NAV_YAW_TOLERANCE_DEG:
            self._align_state = 'idle'
            message = (
                f'Already within {NAV_YAW_TOLERANCE_DEG:.0f} deg '
                f'(error {correction:+.2f} deg); base not moved.'
            )
            self.align_status_label.setText(message)
            self._history(
                f'Yaw align {before.tag}: {message}'
            )
            self._save_yaw('align_skip', before, correction=correction)
            self._log('info', message)
            return
        task = Task(YAW_ALIGN_TASK_NAME)
        task.move_to(
            0.0, 0.0, math.radians(correction),
            timeout_sec=YAW_ALIGN_TIMEOUT_SEC,
        )
        self._align_state = 'rotating'
        if not self._start_own_task(task.build()):
            raise RuntimeError('base rotation Task was not started')
        self.align_status_label.setText(
            f'Rotating base {correction:+.2f} deg...'
        )
        self._save_yaw('align_before', before, correction=correction)

    def _align_finish(self, after: TagYawResult) -> None:
        self._align_state = 'idle'
        before = self._align_before
        residual = fold_angle_deg(
            after.yaw_deg - self._align_target, after.symmetry_deg
        )
        lines = [
            f'before  yaw = {before.yaw_deg:+.2f} deg' if before else '',
            f'rotated base {self._align_correction:+.2f} deg',
            f'after   yaw = {after.yaw_deg:+.2f} deg '
            f'(std {after.std_deg:.2f})',
            f'target  yaw = {self._align_target:+.2f} deg',
            f'residual    = {residual:+.2f} deg',
        ]
        text = '\n'.join(line for line in lines if line)
        self.align_result_view.setPlainText(text)
        self.align_status_label.setText(
            f'Done: residual {residual:+.2f} deg. Run Measurement Ready Pose '
            'again to re-center x/y over the tag.'
        )
        self._history(f'Yaw align {after.tag}\n{text}')
        self._save_yaw(
            'align_after', after,
            correction=self._align_correction, residual=residual,
        )
        self._log('info', 'yaw align: ' + text.replace('\n', ' |'))

    def _stop_yaw_motion(self) -> None:
        if self._own_task and self.runner is not None:
            name = self._own_task
            # Clear first so the CANCELED result is not reported as a failure.
            self._own_task = ''
            self._own_task_result = None
            self.runner.stop('Stopped from Measurements tab')
            if name != YAW_ALIGN_TASK_NAME:
                self.yaw_status_label.setText(f'{name} stopped.')
                self._log('warning', f'{name} stopped by operator')
        if self._yaw_state != 'idle':
            self._release_yaw_camera()
        if self._align_state != 'idle':
            self._align_state = 'idle'
            self.align_status_label.setText('Align stopped.')
            self._log('warning', 'yaw align stopped by operator')

    def _save_yaw(
        self,
        kind: str,
        result: TagYawResult,
        *,
        correction: Optional[float] = None,
        residual: Optional[float] = None,
    ) -> None:
        aligning = kind != 'detect'
        fmt = lambda value: '' if value is None else f'{value:.3f}'  # noqa: E731
        try:
            path = _append_csv(
                YAW_CSV,
                ['time', 'kind', 'camera', 'tag', 'yaw_deg', 'std_deg',
                 'samples', 'target_deg', 'correction_deg', 'residual_deg',
                 'tag_x_m', 'tag_y_m', 'tag_z_m'],
                [datetime.now().isoformat(timespec='seconds'), kind,
                 result.camera, result.tag,
                 f'{result.yaw_deg:.3f}', f'{result.std_deg:.3f}',
                 result.sample_count,
                 fmt(self._align_target if aligning else None),
                 fmt(correction), fmt(residual),
                 *(f'{v:.5f}' for v in result.position)],
            )
        except OSError as exc:
            self._log('warning', f'CSV not written: {exc}')
            return
        self._log('info', f'saved to {path}')


__all__ = ['MeasurementsPanel']
