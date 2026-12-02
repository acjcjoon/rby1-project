"""Qt operator UI that runs planner Tasks with execution-time perception."""
from __future__ import annotations

from typing import Dict

from .main_window import MainWindow
from .measurements_ui import MeasurementsPanel
from .qt_compat import QComboBox, QHBoxLayout, QLabel, QTimer, QWidget
from .scenario_ui import ScenarioPanel

from .task_commands import (
    BackgroundGripperStep,
    CameraFrameLinearAbsoluteStep,
    CameraLinearAbsolutePrintStep,
    CameraLinearAbsoluteStep,
    CameraMoveToTagStep,
    DoorCloseArcStep,
    CommandKind,
    MoveToStep,
    RewindStep,
    RunnableTaskDefinition,
    VslamStep,
)
from .task_registry import load_tasks_from_source
from .vslam_ui import VslamPanel


class PlannerScenarioPanel(ScenarioPanel):
    """Scenario panel backed by the PlannerNode's camera-aware runner."""

    def __init__(
        self,
        backend,
        *,
        on_log,
        on_active_changed,
        parent=None,
    ) -> None:
        # ScenarioPanel.__init__ creates the canonical control TaskRunner, so
        # initialize only QWidget and reuse PlannerNode.task_runner instead.
        QWidget.__init__(self, parent)
        self.backend = backend
        self.on_log = on_log
        self.on_active_changed = on_active_changed
        self.tasks: Dict[str, RunnableTaskDefinition] = {}
        self.runner = backend.task_runner
        self._node_status_callback = self.runner.on_status
        self.runner.on_status = self._runner_status
        self.runner.on_active_changed = self._runner_active_changed

        self._build_ui()
        self._update_source_note()
        self._connect_cancel_to_planner_runner()
        self._build_tag_detection_row()
        self.reload_tasks(initial=True)

    def _update_source_note(self) -> None:
        for label in self.findChildren(QLabel):
            if label.text().startswith('Edit task.py in the IDE'):
                label.setText(
                    'Edit planner task.py in the IDE, then Reload Tasks. '
                    'Delete removes only the current UI list entry.'
                )
                break

    def _build_tag_detection_row(self) -> None:
        """Mode switch for the per-camera AprilTag detection processes."""

        self.vision = getattr(self.backend, 'vision', None)
        if self.vision is None:
            return
        row = QHBoxLayout()
        self.tag_mode_combo = QComboBox()
        for label, value in (
            ('Auto (only during tag steps)', 'auto'),
            ('Always on', 'on'),
            ('Off', 'off'),
        ):
            self.tag_mode_combo.addItem(label, value)
        self._style_combo_popup(self.tag_mode_combo)
        self.tag_mode_combo.setCurrentIndex(
            ('auto', 'on', 'off').index(self.vision.mode)
        )
        self.tag_mode_combo.setToolTip(
            'AprilTag detection costs about one CPU core per camera. Auto '
            'starts a camera only for Task steps that read a tag. Use '
            '"Always on" to view tags or measure offsets outside a Task.'
        )
        self.tag_mode_combo.currentIndexChanged.connect(
            self._tag_mode_changed
        )
        self.tag_status_label = QLabel('')
        self.tag_status_label.setObjectName('secondaryNote')
        self.tag_status_label.setWordWrap(True)
        row.addWidget(QLabel('Tag detection'))
        row.addWidget(self.tag_mode_combo, 1)
        tasks_layout = self.task_list.parentWidget().layout()
        tasks_layout.addLayout(row)
        tasks_layout.addWidget(self.tag_status_label)
        self._tag_status_timer = QTimer(self)
        self._tag_status_timer.setInterval(500)
        self._tag_status_timer.timeout.connect(self._refresh_tag_status)
        self._tag_status_timer.start()

    def _tag_mode_changed(self, *_args) -> None:
        mode = str(self.tag_mode_combo.currentData())
        try:
            self.vision.set_mode(mode)
        except Exception as exc:
            self._log('warning', f'Tag detection mode not changed: {exc}')
            self.tag_mode_combo.blockSignals(True)
            self.tag_mode_combo.setCurrentIndex(
                ('auto', 'on', 'off').index(self.vision.mode)
            )
            self.tag_mode_combo.blockSignals(False)
            return
        self._log('info', f'Tag detection mode: {mode}')

    def _refresh_tag_status(self) -> None:
        for line in self.vision.drain_log():
            self._log('info', line)
        self.tag_status_label.setText(self.vision.status_text())

    def _connect_cancel_to_planner_runner(self) -> None:
        try:
            self.cancel_button.clicked.disconnect()
        except (RuntimeError, TypeError):
            pass
        self.cancel_button.clicked.connect(self._cancel_selected_task)

    def _cancel_selected_task(self) -> None:
        if self.runner.active:
            self.runner.stop('Task stopped by planner UI operator')
        else:
            self.backend.cancel_motion()

    def _runner_status(self, message: str) -> None:
        self._node_status_callback(message)
        super()._runner_status(message)

    def reload_tasks(self, initial: bool = False) -> None:
        del initial
        if self.runner.active:
            self._log('warning', 'Stop the running Task before reloading.')
            return
        selected = self._selected_name()
        try:
            self.tasks = load_tasks_from_source()
        except Exception as exc:
            self.tasks = {}
            self._log('error', f'Planner Task source load failed: {exc}')
        else:
            self._log(
                'info',
                f'Planner Task source loaded: {len(self.tasks)} Task(s)',
            )
        self._fill_task_list(selected)
        if not self.tasks:
            self._log('warning', 'No runnable planner Tasks are registered.')

    def delete_selected(self) -> None:
        if self.runner.active:
            self._log('warning', 'Stop the running Task before deleting.')
            return
        name = self._selected_name()
        if not name:
            self._log('warning', 'Select a Task to delete.')
            return
        self.tasks.pop(name, None)
        self._fill_task_list()
        self._log(
            'info',
            f'Removed {name!r} from the current list. Reload restores it.',
        )

    def _show_selected(self, name: str) -> None:
        task = self.tasks.get(name)
        if task is None:
            self.task_preview.clear()
            return

        lines = [task.name]
        if task.description:
            lines.append(task.description)
        lines.append('')
        for index, command in enumerate(task.commands, 1):
            if isinstance(command, RewindStep):
                repeat = (
                    'infinite'
                    if command.repeat_count is None
                    else f'{command.repeat_count} total runs'
                )
                lines.append(f'{index}. rewind: {repeat}')
                continue
            if isinstance(command, BackgroundGripperStep):
                inner = command.command
                speed = (
                    f'{float(inner.velocity_limit):.3f} ratio/s'
                    if inner.velocity_limit is not None
                    else 'default'
                )
                lines.append(
                    f'{index}. {inner.kind.value} (background): '
                    f'{inner.group}; speed={speed}; next step starts '
                    'without waiting'
                )
                continue
            if isinstance(command, VslamStep):
                detail = {
                    'start': (
                        f'start cuVSLAM in {command.mode} mode'
                        + (f' (map {command.map_name})'
                           if command.map_name else '')
                        + f'; wait for tracking <= {command.timeout_sec:.0f} s'
                    ),
                    'correct': (
                        'stop base, wait for station correction '
                        f'<= {command.timeout_sec:.0f} s'
                    ),
                    'operator': (
                        'operator drives with the Base tab and saves points '
                        'in the VSLAM tab until "Finish mapping"'
                    ),
                    'save_map': (
                        'save map '
                        + (command.map_name or 'map_<date>_<time>')
                    ),
                }[command.action]
                lines.append(f'{index}. vslam_{command.action}: {detail}')
                continue
            if isinstance(command, MoveToStep):
                lines.append(
                    f'{index}. move_to: x={command.x:.3f} m, '
                    f'y={command.y:.3f} m, yaw={command.yaw:.3f} rad; '
                    f'timeout={command.timeout_sec:.1f} s'
                )
                continue
            if isinstance(command, DoorCloseArcStep):
                lines.append(
                    f'{index}. door_close_{command.stage}'
                    + (
                        ' (reuse previous observation)'
                        if command.reuse_previous_observation
                        else ''
                    )
                    + f': source={command.camera_source}; '
                    f'object={command.object_id}; '
                    f'open = {command.reference_open_deg:g} + (pitch - '
                    f'{command.reference_pitch_deg:g}) / {command.pitch_sign:g}; '
                    f'allowed [{command.min_close_deg:g}, '
                    f'{command.max_close_deg:g}] deg; '
                    f'r={command.radius_m:.3f} m; '
                    f'closed TCP->hinge {command.closed_center_direction_deg:.1f} deg'
                )
                continue
            if isinstance(command, CameraMoveToTagStep):
                lines.append(
                    f'{index}. camera_move_to_tag: '
                    f'source={command.camera_source}; '
                    f'object={command.object_id}; '
                    f'desired_tag_in_{command.desired_tag_frame}=('
                    f'{command.desired_tag_x:.3f}, '
                    f'{command.desired_tag_y:.3f}) m; '
                    f'allowed_error_in_base: '
                    f'x=[{-command.threshold_x_minus:.3f}, 0.000] m, '
                    f'y=[0.000, {command.threshold_y_plus:.3f}] m; '
                    f'yaw={command.relative_yaw:.3f} rad; '
                    f'nav_timeout={command.navigation_timeout_sec:.1f} s'
                )
                continue
            if isinstance(command, CameraLinearAbsoluteStep):
                if isinstance(command, CameraFrameLinearAbsoluteStep):
                    step_name = 'camera_frame_linear_absolute'
                    offset_name = 'object_to_controlled_xyz'
                    offset = command.object_to_controlled_frame_position
                    frame_detail = (
                        f'; controlled_frame={command.controlled_frame}; '
                        f'preserve_ee_orientation='
                        f'{command.preserve_end_effector_orientation}'
                    )
                else:
                    step_name = (
                        'camera_linear_absolute_print'
                        if isinstance(command, CameraLinearAbsolutePrintStep)
                        else 'camera_linear_absolute'
                    )
                    offset_name = 'object_to_ee_xyz'
                    offset = command.object_to_end_effector_position
                    frame_detail = ''
                detail = (
                    f'source={command.camera_source}; '
                    f'{command.group} <- {command.object_id}; '
                    f'timeout={command.detection_timeout_sec:.3f}s; '
                    f'{offset_name}={list(offset)}{frame_detail}'
                )
                lines.append(
                    f'{index}. {step_name}: {detail}'
                    + self._step_impedance_suffix(command)
                )
                continue
            if command.kind in (
                CommandKind.GRIPPER_CLOSE,
                CommandKind.GRIPPER_SET,
            ):
                speed = (
                    f'{float(command.velocity_limit):.3f} ratio/s'
                    if command.velocity_limit is not None
                    else 'default'
                )
                target = (
                    f'; ratio={float(command.values[0]):.3f}'
                    if command.kind is CommandKind.GRIPPER_SET
                    else ''
                )
                detail = (
                    f'{command.group}{target}; '
                    f'speed={speed}; '
                    f'settle={float(command.seconds or 0.0):.3f} s'
                )
            elif command.kind is CommandKind.GRIPPER_OPEN:
                speed = (
                    f'{float(command.velocity_limit):.3f} ratio/s'
                    if command.velocity_limit is not None
                    else 'default'
                )
                detail = (
                    f'{command.group}; speed={speed}; wait for open target'
                )
            elif command.kind is CommandKind.DELAY:
                detail = f'{float(command.seconds or 0.0):.3f} s'
            elif getattr(command, 'waypoints', ()):
                last = [round(float(v), 4) for v in command.waypoints[-1]]
                detail = (
                    f'{command.group}; {len(command.waypoints)} waypoints; '
                    f'duration={float(command.minimum_time):.2f} s; '
                    f'v<={float(command.linear_velocity):.3f} m/s; '
                    f'w<={float(command.angular_velocity):.3f} rad/s; '
                    f'last={last}'
                )
            elif command.joint_targets:
                detail = '; '.join(
                    f'{group} {list(values)}'
                    for group, values in command.joint_targets
                )
            else:
                detail = f'{command.group}  {list(command.values)}'
            lines.append(
                f'{index}. {command.kind.value}: {detail}'
                + self._step_impedance_suffix(command)
            )
        self.task_preview.setPlainText('\n'.join(lines))


class PlannerMainWindow(MainWindow):
    """Reuse the control UI while replacing its Scenario Task source."""

    def __init__(self, backend) -> None:
        super().__init__(backend)
        self.setWindowTitle('RB-Y1 Planner')
        # Inserted before Diagnostics; Base (0) and Joints (1) keep their
        # indexes, which the Scenario lock uses.
        self.vslam_panel = VslamPanel(
            getattr(backend, 'vslam', None),
            on_log=self.append_log,
            stop_base=self._stop_base_only,
            runner=backend.task_runner,
        )
        self.tabs.insertTab(self.tabs.count() - 1, self.vslam_panel, 'VSLAM')
        self.measurements_panel = MeasurementsPanel(
            backend,
            on_log=self.append_log,
        )
        self.tabs.insertTab(
            self.tabs.count() - 1,
            self.measurements_panel,
            'Measurements',
        )
        backend.task_runner.on_operator_control = (
            self._operator_base_control_changed
        )

    def closeEvent(self, event):  # noqa: N802
        panel = getattr(self, 'measurements_panel', None)
        if panel is not None:
            panel.close_panel()
        super().closeEvent(event)

    def _base_jog_blocked(self) -> bool:
        # A Nav2 Goto owns the base: Base tab jog must not fight it.
        vslam = getattr(self.backend, 'vslam', None)
        if vslam is not None and vslam.navigation_busy():
            return True
        return super()._base_jog_blocked()

    def _build_scenario_tab(self) -> QWidget:
        self.scenario_panel = PlannerScenarioPanel(
            self.backend,
            on_log=self.append_log,
            on_active_changed=self._scenario_active_changed,
        )
        return self.scenario_panel


__all__ = ['PlannerMainWindow', 'PlannerScenarioPanel']
