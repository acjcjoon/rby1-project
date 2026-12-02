"""문 닫기: 실행 시점 close 태그 pitch -> 실제 개방각 -> 그 자세에 맞춘 원호 (로봇/ROS 없음)."""
import math

import pytest

from rby1_planner.control_commands import CommandKind
from rby1_planner.observation import ObjectObservation, rpy_deg_to_quaternion
from rby1_planner.task_commands import DoorCloseArcStep, Task
from rby1_planner.task_lifecycle import TaskRunStatus
from rby1_planner.task_runner import PlannerTaskRunner

from test_task_runner import FakeBackend, FakeCamera, FakeNode

WALL_YAW = 90.0
RADIUS = 0.232
START_ANGLE = 6.9   # 닫힘 상태 경첩 -> 손잡이 방향 (벽 기준)


def _closed_center_direction(wall_yaw=WALL_YAW, start=START_ANGLE):
    """task._door_arc 와 같은 식: 닫힘 상태 TCP -> 경첩 방향 (base XY deg)."""
    yaw = math.radians(wall_yaw)
    a = math.radians(start)
    x, z = RADIUS * math.cos(a), RADIUS * math.sin(a)
    hx, hy = x * math.sin(yaw) - z * math.cos(yaw), -x * math.cos(yaw) - z * math.sin(yaw)
    return math.degrees(math.atan2(-hy, -hx)) % 360.0


def _step(**overrides):
    values = dict(
        group='right_arm', object_id='tag_6', radius_m=RADIUS,
        closed_center_direction_deg=_closed_center_direction(), wall_yaw_deg=WALL_YAW,
        reference_open_deg=90.0, reference_pitch_deg=12.0, pitch_sign=-1.0,
        min_close_deg=80.0, max_close_deg=120.0, max_tilt_deg=20.0,
        step_deg=2.0, duration_per_90_deg_sec=10.0, linear_velocity=0.05, angular_velocity=0.3,
    )
    values.update(overrides)
    return DoorCloseArcStep(**values)


def _tag(pitch_deg, *, tilt_deg=0.0, wall_yaw=WALL_YAW, stamp_ns=1_000_000_001):
    """벽 축 기준 위쪽 축으로 pitch_deg 돌아간 수직 태그 (base 관측). tilt_deg 는 앞뒤로 기울임."""
    return ObjectObservation(
        object_id='tag_6', frame_id='base', stamp_ns=stamp_ns, received_at_ns=stamp_ns,
        position=(0.5, 0.3, 0.9),
        orientation_xyzw=rpy_deg_to_quaternion((90.0 + tilt_deg, 0.0, wall_yaw - 90.0 + pitch_deg)),
        confidence=1.0,
    )


def _rotate(point, center, angle_deg):
    a = math.radians(angle_deg)
    dx, dy = point[0] - center[0], point[1] - center[1]
    return (center[0] + dx * math.cos(a) - dy * math.sin(a),
            center[1] + dx * math.sin(a) + dy * math.cos(a))


# ---------------------------------------------------------------------------
# pitch -> 개방각
# ---------------------------------------------------------------------------
@pytest.mark.parametrize('pitch, expected', [
    (12.0, 90.0),     # 정확히 90° 열림
    (-18.0, 120.0),   # 30° 더 열림 -> pitch 30° 감소
    (2.0, 100.0),
    (22.0, 80.0),
])
def test_open_angle_follows_user_formula(pitch, expected):
    open_deg, measured, tilt = _step().measure(_tag(pitch))
    assert measured == pytest.approx(pitch, abs=1e-9)
    assert tilt == pytest.approx(0.0, abs=1e-6)
    assert open_deg == pytest.approx(90.0 + (12.0 - pitch))
    assert open_deg == pytest.approx(expected)


def test_pitch_is_measured_against_the_configured_wall_axes():
    # 벽 방향이 바뀌어도 (wall_yaw 0) 같은 벽 기준 pitch 를 읽는다
    step = _step(wall_yaw_deg=0.0, closed_center_direction_deg=_closed_center_direction(0.0))
    open_deg, pitch, _ = step.measure(_tag(-8.0, wall_yaw=0.0))
    assert pitch == pytest.approx(-8.0, abs=1e-9)
    assert open_deg == pytest.approx(110.0)


def test_door_opening_clockwise_lowers_pitch_one_to_one():
    """기하 확인: 문(태그)이 위에서 봐서 시계 방향으로 θ 돌면 벽 기준 pitch 가 θ 만큼 준다."""
    step = _step()
    for theta in (0.0, 30.0, 90.0, 120.0):
        observation = _tag(12.0 + 90.0 - theta)   # 90° 기준 +12 에서 θ 만큼 시계 방향
        pitch, _ = step.tag_pitch_and_tilt_deg(observation)
        assert pitch == pytest.approx(102.0 - theta, abs=1e-9)


@pytest.mark.parametrize('pitch', [22.5, 30.0, -18.5, -40.0, 192.0])
def test_out_of_range_angle_is_rejected_not_clamped(pitch):
    with pytest.raises(ValueError, match='outside'):
        _step().measure(_tag(pitch))


def test_tilted_tag_orientation_is_rejected():
    with pytest.raises(ValueError, match='tilted'):
        _step().measure(_tag(12.0, tilt_deg=25.0))
    # 작은 기울기는 허용 (pitch 는 위쪽 축 회전만 읽는다)
    open_deg, _, tilt = _step().measure(_tag(12.0, tilt_deg=5.0))
    assert tilt == pytest.approx(5.0, abs=1e-6)
    assert open_deg == pytest.approx(90.0, abs=0.1)   # 기울기와의 결합 오차는 작다


def test_observation_must_be_in_base_frame():
    observation = _tag(12.0)
    observation = ObjectObservation(
        object_id='tag_6', frame_id='d435_link', stamp_ns=1, received_at_ns=1,
        position=observation.position, orientation_xyzw=observation.orientation_xyzw, confidence=1.0,
    )
    with pytest.raises(ValueError, match='base'):
        _step().measure(observation)


# ---------------------------------------------------------------------------
# 원호: 지금(더 열린) 문 자세에 맞춘 회전량 + TCP -> 경첩 방향
# ---------------------------------------------------------------------------
@pytest.mark.parametrize('open_deg', [80.0, 90.0, 107.0, 120.0])
def test_close_arc_returns_the_handle_to_the_closed_position(open_deg):
    step = _step()
    closed_tcp = (0.0, 0.0)
    hinge = (RADIUS * math.cos(math.radians(step.closed_center_direction_deg)),
             RADIUS * math.sin(math.radians(step.closed_center_direction_deg)))
    # 열기 = 경첩 중심 시계 방향 open_deg. 그만큼 열린 지금 TCP 위치
    open_tcp = _rotate(closed_tcp, hinge, -open_deg)
    path = step.path_command(open_deg)
    assert path.kind is CommandKind.LINEAR_PATH_STREAM_RELATIVE
    assert path.group == 'right_arm'
    # 경유점은 지금 TCP 기준. 모두 경첩에서 반지름 위, 마지막은 닫힘 위치
    for waypoint in path.waypoints:
        point = (open_tcp[0] + waypoint[0], open_tcp[1] + waypoint[1])
        assert math.dist(point, hinge) == pytest.approx(RADIUS, abs=1e-9)
        assert waypoint[2:] == (0.0, 0.0, 0.0, 0.0)
    end = path.waypoints[-1]
    assert (open_tcp[0] + end[0], open_tcp[1] + end[1]) == pytest.approx(closed_tcp, abs=1e-9)
    # TCP -> 경첩 방향도 지금 개방각에서 계산된다 (90° 고정 아님)
    direction = math.degrees(math.atan2(hinge[1] - open_tcp[1], hinge[0] - open_tcp[0])) % 360.0
    assert step.center_direction_deg(open_deg) == pytest.approx(direction, abs=1e-9)
    # 시간은 개방각에 비례 (90° = 10 s)
    assert path.minimum_time == pytest.approx(10.0 * open_deg / 90.0)


def test_close_arc_is_not_the_reversed_open_arc_when_door_opened_further():
    step = _step()
    nominal = step.path_command(90.0).waypoints
    further = step.path_command(120.0).waypoints
    # 더 열린 문은 시작 위치(경첩 방향)도 다르다: 첫 구간 방향이 30° 돌아가 있다
    first_nominal = math.degrees(math.atan2(nominal[0][1], nominal[0][0]))
    first_further = math.degrees(math.atan2(further[0][1], further[0][0]))
    assert (first_nominal - first_further) % 360.0 == pytest.approx(30.0, abs=1e-6)


# ---------------------------------------------------------------------------
# runner: 손잡이 접근 때 본 close 태그로 측정 -> 범위 밖이면 잡기 전에 멈춤 -> 잡은 뒤 바로 닫기
# ---------------------------------------------------------------------------
GEOMETRY = dict(
    radius_m=RADIUS, closed_center_direction_deg=_closed_center_direction(), wall_yaw_deg=WALL_YAW,
    reference_open_deg=90.0, reference_pitch_deg=12.0, pitch_sign=-1,
    min_close_deg=80.0, max_close_deg=120.0, max_tilt_deg=20.0,
    path_motion=(10.0, 0.05, 0.3), detection_timeout_sec=1.0,
)


def _runner(observation):
    node, backend, camera = FakeNode(), FakeBackend(), FakeCamera()
    camera.observation = observation
    messages, results = [], []
    runner = PlannerTaskRunner(
        node, backend, cameras={'d435': camera},
        on_status=messages.append, on_finished=results.append, clock=lambda: backend.now,
    )
    return runner, backend, camera, messages, results


def _grasp_and_close_task():
    """task.grasp_and_close_door 와 같은 순서: 손 이동(태그 관측) -> 측정 -> 잡기 -> 닫기."""
    task = Task('grasp_and_close')
    task.camera_linear_absolute('right_arm', 'tag_6', (1.0, 0.1, 0.3, 0.5), camera_source='d435')
    task.door_close_arc('right_arm', 'tag_6', stage='measure', reuse_previous_observation=True, **GEOMETRY)
    task.close_gripper('right')
    task.door_close_arc('right_arm', 'tag_6', stage='close', **GEOMETRY)
    return task.build()


def _drive(runner, backend, ticks=12):
    for _ in range(ticks):
        if not runner.active:
            return
        backend.stream_enabled = bool(backend.stream_requests and backend.stream_requests[-1])
        runner.tick()


def test_grasp_then_close_reuses_hand_approach_observation():
    runner, backend, camera, messages, results = _runner(_tag(-8.0))   # 110° 열림
    backend.cartesian = {'right_arm': (0.45, -0.32, 1.05, 0.0, 90.0, 0.0)}   # 손잡이를 잡은 TCP
    runner.start(_grasp_and_close_task())
    _drive(runner, backend)
    assert results[-1].status is TaskRunStatus.SUCCEEDED
    assert camera.marker_calls == 1          # 손 이동 때 한 번만 찍는다 (잡은 뒤 다시 보지 않음)
    kinds = [c.kind for c in backend.commands]
    assert kinds == [
        CommandKind.LINEAR_ABSOLUTE, CommandKind.GRIPPER_CLOSE, CommandKind.LINEAR_PATH_STREAM_ABSOLUTE,
    ]
    # backend 에는 지금 TCP 기준 절대 경로로 보낸다 (상대 경로는 backend 가 거부)
    path = backend.commands[-1]
    assert path.kind is CommandKind.LINEAR_PATH_STREAM_ABSOLUTE
    start = backend.cartesian['right_arm']
    expected = [tuple(a + b for a, b in zip(start, w)) for w in _step().path_command(110.0).waypoints]
    assert [tuple(w) for w in path.waypoints] == pytest.approx(expected)
    assert any('reused hand-approach observation' in m and 'door open 110.00 deg' in m for m in messages)


@pytest.mark.parametrize('observation', [_tag(-25.0), _tag(40.0), _tag(12.0, tilt_deg=40.0)])
def test_out_of_range_or_invalid_stops_before_grasping(observation):
    runner, backend, _, _, results = _runner(observation)
    runner.start(_grasp_and_close_task())
    _drive(runner, backend)
    assert results[-1].status is TaskRunStatus.FAILED
    # 손잡이로 손만 옮기고, 잡지도 닫지도 않는다
    assert [c.kind for c in backend.commands] == [CommandKind.LINEAR_ABSOLUTE]


def test_close_without_measure_is_refused():
    runner, backend, _, _, results = _runner(_tag(12.0))
    task = Task('close-only').door_close_arc('right_arm', 'tag_6', stage='close', **GEOMETRY).build()
    runner.start(task)
    _drive(runner, backend)
    assert backend.commands == []
    assert results[-1].status is TaskRunStatus.FAILED
    assert 'measure' in results[-1].message


def test_measure_reuse_requires_an_earlier_observation_of_the_tag():
    runner, backend, _, _, results = _runner(_tag(12.0))
    task = Task('measure-only').door_close_arc(
        'right_arm', 'tag_6', stage='measure', reuse_previous_observation=True, **GEOMETRY,
    ).build()
    runner.start(task)
    _drive(runner, backend)
    assert results[-1].status is TaskRunStatus.FAILED
    assert backend.commands == []


def test_check_measures_a_new_frame_without_motion():
    runner, backend, camera, messages, results = _runner(_tag(2.0))
    task = Task('check').door_close_arc('right_arm', 'tag_6', stage='measure', **GEOMETRY).build()
    runner.start(task)
    _drive(runner, backend)
    assert results[-1].status is TaskRunStatus.SUCCEEDED
    assert camera.marker_calls == 1
    assert backend.commands == []
    assert any('new observation' in m and 'door open 100.00 deg' in m for m in messages)


def test_check_without_detection_fails():
    runner, backend, _, _, results = _runner(None)
    task = Task('check').door_close_arc('right_arm', 'tag_6', stage='measure', **GEOMETRY).build()
    runner.start(task)
    runner.tick()
    backend.now += 2.0
    _drive(runner, backend)
    assert results[-1].status is TaskRunStatus.FAILED
    assert 'timed out' in results[-1].message


# ---------------------------------------------------------------------------
# close_offset_deg: 계산된 개방각에서 offset 만큼 덜 닫는다
# ---------------------------------------------------------------------------
def test_close_offset_reduces_sweep_but_keeps_the_real_start_pose():
    step = _step(close_offset_deg=6.0)
    open_deg = 100.0
    hinge = (RADIUS * math.cos(math.radians(step.closed_center_direction_deg)),
             RADIUS * math.sin(math.radians(step.closed_center_direction_deg)))
    open_tcp = _rotate((0.0, 0.0), hinge, -open_deg)            # 실제 100° 열린 손잡이
    path = step.path_command(open_deg)
    assert step.sweep_deg(open_deg) == pytest.approx(94.0)       # 100 - 6
    # 시작 원호 중심은 실제 개방각(100°) 기준 -> 같은 경첩을 돈다
    assert step.center_direction_deg(open_deg) == pytest.approx(_step().center_direction_deg(open_deg))
    for waypoint in path.waypoints:
        point = (open_tcp[0] + waypoint[0], open_tcp[1] + waypoint[1])
        assert math.dist(point, hinge) == pytest.approx(RADIUS, abs=1e-9)
    # 끝: 완전히 닫힌 위치에서 6° 덜 간 곳 (= 6° 열린 문 자세)
    end = path.waypoints[-1]
    expected_end = _rotate((0.0, 0.0), hinge, -6.0)
    assert (open_tcp[0] + end[0], open_tcp[1] + end[1]) == pytest.approx(expected_end, abs=1e-9)
    assert path.minimum_time == pytest.approx(10.0 * 94.0 / 90.0)


def test_close_offset_larger_than_opening_is_refused():
    with pytest.raises(ValueError, match='sweep'):
        _step(close_offset_deg=101.0).measure(_tag(12.0))      # 90° 열림 - 101 < 0


def test_close_offset_comes_from_yaml(tmp_path, monkeypatch):
    from rby1_planner import task as task_source
    from rby1_planner import task_commands
    import yaml
    real = task_commands.__file__
    data = yaml.safe_load(
        open(__import__('pathlib').Path(real).resolve().parents[1] / 'config' / 'settings.yaml').read()
    )
    data['stations']['ZS']['work']['door']['close']['angle_from_tag']['close_offset_deg'] = 6.0
    (tmp_path / 'package.xml').write_text('<package/>', encoding='utf-8')
    (tmp_path / 'config').mkdir()
    (tmp_path / 'config' / 'settings.yaml').write_text(yaml.safe_dump(data), encoding='utf-8')
    monkeypatch.setattr(task_commands, '__file__', str(tmp_path / 'rby1_planner' / 'task_commands.py'))
    steps = [c for c in task_source.grasp_and_close_door('ZS').commands if isinstance(c, DoorCloseArcStep)]
    assert [s.close_offset_deg for s in steps] == [6.0, 6.0]
