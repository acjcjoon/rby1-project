"""문/스위치 장비 값이 settings.yaml stations 에서 읽히는지 (로봇/ROS 없음)."""
import copy
import math
from pathlib import Path

import pytest
import yaml

from rby1_planner import task as task_source
from rby1_planner import task_commands
from rby1_planner.task_commands import CameraLinearAbsoluteStep, CameraMoveToTagStep

REAL_SETTINGS = Path(task_commands.__file__).resolve().parents[1] / 'config' / 'settings.yaml'


@pytest.fixture
def settings(tmp_path, monkeypatch):
    """실제 settings.yaml 을 임시 패키지로 복사해 두고, write(dict) 로 바꿔 쓴다."""
    (tmp_path / 'package.xml').write_text('<package/>', encoding='utf-8')
    (tmp_path / 'config').mkdir()
    path = tmp_path / 'config' / 'settings.yaml'
    data = yaml.safe_load(REAL_SETTINGS.read_text(encoding='utf-8'))
    monkeypatch.setattr(
        task_commands, '__file__', str(tmp_path / 'rby1_planner' / 'task_commands.py'),
    )

    class Settings:
        def __init__(self):
            self.data = copy.deepcopy(data)
            self.write()

        @property
        def zs(self):
            return self.data['stations']['ZS']

        def write(self):
            path.write_text(yaml.safe_dump(self.data), encoding='utf-8')

    return Settings()


def test_real_settings_load():
    stations = task_commands._load_move_locations()
    assert list(stations)[:3] == ['LH1', 'LH2', 'ZS']
    assert task_commands._load_location_tag_id('ZS') == 'tag_2'
    assert task_commands._move_location(stations, 'ZS.work')[:2] == (0.0, 0.0)


@pytest.mark.parametrize('action', ['open', 'close'])
def test_door_alignment_and_hand_target_come_from_yaml(settings, action):
    target = settings.zs['work']['door'][action]
    target.update(tag='tag_11', base_align_xy=[0.5, -0.2], ee_offset_tag=[0.01, 0.07, 0.03])
    settings.write()

    (align,) = task_source.align_base_to_door('ZS', action).commands
    assert isinstance(align, CameraMoveToTagStep)
    assert align.object_id == 'tag_11'
    assert (align.desired_tag_x, align.desired_tag_y) == (0.5, -0.2)

    (hand,) = task_source.move_hand_to_door_handle('ZS', action).commands
    assert isinstance(hand, CameraLinearAbsoluteStep)
    assert hand.object_id == 'tag_11'
    # 태그 축 값을 그대로 쓴다
    assert hand.object_to_end_effector_position == pytest.approx((0.01, 0.07, 0.03))


def test_switch_press_and_retreat_come_from_yaml(settings):
    settings.zs['work']['switch'].update(
        tag='tag_12', button_offset_in_tag=[0.01, -0.02],
        approach_standoff_m=0.1, press_depth_m=0.03,
    )
    settings.write()

    commands = task_source.push_switch('ZS').commands
    approach, press, retreat = [c for c in commands if isinstance(c, CameraLinearAbsoluteStep)]
    assert approach.object_id == press.object_id == retreat.object_id == 'tag_12'
    # 접근 -> 누름(태그 z 로 press_depth_m 만큼 벽 쪽) -> 후퇴, 모두 태그 기준
    assert approach.object_to_end_effector_position == pytest.approx((0.01, -0.02, 0.1))
    assert press.object_to_end_effector_position == pytest.approx((0.01, -0.02, 0.07))
    assert retreat.object_to_end_effector_position == pytest.approx((0.01, -0.02, 0.1))
    assert [c.reuse_previous_observation for c in (approach, press, retreat)] == [False, True, True]
    # base 좌표 직선 이동은 쓰지 않는다
    assert not [c for c in commands if str(getattr(c, 'kind', '')).endswith('LINEAR_RELATIVE')]


def test_door_arc_uses_hinge_geometry(settings):
    # 벽 좌표: 경첩 -> 손잡이가 벽에서 로봇 쪽으로 0.2 m (wall_yaw_deg 90 = 벽이 base +y)
    settings.zs['work']['door'].update(open_arc_radius_m=0.2, close_arc_radius_m=0.2, arc_start_angle_deg=90.0, swing_deg=60.0)
    settings.zs['work']['door']['close']['angle_from_tag']['close_offset_deg'] = 0.0   # 회전량 = 개방각
    settings.zs['work']['wall_yaw_deg'] = 90.0
    settings.write()

    (opening,) = task_source.door_open_stream('ZS').commands
    closing = next(
        c for c in task_source.grasp_and_close_door('ZS').commands
        if isinstance(c, task_commands.DoorCloseArcStep) and c.stage == 'close'
    )
    # 손잡이 -> 경첩 방향 = atan2(0.2, 0) = 90°, 반지름 0.2, 60° 만큼
    assert opening.waypoints == tuple(task_commands.arc_waypoints(0.2, 90.0, 60.0, 2.0, clockwise=True))
    # 닫기는 실행 시점 개방각 θ 로 만든다: TCP -> 경첩 방향 = 닫힘 방향(90°) - θ, θ 만큼 반시계
    assert isinstance(closing, task_commands.DoorCloseArcStep)
    assert closing.radius_m == pytest.approx(0.2)
    assert closing.closed_center_direction_deg == pytest.approx(90.0)
    assert closing.path_command(100.0).waypoints == tuple(
        task_commands.arc_waypoints(0.2, 350.0, 100.0, 2.0, clockwise=False)
    )
    end = opening.waypoints[-1]
    assert math.hypot(end[0], end[1]) == pytest.approx(2 * 0.2 * math.sin(math.radians(30.0)))


def test_wall_yaw_rotates_hand_moves_and_door_arc(settings):
    # 벽이 base 정면(+x)에 있는 배치: 벽 좌표 z(벽 -> 로봇) = base -x, x(벽 따라) = base -y
    settings.zs['work']['wall_yaw_deg'] = 0.0
    settings.zs['work']['door'].update(open_arc_radius_m=0.2, close_arc_radius_m=0.2, arc_start_angle_deg=90.0, swing_deg=60.0)
    settings.write()

    moves = [
        c.values[:3] for c in task_source.move_hand_from_door_to_switch('ZS').commands
        if str(getattr(c, 'kind', '')).endswith('LINEAR_RELATIVE')
    ]
    assert moves == [pytest.approx((-0.056, 0.0, 0.0)), pytest.approx((0.0, -0.15, 0.0))]
    release = task_source.close_door('ZS').commands[-1]
    assert release.values[:3] == pytest.approx((-0.10, 0.0, 0.0))
    (opening,) = task_source.door_open_stream('ZS').commands
    # 손잡이 -> 경첩 방향 = 벽 쪽(+x) = 0°
    assert opening.waypoints == tuple(task_commands.arc_waypoints(0.2, 0.0, 60.0, 2.0, clockwise=True))


def test_current_layout_keeps_measured_base_moves(settings):
    # 지금 배치(wall_yaw_deg 90)에서는 예전 base 좌표 측정값과 같다
    moves = [
        c.values[:3] for c in task_source.move_hand_from_door_to_switch('ZS').commands
        if str(getattr(c, 'kind', '')).endswith('LINEAR_RELATIVE')
    ]
    assert moves == [(0.0, -0.056, 0.0), (0.15, 0.0, 0.0)]
    close = [
        (c.group, c.values[:3]) for c in task_source.close_door('ZS').commands
        if str(getattr(c, 'kind', '')).endswith('LINEAR_RELATIVE')
    ]
    # 먼저 허리(search_pose 허리) + 왼팔(initial left) 을 한 관절 스텝으로, 그다음 손을 뺀다
    first = task_source.close_door('ZS').commands[0]
    targets = dict(first.joint_targets)
    assert set(targets) == {'torso', 'left_arm'}
    assert targets['left_arm'] == task_source.GRIP_INIT_LEFT_ARM
    assert targets['torso'] == (*task_source.SEARCH_TORSO_HEIGHT, 89.999565)
    assert [values for group, values in close] == [
        (0.0, -0.18, 0.0), (-0.15, 0.0, 0.0), (0.0, -0.10, 0.0),
    ]
    assert {group for group, _ in close} == {'right_arm'}


def test_head_pitch_comes_from_place(settings):
    settings.zs['points']['place']['head_pitch_deg'] = 40.0
    settings.write()
    work = task_commands._load_point_head_pitch('ZS.work')
    heads = [
        c for c in task_source.place_at_station('ZS').commands
        if getattr(c, 'group', None) == 'head'
    ]
    assert {c.kind.value for c in heads} == {'joint_absolute'}
    pitches = [c.values[1] for c in heads]
    move = task_commands._load_move_head_pitch_deg()
    # 문 작업(work) -> 경유 이동(move) -> 놓기(절대값 40) -> 복귀 이동(move) -> 문 닫기(work)
    assert pitches == [work, move, 40.0, move, work]


@pytest.mark.parametrize('change, message', [
    (lambda zs: zs['work']['door'].pop('close'), 'door'),
    (lambda zs: zs['work']['door'].update(swing_deg='90'), 'swing_deg'),
    (lambda zs: zs['work']['door']['open'].update(base_align_xy=[0.6]), 'base_align_xy'),
    (lambda zs: zs['work']['door']['close'].update(tag='door'), 'tag'),
    (lambda zs: zs['work']['switch'].update(press_depth_m=0.0), 'press_depth_m'),
    (lambda zs: zs['work'].pop('wall_yaw_deg'), 'wall_yaw_deg'),
    (lambda zs: zs['work']['door'].update(open_arc_radius_m=0.0), 'open_arc_radius_m'),
    (lambda zs: zs['work']['door'].pop('close_arc_radius_m'), 'close_arc_radius_m'),
    (lambda zs: zs['work']['door'].update(arc_radius_m=0.23), 'moved'),     # 예전 이름은 거부
    (lambda zs: zs['work']['door'].pop('arc_start_angle_deg'), 'arc_start_angle_deg'),
    (lambda zs: zs['work']['door'].update(hinge_to_handle_wall=[0.2, 0.0, 0.0]), 'hinge_to_handle_wall'),
    (lambda zs: zs['work']['switch'].update(tag='tag_2'), 'tag_2'),          # place 태그와 중복
    (lambda zs: zs['work']['door']['close'].update(tag='tag_6'), 'tag_6'),   # open 태그와 중복
    (lambda zs: zs.update(route=['work', 'via']), 'route'),          # place 로 끝나지 않음
    (lambda zs: zs['points']['place'].update(head_pitch_deg=None), 'head_pitch_deg'),
    (lambda zs: zs['points']['via'].update(head_pitch_deg='2'), 'head_pitch_deg'),
    (lambda zs: zs['place'].update(head_pitch_deg=47), 'head_pitch_deg'),     # 예전 위치는 거부
    (lambda zs: zs['place']['grip_pose'].update(left_arm=[0.0] * 6), 'grip_pose'),
    (lambda zs: zs['place']['grip_pose'].update(torso=[0.0] * 6), 'grip_pose'),
    (lambda zs: zs['place'].update(gripper_open=0.0), 'gripper_open'),
    (lambda zs: zs['work']['door']['close'].pop('angle_from_tag'), 'angle_from_tag'),
    (lambda zs: zs['work']['door']['close']['angle_from_tag'].update(pitch_sign=0), 'pitch_sign'),
    (lambda zs: zs['work']['door']['close']['angle_from_tag'].update(close_range_deg=[120, 80]), 'close_range_deg'),
    (lambda zs: zs['work']['door']['close']['angle_from_tag'].update(max_tilt_deg=0), 'max_tilt_deg'),
    (lambda zs: zs['place'].update(gripper_open=1.5), 'gripper_open'),
])
def test_bad_door_switch_settings_fail_on_reload(settings, change, message):
    change(settings.zs)
    settings.write()
    with pytest.raises(ValueError, match=message):
        task_source.open_door('ZS')


def _grip_left_arms(task_definition):
    """object_gripping_initial_pose 계열 스텝의 왼팔 목표 (나온 순서대로)."""
    lefts = []
    for c in task_definition.commands:
        if getattr(getattr(c, 'kind', None), 'value', None) != 'joint_absolute_multi':
            continue
        targets = dict(c.joint_targets)
        if 'left_arm' in targets:
            lefts.append(tuple(targets['left_arm']))
    return lefts


@pytest.mark.parametrize('action', ['pick', 'place'])
def test_zs_grip_pose_used_entering_place_and_after_pick_place(settings, action):
    high = tuple(settings.zs['place']['grip_pose']['left_arm'])
    default = task_source.GRIP_INIT_LEFT_ARM
    visit = task_source.pick_at_station('ZS') if action == 'pick' else task_source.place_at_station('ZS')
    lefts = _grip_left_arms(visit)
    # place 지점 진입 -> 집기/놓기 뒤 = ZS 자세 (연속), 그 사이에 기본 왼팔 자세가 끼지 않는다
    i = lefts.index(high)
    assert lefts[i:i + 2] == [high, high]
    assert lefts.count(high) == 2
    assert default not in lefts[i:i + 2]


def test_zs_route_keeps_torso_height_and_only_turns_yaw(settings):
    commands = task_source.place_at_station('ZS').commands
    torso_relative = [
        c.values for c in commands
        if getattr(c, 'group', None) == 'torso' and c.kind.value == 'joint_relative'
    ]
    # via(fixed, 허리 left) -> place(front): 높이 그대로, yaw 만 -90
    assert torso_relative == [(0.0, 0.0, 0.0, 0.0, 0.0, -90.0)]


def _left_gripper_steps(task_definition):
    return [
        (c.kind.value, c.values) for c in task_definition.commands
        if getattr(c, 'group', None) == 'left'
        and c.kind.value in ('gripper_open', 'gripper_set')
    ]


@pytest.mark.parametrize('action', ['pick', 'place'])
def test_zs_opens_left_gripper_partially(settings, action):
    visit = task_source.pick_at_station('ZS') if action == 'pick' else task_source.place_at_station('ZS')
    close_ratio = round(1.0 - settings.zs['place']['gripper_open'], 6)   # 열림 0.7 -> 닫힘 0.3
    assert _left_gripper_steps(visit) == [('gripper_set', (close_ratio,))]


def test_plain_station_opens_gripper_fully(settings):
    assert _left_gripper_steps(task_source.place_at_station('LH2')) == [('gripper_open', ())]


def test_plain_station_keeps_default_grip_pose(settings):
    assert _grip_left_arms(task_source.place_at_station('LH2')) == [task_source.GRIP_INIT_LEFT_ARM]


def test_open_and_close_arcs_use_their_own_radius(settings):
    settings.zs['work']['door'].update(open_arc_radius_m=0.25, close_arc_radius_m=0.21)
    settings.write()
    (opening,) = task_source.door_open_stream('ZS').commands
    closing = [
        c for c in task_source.grasp_and_close_door('ZS').commands
        if isinstance(c, task_commands.DoorCloseArcStep)
    ]
    first = opening.waypoints[-1]
    # 열기 끝점까지 현 길이 = 2 r sin(swing/2), r = 0.25
    swing = settings.zs['work']['door']['swing_deg']
    assert math.hypot(first[0], first[1]) == pytest.approx(2 * 0.25 * math.sin(math.radians(swing / 2)))
    assert {c.radius_m for c in closing} == {0.21}
    # 닫힘 방향(경첩 방향)은 반지름과 무관하게 arc_start_angle_deg 로 같다
    _, open_dir, _ = task_source._door_arc('ZS', 'open')
    assert [c.closed_center_direction_deg for c in closing] == pytest.approx([open_dir, open_dir])


def test_close_door_uses_measured_angle_from_yaml(settings):
    settings.zs['work']['door']['close']['angle_from_tag'].update(
        reference_pitch_deg=10.0, close_range_deg=[85.0, 115.0],
    )
    settings.write()
    commands = task_source.close_door('ZS').commands
    tag = settings.zs['work']['door']['close']['tag']
    # 손잡이로 손 이동(태그 관측) -> 측정(관측 재사용) -> 잡기 -> 닫기
    hand = [i for i, c in enumerate(commands)
            if isinstance(c, task_commands.CameraLinearAbsoluteStep) and c.object_id == tag]
    # 손잡이로: z 먼저 (태그 관측) -> 같은 관측으로 나머지
    assert [commands[i].z_only for i in hand] == [True, False]
    assert commands[hand[1]].reuse_previous_observation
    measure, grip, close = commands[hand[-1] + 1:hand[-1] + 4]
    assert measure.stage == 'measure' and measure.reuse_previous_observation
    assert grip.kind.value == 'gripper_close'
    assert close.stage == 'close' and not close.reuse_previous_observation
    for step in (measure, close):
        assert step.object_id == tag and step.camera_source == 'd435'
        assert (step.reference_open_deg, step.reference_pitch_deg, step.pitch_sign) == (90.0, 10.0, -1.0)
        assert (step.min_close_deg, step.max_close_deg) == (85.0, 115.0)


def test_disabled_or_unknown_station_is_rejected(settings):
    settings.zs['enabled'] = False
    settings.write()
    with pytest.raises(ValueError, match='disabled'):
        task_source.push_switch('ZS')
    with pytest.raises(ValueError, match='Unknown location'):
        task_source.push_switch('NOPE')
    with pytest.raises(ValueError, match='station name'):
        task_source.push_switch('ZS.work')
