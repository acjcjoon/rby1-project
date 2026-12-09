"""장비별 파지 준비 자세 (yaml place.grip_pose / 묶음 grip_pose) — 로봇/ROS 없음."""
import copy
from pathlib import Path

import pytest
import yaml

from rby1_planner import task as task_source
from rby1_planner import task_commands

REAL_SETTINGS = Path(task_commands.__file__).resolve().parents[1] / 'config' / 'settings.yaml'
HIGH = [0.04, 22.98, -46.11, 22.73, 0.06]


@pytest.fixture
def settings(tmp_path, monkeypatch):
    (tmp_path / 'package.xml').write_text('<package/>', encoding='utf-8')
    (tmp_path / 'config').mkdir()
    path = tmp_path / 'config' / 'settings.yaml'
    data = yaml.safe_load(REAL_SETTINGS.read_text(encoding='utf-8'))
    monkeypatch.setattr(task_commands, '__file__', str(tmp_path / 'rby1_planner' / 'task_commands.py'))

    class Settings:
        def __init__(self):
            self.data = copy.deepcopy(data)
            self.write()

        def write(self):
            path.write_text(yaml.safe_dump(self.data), encoding='utf-8')

    return Settings()


def _torso_targets(definition):
    return [
        dict(c.joint_targets)['torso'] for c in definition.commands
        if getattr(getattr(c, 'kind', None), 'value', None) == 'joint_absolute_multi'
        and 'torso' in dict(c.joint_targets)
    ]


def test_station_pose_takes_side_and_torso_height_from_yaml(settings):
    settings.data['stations']['LH1']['grip_pose']['torso_height'] = HIGH
    settings.write()
    (pose,) = task_source.object_gripping_initial_pose(station='LH1_1').commands
    targets = dict(pose.joint_targets)
    assert targets['torso'] == pytest.approx((*HIGH, 0.0))          # LH1 side front -> yaw 0
    assert targets['left_arm'] == task_source.GRIP_INIT_LEFT_ARM    # grip_pose 에 팔이 없으면 기본


def test_lh1_height_changes_only_lh1(settings):
    settings.data['stations']['LH1']['grip_pose']['torso_height'] = HIGH
    settings.write()
    default = tuple(task_source.GRIP_TORSO_HEIGHT)
    # LH1 -> LH2: LH1 시작 자세 = LH1 높이, LH2 로 돌 때 = 기본 높이
    lh1, lh2 = _torso_targets(task_source.transfer('LH1_1', 'LH2'))
    assert lh1 == pytest.approx((*HIGH, 0.0))
    assert lh2 == pytest.approx((*default, -90.0))
    # LH2 -> LH1: LH1 로 돌아 들어갈 때 LH1 높이
    lh2, lh1 = _torso_targets(task_source.transfer('LH2', 'LH1_1'))
    assert lh2 == pytest.approx((*default, -90.0))
    assert lh1 == pytest.approx((*HIGH, 0.0))
    # 모든 slot 이 묶음 값을 물려받는다
    for slot in ('LH1_1', 'LH1_2'):
        assert _torso_targets(task_source.align_at_station(slot))[0] == pytest.approx((*HIGH, 0.0))
    # LH2 단독 / 기본 자세는 그대로
    assert _torso_targets(task_source.align_at_station('LH2'))[0] == pytest.approx((*default, -90.0))
    assert _torso_targets(task_source.object_gripping_initial_pose('front'))[0] == pytest.approx((*default, 0.0))


def test_arms_only_keeps_torso(settings):
    (pose,) = task_source.object_gripping_initial_pose(station='ZS', arms_only=True).commands
    assert set(dict(pose.joint_targets)) == {'right_arm', 'left_arm'}


def test_slot_grip_pose_overrides_group(settings):
    lh1 = settings.data['stations']['LH1']
    lh1['grip_pose']['torso_height'] = HIGH
    lh1['slots'][2]['place']['grip_pose'] = {'torso_height': [0.0, 30.0, -60.0, 30.0, 0.0]}
    settings.write()
    assert _torso_targets(task_source.align_at_station('LH1_1'))[0] == pytest.approx((*HIGH, 0.0))
    assert _torso_targets(task_source.align_at_station('LH1_2'))[0] == pytest.approx((0.0, 30.0, -60.0, 30.0, 0.0, 0.0))


@pytest.mark.parametrize('change, message', [
    (lambda s: s['LH1']['grip_pose'].update(torso_height=[0.0] * 6), 'torso_height'),
    (lambda s: s['LH1']['grip_pose'].update(torso=[0.0] * 5), 'grip_pose'),
    (lambda s: s['LH1'].update(kind='plain'), 'slots and grip_pose'),
])
def test_bad_grip_pose_fails_on_reload(settings, change, message):
    change(settings.data['stations'])
    settings.write()
    with pytest.raises(ValueError, match=message):
        task_source.align_at_station('LH1_1')


def _torso_steps(definition):
    steps = []
    for index, c in enumerate(definition.commands):
        if getattr(getattr(c, 'kind', None), 'value', None) == 'joint_absolute_multi':
            targets = dict(c.joint_targets)
            if 'torso' in targets:
                steps.append((index, targets['torso']))
    return steps


def test_transfer_from_another_station_does_not_pose_twice_in_place():
    """다른 장비에서 출발해 첫 이동에서 허리를 돌리면 시작 자세는 건너뛴다 (같은 자리 연속 2회 방지)."""
    commands = task_source.transfer('LH1_2', 'LH2', start='ZS').commands
    torso = _torso_steps(task_source.transfer('LH1_2', 'LH2', start='ZS'))
    first_index, first = torso[0]
    assert first[5] == 0.0                                  # 바로 LH1_2 (front) 로 돌며 시작
    assert type(commands[first_index + 1]).__name__ == 'MoveToStep'
    # 출발 장비에서 시작하면 (start 없음) 시작 자세는 그대로 있다
    (index, pose) = _torso_steps(task_source.transfer('LH1_1', 'LH2'))[0]
    assert index == 0 and pose[5] == 0.0


def test_turn_into_door_switch_work_uses_search_height():
    """ZS 작업 지점으로 들어가며 돌 때 search_pose 높이 -> 도착 후 search_pose 에서 허리가 안 움직인다."""
    torso = _torso_steps(task_source.transfer('LH1_1', 'ZS'))
    (_, turn), (_, search) = torso[1], torso[2]
    assert turn == pytest.approx((*task_source.SEARCH_TORSO_HEIGHT, 90.0))
    assert search[:5] == pytest.approx(turn[:5])


def test_transfer_demo_has_no_back_to_back_torso_poses():
    commands = task_source.transfer_demo().commands
    torso = _torso_steps(task_source.transfer_demo())
    for (i, a), (j, b) in zip(torso, torso[1:]):
        # 예외 (의도): 스위치 뒤 search_switch_pose -> 허리 3.1 cm 되돌리기 + 왼팔 initial (close_door 첫 스텝)
        if set(dict(commands[j].joint_targets)) == {'torso', 'left_arm'}:
            continue
        if j == i + 1:
            # 바로 이어지는 두 허리 스텝은 같은 목표여야 한다 (낮췄다 올리기, 돌렸다 다시 돌리기 금지)
            assert a == pytest.approx(b), (i, a, j, b)
