import numpy as np

from robot_transmission.coupled_limits import CoupledLimits


def test_motion_projection_keeps_a_valid_path_and_frame_speed():
    workspace = CoupledLimits({'pair': {
        'joints': ['a', 'b'], 'lower': [-.1, -.1], 'step': .1,
        'valid_rows': ['010', '111', '010'],
    }}, ['a', 'b'])
    limits = dict.fromkeys(['a', 'b'], (-.1, .1))
    previous = {'a': 0., 'b': 0.}
    requested = {'a': .09, 'b': .08}
    step = dict.fromkeys(['a', 'b'], .05)
    result = workspace.project_step(limits, previous, requested, step)
    workspace.validate(result)
    np.testing.assert_allclose([result['a'], result['b']], [.05, 0.])
    for name in previous:
        assert abs(result[name] - previous[name]) <= step[name]
    following = workspace.project_step(limits, result, {'a': 0., 'b': .08}, step)
    workspace.validate(following)
    # 帧间两轴会同时插值，须先收回 a，下一帧才能沿 b 移动。
    np.testing.assert_allclose([following['a'], following['b']], [0., 0.])
    for a in np.linspace(following['a'], result['a'], 11):
        for b in np.linspace(result['b'], following['b'], 11):
            workspace.validate({'a': a, 'b': b})
    next_frame = workspace.project_step(limits, following, {'a': 0., 'b': .08}, step)
    np.testing.assert_allclose([next_frame['a'], next_frame['b']], [0., .05])


def test_project_step_groups_filter_ignores_other_out_of_bounds_group():
    workspace = CoupledLimits({
        'g1': {'joints': ['a', 'b'], 'lower': [-.1, -.1], 'step': .1, 'valid_rows': ['010', '111', '010']},
        'g2': {'joints': ['c', 'd'], 'lower': [-.1, -.1], 'step': .1, 'valid_rows': ['010', '111', '010']},
    }, ['a', 'b', 'c', 'd'])
    limits = dict.fromkeys(['a', 'b', 'c', 'd'], (-.1, .1))
    previous = {'a': 0., 'b': 0., 'c': .09, 'd': .09}
    requested = {'a': .09, 'b': .08, 'c': .09, 'd': .09}
    step = dict.fromkeys(['a', 'b', 'c', 'd'], float('inf'))
    result = workspace.project_step(limits, previous, requested, step, groups=['g1'])
    workspace.validate(result, groups=['g1'])
    assert (result['c'], result['d']) == (.09, .09)


def test_out_of_grid_and_nonfinite_inputs_raise_value_error():
    import pytest
    workspace = CoupledLimits({'pair': {
        'joints': ['a', 'b'], 'lower': [-.1, -.1], 'step': .1,
        'valid_rows': ['010', '111', '010'],
    }}, ['a', 'b'])
    limits = dict.fromkeys(['a', 'b'], (-.1, .1))
    step = dict.fromkeys(['a', 'b'], .05)

    for bad_targets in (
        {'a': -.5, 'b': 0.},
        {'a': .5, 'b': 0.},
        {'a': 0., 'b': -.5},
        {'a': 0., 'b': .5},
        {'a': float('nan'), 'b': 0.},
        {'a': 0., 'b': float('inf')},
        {'a': float('-inf'), 'b': 0.},
    ):
        with pytest.raises(ValueError):
            workspace.active_limits(limits, bad_targets)
        with pytest.raises(ValueError):
            workspace.project_step(limits, bad_targets, {'a': 0., 'b': 0.}, step)

    for bad_requested in (
        {'a': float('nan'), 'b': 0.},
        {'a': 0., 'b': float('inf')},
    ):
        with pytest.raises(ValueError):
            workspace.project_step(limits, {'a': 0., 'b': 0.}, bad_requested, step)
