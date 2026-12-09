import importlib.util
from pathlib import Path

import pytest


def _load_launch_module():
    path = Path(__file__).resolve().parents[1] / 'launch/web_host.launch.py'
    spec = importlib.util.spec_from_file_location('workbench_web_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _eval_args(context, node):
    raw_args = getattr(node, '_Node__arguments') or []
    out = []
    for arg in raw_args:
        if isinstance(arg, str):
            out.append(arg)
        elif isinstance(arg, (list, tuple)):
            out.append(''.join(part if isinstance(part, str) else part.perform(context) for part in arg))
        else:
            out.append(arg.perform(context))
    return out


def test_workbench_launch_starts_only_bff_server():
    pytest.importorskip('launch')
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument

    module = _load_launch_module()
    declared = {
        entity.name
        for entity in module.generate_launch_description().entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    assert 'backend' not in declared
    assert 'rosbridge_port' not in declared

    context = LaunchContext()
    context.launch_configurations.update(
        host='0.0.0.0', pin='',
        control_mode='bench', robot_model='fixture',
        model_dir='', web_port='8080',
    )
    nodes = module.web_nodes(context)
    assert [n.node_executable for n in nodes] == ['bff_server']
    args = _eval_args(context, nodes[0])
    assert '--host' in args and args[args.index('--host') + 1] == '0.0.0.0'
    assert '--port' in args and args[args.index('--port') + 1] == '8080'
    assert '--control-mode' in args and args[args.index('--control-mode') + 1] == 'bench'
    assert '--robot-model' in args and args[args.index('--robot-model') + 1] == 'fixture'
    assert '--model-url-prefix' in args and args[args.index('--model-url-prefix') + 1] == '/robot_sim'
    assert '--pin' not in args

    context.launch_configurations.update(control_mode='readonly', pin='1234')
    readonly_nodes = module.web_nodes(context)
    assert [n.node_executable for n in readonly_nodes] == ['bff_server']
    readonly_args = _eval_args(context, readonly_nodes[0])
    assert readonly_args[readonly_args.index('--control-mode') + 1] == 'readonly'
    assert '--pin' in readonly_args and readonly_args[readonly_args.index('--pin') + 1] == '1234'

    context.launch_configurations['control_mode'] = 'invalid'
    with pytest.raises(ValueError, match='control_mode'):
        module.web_nodes(context)
