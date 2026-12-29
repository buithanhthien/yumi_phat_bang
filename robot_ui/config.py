"""Cấu hình robot dùng chung cho giao diện ROS 2 Jazzy."""
import json
import shlex
from pathlib import Path

UI_DIRECTORY = Path(__file__).resolve().parent
CONFIG_PATH = UI_DIRECTORY / 'robot_config.json'
SETTINGS = json.loads(CONFIG_PATH.read_text(encoding='utf-8'))


def _resolve_workspace():
    raw = SETTINGS.get('workspace', '..')
    candidate = Path(raw).expanduser()
    if not candidate.is_absolute():
        candidate = (UI_DIRECTORY / candidate).resolve()
    else:
        candidate = candidate.resolve()
    if not candidate.exists():
        return str(UI_DIRECTORY.parent.resolve())
    return str(candidate)


SOURCE_PATH = _resolve_workspace()
MAPS_DIRECTORY = Path(SETTINGS['maps_directory']).expanduser()
if not MAPS_DIRECTORY.is_absolute():
    MAPS_DIRECTORY = Path(SOURCE_PATH) / MAPS_DIRECTORY


def workspace_setup_error():
    ros_setup = Path(SETTINGS.get('ros_setup', '/opt/ros/jazzy/setup.bash'))
    if not ros_setup.is_file():
        return f'Chưa tìm thấy ROS 2 Jazzy ({ros_setup}).'
    setup = Path(SOURCE_PATH) / 'setup_yumi.bash'
    if not setup.is_file():
        return f'Không tìm thấy file cấu hình môi trường ({setup}).'
    local_setup = Path(SOURCE_PATH) / 'install' / 'local_setup.bash'
    if not local_setup.is_file():
        return (f'Workspace chưa được build (thiếu {local_setup}). '
                'Hãy chạy colcon build trước khi bật Nav2.')
    return None


def shell_source_workspace(command):
    setup = Path(SOURCE_PATH) / 'setup_yumi.bash'
    return (f'source {shlex.quote(str(setup))} && '
            f'cd {shlex.quote(SOURCE_PATH)} && {command}')


def robot_command(key, **values):
    default_params = str(Path(SOURCE_PATH) / 'src/yumi_robot_pkg/config/nav2_gostraight.yaml')
    params = {'workspace': SOURCE_PATH, 'params_file': default_params, **values}
    return SETTINGS[key].format(**{k: shlex.quote(str(v)) for k, v in params.items()})
