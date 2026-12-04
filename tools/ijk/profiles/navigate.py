"""Navigate profile: Autonomous Nav2 navigation on saved map without LLM."""

from pathlib import Path
from typing import Optional
import subprocess
import shlex
import tempfile
import yaml

from tools.ijk.config import IjkConfig
from tools.ijk.runner import Runner

REPO_DIR = Path(__file__).resolve().parents[3]
MAPS_DIR = REPO_DIR / "src" / "nav2" / "maps"


def sync_map_to_pi(runner: Runner, map_path: Path, ramp_profile: Optional[Path] = None) -> None:
    """Copy the current YAML and its referenced image; abort on any sync error."""
    if not runner.robot_ip or runner.local:
        return
    data = yaml.safe_load(map_path.read_text(encoding='utf-8'))
    image = (map_path.parent / data['image']).resolve()
    if not image.is_file():
        raise ValueError(f'Изображение карты не найдено: {image}')
    remote_maps = f"{runner.remote_ws}/src/nav2/maps/"
    result = runner.run_remote_ssh(f'mkdir -p {shlex.quote(remote_maps)}')
    if result.returncode:
        raise RuntimeError(f'Не удалось подготовить каталог карт на Pi: {result.stderr}')
    # Normalizing the image reference makes absolute local paths portable to Pi.
    with tempfile.TemporaryDirectory(prefix='ijk-map-sync-') as directory:
        normalized = Path(directory) / map_path.name
        data['image'] = image.name
        normalized.write_text(yaml.safe_dump(data), encoding='utf-8')
        files = [str(image), str(normalized)]
        if ramp_profile is not None:
            files.append(str(ramp_profile))
        command = ["scp", "-o", "BatchMode=yes", "-o", "ConnectTimeout=4", *files,
                   f"{runner.user}@{runner.robot_ip}:{shlex.quote(remote_maps)}"]
        result = subprocess.run(command, capture_output=True, text=True, timeout=30)
        if result.returncode:
            raise RuntimeError(f'Не удалось передать карту на Pi: {result.stderr}')


def release_preview_camera(runner: Runner) -> None:
    """Let Navigate own the D435 when a standalone preview camera is running."""
    result = runner.run_remote_ssh(
        'if tmux has-session -t =ijk-yolo-camera 2>/dev/null; then '
        'tmux send-keys -t =ijk-yolo-camera: C-c || exit 1; '
        'for i in 1 2 3 4 5 6 7 8 9 10; do '
        'tmux has-session -t =ijk-yolo-camera 2>/dev/null || exit 0; sleep 0.5; done; '
        'exit 1; fi', timeout=9)
    if result.returncode:
        raise RuntimeError('Не удалось освободить D435 для Navigate. ' + result.stderr.strip())


def camera_rviz_config(source: Path, destination: Path) -> Path:
    config = yaml.safe_load(source.read_text(encoding='utf-8'))
    for display in config['Visualization Manager']['Displays']:
        if display.get('Name') == 'QR Camera (Green Box)':
            display.update(Enabled=False, Value=False)
        elif display.get('Name') == 'RealSense Preview':
            display.update(Name='Камера Navigate · YOLO и QR', Enabled=True, Value=True)
            display['Topic']['Value'] = '/navigation/camera/image'
    destination.write_text(yaml.safe_dump(config, allow_unicode=True, sort_keys=False), encoding='utf-8')
    return destination


def run_navigate(
    runner: Runner,
    config: IjkConfig,
    map_name: Optional[str] = None,
    use_amcl: bool = False,
    mock: bool = False,
    record: bool = False,
    bag_name: Optional[str] = None,
    rviz: bool = True,
    terrain_3d: bool = False,
    surveyed_ramp: bool = False,
    ice: bool = False,
    ice_model: Optional[str] = None,
) -> None:
    if ice:
        if surveyed_ramp or map_name not in (None, 'ice', 'ice.yaml'):
            raise ValueError('Миссия ice требует карту ice без профиля пандуса')
        map_name, use_amcl, terrain_3d = 'ice.yaml', True, True
    prof = config.profiles.get("navigate")
    speed_limit = prof.max_linear_velocity if prof else 0.25
    color_profile_arg = config.color_profile_arg("navigate")
    enable_camera = config.hardware.camera_type == "realsense"
    depth_navigation = terrain_3d or (enable_camera and not (mock or runner.local))
    mounts = prof.sensor_mounts_file if prof else ""
    if depth_navigation:
        speed_limit = min(speed_limit, 0.20)
    if not mounts and config.profiles.get("mapping"):
        mounts = config.profiles["mapping"].sensor_mounts_file

    # Resolve map file
    selected_map = map_name or (prof.map if prof else "polygon_empty_4x4.yaml")
    map_file = Path(selected_map)
    if not map_file.is_file():
        if (MAPS_DIR / selected_map).is_file():
            map_file = MAPS_DIR / selected_map
        elif (MAPS_DIR / f"{selected_map}.yaml").is_file():
            map_file = MAPS_DIR / f"{selected_map}.yaml"
        else:
            raise ValueError(f"Карта не найдена: {selected_map}")
    ramp_profile = None
    if surveyed_ramp:
        ramp_profile = map_file.with_suffix('.ramp.json')
        if not ramp_profile.is_file():
            raise ValueError(f'Профиль пандуса для выбранной карты отсутствует: {ramp_profile.name}')
        if not use_amcl or not (enable_camera or mock or runner.local):
            raise ValueError('Для профиля пандуса нужны RealSense и локализация AMCL')
        depth_navigation = True
        speed_limit = min(speed_limit, 0.05)

    print(f"\n==================================================================")
    print(f"  IJKbot — Автономная навигация Nav2 [navigate]                    ")
    print(f"  Карта: {map_file.name}, Локализация: {'AMCL' if use_amcl else 'Чистая одометрия'}")
    print(f"  Макс. скорость: {speed_limit} м/с, ROS_DOMAIN_ID={runner.domain_id}")
    print(f"==================================================================")

    if record:
        runner.start_bag_recording(bag_name=bag_name)

    # Sync map to Pi
    if ramp_profile is None:
        sync_map_to_pi(runner, map_file)
    else:
        sync_map_to_pi(runner, map_file, ramp_profile)

    if depth_navigation:
        print("[navigate] 3D-препятствия D435 от 2.5 см, локальная сетка 2 см")
        command = [
            "ros2", "launch", "bringup", "navigation_depth.launch.py",
            color_profile_arg, f"use_amcl:={str(use_amcl).lower()}",
            f"max_linear_velocity:={speed_limit}",
            f"wheel_diameter:={config.hardware.wheel_diameter}",
            f"wheel_separation:={config.hardware.wheel_separation}",
            f"lidar_serial_port:={config.hardware.lidar_port}",
            f"lidar_serial_baudrate:={config.hardware.lidar_baudrate}",
            f"motors_serial_port:={config.hardware.motors_port}",
        ]
        if ice:
            command.append("ice_mission:=true")
            if ice_model:
                command.append(f"ice_model_path:={ice_model}")
        if mounts:
            command.append(f"sensor_mounts_file:={mounts}")
        if ramp_profile is not None:
            ramp_path = ramp_profile.resolve() if (mock or runner.local) else (
                f'{runner.remote_ws}/src/nav2/maps/{ramp_profile.name}')
            print('[navigate] Профиль пандуса. Задайте начальную позу AMCL на ровном подходе.')
            command.append(f'ramp_profile:={ramp_path}')
        if mock or runner.local:
            runner.run_local_process(command + [f"map:={map_file}", "mock_hardware:=true",
                                                "enable_lidar:=false", "replay:=true"])
        elif runner.robot_ip:
            release_preview_camera(runner)
            command += [f"map:={runner.remote_ws}/src/nav2/maps/{map_file.name}"]
            runner.start_remote_launch(shlex.join(command))
    else:
        # 1. Onboard Nav2 and robot stack
        if mock or runner.local:
            print("[navigate] Локальный запуск стека робота и Nav2 (mock_hardware:=true)...")
            cmd = [
                "ros2", "launch", "bringup", "system.launch.py",
                "enable_robot:=true",
                "enable_nav:=true",
                "enable_lidar:=false",
                "enable_camera:=false",
                "enable_brain:=false",
                "enable_qr:=false",
                "mock_hardware:=true",
                color_profile_arg,
                f"use_amcl:={'true' if use_amcl else 'false'}",
                f"map:={map_file}",
                f"max_linear_velocity:={speed_limit}",
                f"wheel_diameter:={config.hardware.wheel_diameter}",
                f"wheel_separation:={config.hardware.wheel_separation}",
            ]
            runner.run_local_process(cmd)
        elif runner.robot_ip:
            print(f"[navigate] Запуск Nav2 на Raspberry Pi ({runner.robot_ip})...")
            remote_map_path = f"{runner.remote_ws}/src/nav2/maps/{map_file.name}"
            remote_launch = (
                f"ros2 launch bringup system.launch.py "
                f"enable_robot:=true enable_nav:=true enable_lidar:=true "
                f"enable_brain:=false enable_qr:=false enable_camera:={str(enable_camera).lower()} "
                f"mock_hardware:=false {color_profile_arg} "
                f"use_amcl:={'true' if use_amcl else 'false'} "
                f"map:='{remote_map_path}' "
                f"max_linear_velocity:={speed_limit} "
                f"wheel_diameter:={config.hardware.wheel_diameter} "
                f"wheel_separation:={config.hardware.wheel_separation}"
            )
            runner.start_remote_launch(remote_launch)

    # 2. RViz locally
    with tempfile.TemporaryDirectory(prefix='ijk-navigate-rviz-') as directory:
        if rviz:
            state = REPO_DIR / 'src/nav2/rviz/nav2_default_view.rviz'
            if depth_navigation:
                state = camera_rviz_config(state, Path(directory) / 'navigate.rviz')
                runner.run_local_process(['ros2', 'run', 'vision', 'navigation_camera'])
            print("[navigate] Запуск RViz2 (отправка целей через кнопку 'Nav2 Goal')...")
            runner.run_local_process(['ros2', 'run', 'rviz2', 'rviz2', '-d', str(state)])

        print("\n[navigate] Навигация активна. Для выхода нажмите Ctrl+C.")
        runner.wait_with_ctrl_c()
