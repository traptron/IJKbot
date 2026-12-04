"""Mapping profile (SLAM with slam_toolbox and RViz)."""

from pathlib import Path
from typing import Optional
import shlex
import time

from tools.ijk.config import IjkConfig
from tools.ijk.runner import Runner

REPO_DIR = Path(__file__).resolve().parents[3]


def save_current_map(runner: Runner, map_name: str = "polygon_real") -> bool:
    """Save map from /map topic using nav2 map_saver_cli and normalize image path to relative."""
    output_dir = REPO_DIR / "src" / "nav2" / "maps"
    output_dir.mkdir(parents=True, exist_ok=True)
    target_base = str(output_dir / map_name)

    print(f"\n[save_map] Сохранение карты полигона в: {target_base}...")
    cmd = [
        "ros2", "run", "nav2_map_server", "map_saver_cli",
        "-t", "/map",
        "-f", target_base,
        "--occ", "0.65",
        "--free", "0.15",
    ]
    p = runner.run_local_process(cmd)
    p.wait()

    yaml_file = output_dir / f"{map_name}.yaml"
    pgm_file = output_dir / f"{map_name}.pgm"

    if yaml_file.exists() and pgm_file.exists():
        # Normalize image: path to just filename for portability between Pi and Laptop
        content = yaml_file.read_text(encoding="utf-8")
        lines = []
        for line in content.splitlines():
            if line.startswith("image:"):
                lines.append(f"image: {pgm_file.name}")
            else:
                lines.append(line)
        yaml_file.write_text("\n".join(lines) + "\n", encoding="utf-8")
        preview = runner.run_local_process([
            'ros2', 'run', 'terrain', 'saved_cloud_preview.py', 'capture', str(yaml_file),
            '--if-available', '--timeout', '3',
        ])
        if preview.wait() != 0:
            print('[save_map] Не удалось сохранить 3D-слой RTAB-Map.')
        print(f"[save_map] Карта успешно сохранена:\n  - YAML: {yaml_file}\n  - PGM:  {pgm_file}")
        return True
    else:
        print("[save_map] Ошибка: файлы карты не были созданы map_saver_cli.")
        return False


def run_mapping(
    runner: Runner,
    config: IjkConfig,
    teleop: bool = False,
    save_name: Optional[str] = None,
    mock: bool = False,
    record: bool = False,
    bag_name: Optional[str] = None,
    rviz: bool = True,
    terrain_3d: bool = False,
    terrain_session: Optional[str] = None,
    sensor_mounts_file: str = "",
    bridge_survey: bool = False,
    bridge_record: bool = False,
) -> None:
    prof = config.profiles.get("mapping")
    speed_limit = prof.max_linear_velocity if prof else 0.20
    color_profile_arg = config.color_profile_arg("mapping")
    terrain_args = []
    if terrain_3d:
        speed_limit = min(speed_limit, .1)
        session = terrain_session or time.strftime("~/.ros/ijk-terrain/%Y%m%d-%H%M%S")
        terrain_args = ["enable_3d:=true", f"terrain_session:={session}"]
        if bridge_survey:
            terrain_args += ["mapping_frame:=slam_map", "mapping_topic:=/terrain/slam_grid"]
            if bridge_record:
                terrain_args.append('bridge_record:=true')
        else:
            terrain_args.append("fused_mapping:=true")
        mounts_file = sensor_mounts_file or (prof.sensor_mounts_file if prof else "")
        if mounts_file:
            terrain_args.append(f"sensor_mounts_file:={mounts_file}")
        print(f"[mapping] База 3D-карты RTAB-Map: {session}/rtabmap.db", flush=True)

    print(f"\n==================================================================")
    print(f"  IJKbot — Картографирование помещения (SLAM) [mapping]            ")
    print(f"  Макс. скорость: {speed_limit} м/с, ROS_DOMAIN_ID={runner.domain_id}")
    print(f"==================================================================")

    if record:
        runner.start_bag_recording(bag_name=bag_name)

    drive_args = [
        f"max_linear_velocity:={speed_limit}",
        f"wheel_diameter:={config.hardware.wheel_diameter}",
        f"wheel_separation:={config.hardware.wheel_separation}",
    ]

    # 1. Start SLAM stack
    if mock or runner.local:
        print("[mapping] Запуск SLAM локально (mock_hardware:=true)...")
        cmd = [
            "ros2", "launch", "bringup", "mapping.launch.py",
            "mock_hardware:=true",
            "enable_lidar:=false",
            color_profile_arg,
            *drive_args,
            *terrain_args,
            *(["replay:=true"] if terrain_3d else []),
        ]
        runner.run_local_process(cmd)
    elif runner.robot_ip:
        print(f"[mapping] Запуск SLAM и лидара на роботе ({runner.robot_ip})...")
        camera_preview = False  # Mapping receives RGB-D onboard; no operator video by default.
        remote_launch = shlex.join([
            "ros2", "launch", "bringup", "mapping.launch.py", "mock_hardware:=false",
            color_profile_arg,
            f"mapping_camera:={str(camera_preview).lower()}",
            f"lidar_serial_port:={config.hardware.lidar_port}",
            f"lidar_serial_baudrate:={config.hardware.lidar_baudrate}",
            f"motors_serial_port:={config.hardware.motors_port}",
            *drive_args,
            *terrain_args,
        ])
        runner.start_remote_launch(remote_launch)

    # 2. RViz locally
    if rviz:
        print("[mapping] Запуск RViz2 (отображение сетки и строящейся карты /map)...")
        rviz_cmd = [
            "ros2", "run", "rviz2", "rviz2",
            "-d", str(REPO_DIR / "src/nav2/rviz/mapping.rviz"),
        ]
        runner.run_local_process(rviz_cmd)

    # 3. Optional teleop
    if teleop:
        print("[mapping] Запуск клавиатурного телеуправления в фокусе...")
        teleop_cmd = [
            "ros2", "run", "teleop_twist_keyboard", "teleop_twist_keyboard",
            "--ros-args",
            "-r", "/cmd_vel:=/cmd_vel_sm",
            "-p", f"speed:={speed_limit}",
            "-p", "turn:=0.6",
        ]
        runner.run_local_process(teleop_cmd, interactive=True)

    print("\n[mapping] SLAM активен. По завершении нажмите Ctrl+C.")
    try:
        runner.wait_with_ctrl_c()
    finally:
        if save_name:
            save_current_map(runner, map_name=save_name)

