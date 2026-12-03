"""Unit and integration tests for the unified ijk CLI and discovery."""

from pathlib import Path
import os
import subprocess
import sys
import pytest

REPO_DIR = Path(__file__).resolve().parents[1]
if str(REPO_DIR) not in sys.path:
    sys.path.insert(0, str(REPO_DIR))

from tools.ijk.config import load_config
from tools.ijk.discovery import is_port_open, resolve_mdns
from tools.ijk.env import build_base_environment, build_shell_command, find_pixi, get_pixi_manifest
from tools.ijk.role import resolve_role
from tools.ijk.runner import Runner


def test_ijk_symlink_executable():
    ijk_bin = REPO_DIR / "ijk"
    assert ijk_bin.exists(), "ijk symlink does not exist"
    assert os.access(ijk_bin, os.X_OK), "ijk is not executable"


def test_ijk_help_command():
    proc = subprocess.run([str(REPO_DIR / "ijk"), "--help"], stdout=subprocess.PIPE, text=True, timeout=5)
    assert proc.returncode == 0
    assert "competition" in proc.stdout
    assert "showcase" in proc.stdout
    assert "teleop" in proc.stdout
    assert "mapping" in proc.stdout
    assert "navigate" in proc.stdout
    assert "bench" in proc.stdout
    assert "doctor" in proc.stdout
    assert "attach" in proc.stdout
    assert "logs" in proc.stdout
    assert "stop" in proc.stdout


def test_config_loader():
    cfg = load_config()
    assert cfg.network.domain_id == 42
    assert "competition" in cfg.profiles
    assert "showcase" in cfg.profiles
    assert "teleop" in cfg.profiles
    assert "mapping" in cfg.profiles
    assert "navigate" in cfg.profiles
    assert cfg.profiles["competition"].max_linear_velocity <= 0.25


def test_env_pixi_detection():
    pixi = find_pixi()
    assert pixi is not None
    manifest = get_pixi_manifest()
    assert manifest is not None
    cmd, is_pixi = build_shell_command("echo test")
    assert is_pixi is True


def test_halow_dds_datagrams_fit_routed_link_mtu():
    import xml.etree.ElementTree as ET
    from tools.ijk.env import unicast_xml

    root = ET.fromstring(unicast_xml('10.42.3.135', '10.42.1.2'))
    namespace = {'dds': 'https://cdds.io/config'}
    general = root.find('dds:Domain/dds:General', namespace)
    message = int(general.find('dds:MaxMessageSize', namespace).text.removesuffix('B'))
    retransmit = int(general.find('dds:MaxRexmitMessageSize', namespace).text.removesuffix('B'))
    fragment = int(general.find('dds:FragmentSize', namespace).text.removesuffix('B'))
    # IPv4 and UDP headers must fit with each DDS datagram on the 1500-byte path.
    assert max(message, retransmit) + 20 + 8 <= 1500
    assert 1025 <= fragment
    assert fragment + 96 <= message


def test_runner_stop_mock(monkeypatch):
    cfg = load_config()
    runner = Runner(cfg, mock=True)
    monkeypatch.setattr("tools.ijk.runner.subprocess.run", lambda *args, **kwargs: None)
    # Should complete without throwing exceptions
    runner.emergency_stop()


def test_bench_subsystems_help():
    proc = subprocess.run([str(REPO_DIR / "ijk"), "bench", "--help"], stdout=subprocess.PIPE, text=True, timeout=5)
    assert proc.returncode == 0
    assert "motors" in proc.stdout
    assert "odom-calib" in proc.stdout
    assert "lidar" in proc.stdout
    assert "camera" in proc.stdout
    assert "driver" in proc.stdout
    assert "qr" in proc.stdout


def test_ops_subcommands_help():
    proc = subprocess.run([str(REPO_DIR / "ijk"), "ops", "--help"], stdout=subprocess.PIPE, text=True, timeout=5)
    assert proc.returncode == 0
    assert "timesync" in proc.stdout
    assert "wifi" in proc.stdout
    assert "bag-export" in proc.stdout
    assert "update" in proc.stdout
    assert "chrony" in proc.stdout


def test_save_odom_calibration(tmp_path, monkeypatch):
    from tools.ijk.config import save_odom_calibration, load_config
    monkeypatch.setattr("tools.ijk.config.LOCAL_CONFIG_FILE", tmp_path / "ijk.local.yaml")
    # Test saving and reading back in an isolated temporary configuration
    save_file = save_odom_calibration(0.0762, 0.2268)
    assert save_file.exists()
    cfg = load_config()
    assert abs(cfg.hardware.wheel_diameter - 0.0762) < 1e-4
    assert abs(cfg.hardware.wheel_separation - 0.2268) < 1e-4


def test_navigate_help():
    proc = subprocess.run([str(REPO_DIR / "ijk"), "navigate", "--help"], stdout=subprocess.PIPE, text=True, timeout=5)
    assert proc.returncode == 0
    assert "--map" in proc.stdout
    assert "--use-amcl" in proc.stdout


@pytest.mark.parametrize(('choice', 'terrain_3d'), [('4', False), ('14', True)])
def test_mapping_menu_mode(monkeypatch, choice, terrain_3d):
    from tools.ijk import cli
    calls = []
    monkeypatch.setattr('builtins.input', lambda prompt: choice)
    monkeypatch.setattr(cli, 'run_mapping', lambda *args, **kwargs: calls.append(kwargs))
    assert cli.main(['--mock']) == 0
    assert calls[0]['terrain_3d'] is terrain_3d


@pytest.mark.parametrize(('mounts_file', 'configured_mounts', 'expected'), [
    ('', '', ''),
    ('', '~/.ros/ijk/orin-mapping-mounts.yaml', '~/.ros/ijk/orin-mapping-mounts.yaml'),
    ('/calibration/sensor mounts.yaml', '/default.yaml', '/calibration/sensor mounts.yaml'),
])
def test_mapping_3d_optional_mounts_argument(monkeypatch, mounts_file, configured_mounts, expected):
    import shlex
    from tools.ijk.profiles.mapping import run_mapping

    config = load_config()
    config.profiles['mapping'].sensor_mounts_file = configured_mounts
    runner = Runner(config, robot_ip='192.0.2.2')
    launches = []
    monkeypatch.setattr(runner, 'start_remote_launch', launches.append)
    monkeypatch.setattr(runner, 'wait_with_ctrl_c', lambda: None)
    run_mapping(runner, config, terrain_3d=True, rviz=False, sensor_mounts_file=mounts_file)
    args = shlex.split(launches[0])
    assert 'enable_3d:=true' in args
    assert 'fused_mapping:=true' in args
    assert [arg for arg in args if arg.startswith('sensor_mounts_file:=')] == (
        [f'sensor_mounts_file:={expected}'] if expected else [])


def test_mapping_help():
    proc = subprocess.run([str(REPO_DIR / "ijk"), "mapping", "--help"], stdout=subprocess.PIPE, text=True, timeout=5)
    assert proc.returncode == 0
    assert "--teleop" in proc.stdout
    assert "--save-map" in proc.stdout


@pytest.mark.parametrize(('terrain_3d', 'rviz', 'views'), [
    (False, True, ['mapping.rviz']),
    (True, True, ['mapping.rviz']),
    (True, False, []),
])
def test_mapping_rviz_views(monkeypatch, terrain_3d, rviz, views):
    from tools.ijk.profiles.mapping import run_mapping

    runner = Runner(load_config(), robot_ip='192.0.2.2')
    commands = []
    monkeypatch.setattr(runner, 'start_remote_launch', lambda command: None)
    monkeypatch.setattr(runner, 'run_local_process', commands.append)
    monkeypatch.setattr(runner, 'wait_with_ctrl_c', lambda: None)
    run_mapping(runner, load_config(), terrain_3d=terrain_3d, rviz=rviz)
    assert [Path(cmd[cmd.index('-d') + 1]).name for cmd in commands] == views


def test_unreachable_robot_clean_exit():
    # 1. Unreachable explicit host
    proc1 = subprocess.run(
        [str(REPO_DIR / "ijk"), "--host", "192.0.2.1", "--no-discovery", "competition"],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=10,
    )
    assert proc1.returncode != 0
    assert "не отвечает по SSH" in proc1.stdout

    # 2. No robot found on network without --host
    proc2 = subprocess.run(
        [str(REPO_DIR / "ijk"), "--no-discovery", "competition"],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=10,
    )
    assert proc2.returncode != 0
    assert "Робот не обнаружен" in proc2.stdout


def test_role_resolution():
    assert resolve_role("all") == "all"
    assert resolve_role("operator") == "operator"
    assert resolve_role("ai") == "ai"
    assert resolve_role("auto", mock=True) == "all"

@pytest.mark.parametrize(('command', 'function'), [
    ('competition', 'run_competition'), ('showcase', 'run_showcase'),
    ('teleop', 'run_teleop'), ('mapping', 'run_mapping'),
    ('navigate', 'run_navigate'), ('doctor', 'run_doctor'),
])
def test_cli_dispatch_without_hardware(monkeypatch, command, function):
    from tools.ijk import cli
    calls = []
    monkeypatch.setattr(cli, function, lambda *args, **kwargs: calls.append((args, kwargs)))
    assert cli.main(['--mock', '--no-discovery', command]) == 0
    assert len(calls) == 1


def test_cyclonedds_config_uses_route_address(tmp_path, monkeypatch):
    from tools.ijk import env
    monkeypatch.setattr(env, 'get_source_ip_for_target', lambda ip: '192.168.0.187')
    monkeypatch.setattr(env.tempfile, 'gettempdir', lambda: str(tmp_path))
    uri = env.configure_cyclonedds('192.168.0.191')
    xml = Path(uri.removeprefix('file://')).read_text()
    assert '<AllowMulticast>false</AllowMulticast>' in xml
    assert '<Peer address="192.168.0.187"/>' in xml
    assert 'address="192.168.0.187"' in xml
    assert '<Peer address="192.168.0.191"/>' in xml


@pytest.mark.parametrize('backend', ['zxing', 'opencv'])
def test_competition_runs_qr_and_configured_yolo_on_robot_only(backend, monkeypatch):
    import shlex
    from types import SimpleNamespace

    from tools.ijk.profiles.competition import run_competition

    cfg = load_config()
    cfg.profiles['competition'].qr_backend = backend
    cfg.profiles['competition'].color_profile = '1280x720x15'
    model_path = '/opt/robot models/victim.onnx'
    monkeypatch.setenv('IJKBOT_VICTIM_MODEL_PATH', model_path)
    local, remote = [], []
    runner = SimpleNamespace(
        robot_ip='192.0.2.2', local=False, domain_id=42,
        start_remote_launch=remote.append, run_local_process=local.append,
        wait_with_ctrl_c=lambda: None,
    )

    run_competition(runner, cfg, rviz=False)

    assert len(remote) == len(local) == 1
    assert f'qr_backend:={backend}' in remote[0]
    assert 'enable_qr:=true' in remote[0] and 'enable_camera:=true' in remote[0]
    assert 'color_profile:=1280x720x15' in remote[0] and 'depth_profile:=640x480x15' in remote[0]
    assert f'victim_model_path:={model_path}' in shlex.split(remote[0])
    assert 'laptop.launch.py' in local[0] and 'enable_vision:=false' in local[0]


def test_remote_launch_configures_cyclonedds_without_hardware(monkeypatch):
    from tools.ijk import runner as runner_module
    from subprocess import CompletedProcess
    import base64
    cfg = load_config()
    runner = Runner(cfg, robot_ip='192.168.0.191')
    monkeypatch.setattr(runner_module, 'get_source_ip_for_target', lambda ip: '192.168.0.187')
    commands = []
    def fake_ssh(command, timeout=5):
        commands.append(command)
        if command.startswith('ip -4 route get'):
            return CompletedProcess(command, 0, '192.168.0.187 dev wlan0 src 192.168.0.191', '')
        return CompletedProcess(command, 0, '', '')
    monkeypatch.setattr(runner, 'run_remote_ssh', fake_ssh)
    runner.start_remote_launch('ros2 launch bringup robot.launch.py')
    encoded = commands[1].split('printf %s ', 1)[1].split(' |', 1)[0]
    remote_xml = base64.b64decode(encoded).decode()
    assert '<AllowMulticast>false</AllowMulticast>' in remote_xml
    assert '<Peer address="192.168.0.191"/>' in remote_xml
    assert 'address="192.168.0.191"' in remote_xml
    assert '<Peer address="192.168.0.187"/>' in remote_xml
    assert 'CYCLONEDDS_URI=file:///tmp/cyclonedds_ijkbot_remote.xml' in commands[-1]


@pytest.mark.parametrize('profile', ['mapping', 'navigate', 'showcase', 'competition'])
def test_no_rviz_cli_flag_preserves_other_options(monkeypatch, profile):
    from tools.ijk import cli
    calls = []
    monkeypatch.setattr(cli, 'run_' + profile, lambda *args, **kwargs: calls.append(kwargs))
    assert cli.main(['--mock', '--no-discovery', '--record', '--bag-name', 'trial', profile, '--no-rviz']) == 0
    assert calls[0]['rviz'] is False
    assert calls[0]['record'] is True
    assert calls[0]['bag_name'] == 'trial'


def test_navigation_sync_refreshes_referenced_image_and_aborts_on_error(tmp_path, monkeypatch):
    from tools.ijk.profiles import navigate
    from types import SimpleNamespace
    import yaml
    image = tmp_path / 'different_image.pgm'
    image.write_bytes(b'P5\n1 1\n255\n\xff')
    path = tmp_path / 'room.yaml'
    path.write_text(yaml.safe_dump({'image':str(image), 'resolution':.05,'origin':[0,0,0]}))
    runner = SimpleNamespace(robot_ip='192.0.2.2',local=False,remote_ws='/robot',user='robot',
        run_remote_ssh=lambda *args: subprocess.CompletedProcess(args,0,'',''))
    copies = []
    def copy(command, **kwargs):
        data = yaml.safe_load(Path(command[-2]).read_text())
        copies.append((command,data))
        return subprocess.CompletedProcess(command,0,'','')
    monkeypatch.setattr(navigate.subprocess,'run',copy)
    navigate.sync_map_to_pi(runner,path)
    navigate.sync_map_to_pi(runner,path)
    assert len(copies) == 2
    assert str(image) in copies[0][0]
    assert copies[0][1]['image'] == 'different_image.pgm'
    monkeypatch.setattr(navigate.subprocess,'run',lambda *args,**kwargs:subprocess.CompletedProcess(args,1,'','copy failed'))
    with pytest.raises(RuntimeError, match='copy failed'):
        navigate.sync_map_to_pi(runner,path)


def test_recording_does_not_skip_mock_teleop_hardware(monkeypatch):
    from tools.ijk.profiles.teleop import run_teleop
    from types import SimpleNamespace
    launches = []
    runner = SimpleNamespace(local=True, local_procs=[], domain_id=133,
        start_bag_recording=lambda **kwargs: runner.local_procs.append('bag'),
        run_local_process=lambda cmd: launches.append(cmd),wait_with_ctrl_c=lambda:None)
    run_teleop(runner,load_config(),web_mode=True,mock=True,record=True)
    assert any('robot.launch.py' in command for command in launches)


@pytest.mark.parametrize('returncode', [0, 1])
def test_teleop_validates_remote_launch_before_start(returncode):
    from tools.ijk.profiles.teleop import run_teleop
    from tools.ijk.config import IjkConfig
    from types import SimpleNamespace
    commands, launches, waits = [], [], []

    def ssh(command, timeout=5):
        commands.append(command)
        code = returncode if '--show-args' in command else 0
        return subprocess.CompletedProcess(command, code, '', 'description not found' if code else '')

    runner = SimpleNamespace(
        local=False, robot_ip='192.0.2.2', domain_id=42,
        is_remote_tmux_running=lambda: False, run_remote_ssh=ssh,
        start_remote_launch=launches.append, wait_with_ctrl_c=lambda: waits.append(True),
    )
    if returncode:
        with pytest.raises(RuntimeError, match='description not found.*network.remote_ws'):
            run_teleop(runner, IjkConfig(), web_mode=True)
        assert not launches and not waits
    else:
        run_teleop(runner, IjkConfig(), web_mode=True)
        assert len(launches) == len(waits) == 1
    assert '--show-args' in commands[-1]


def test_remote_tmux_shell_without_launch_is_not_running(tmp_path, monkeypatch):
    # Execute the real liveness probe against a shell blocked in read, as left
    # by a failed remote launch. tmux itself is replaced by a PID lookup.
    shell = subprocess.Popen(['bash', '-c', 'read'], stdin=subprocess.PIPE)
    tmux = tmp_path / 'tmux'
    tmux.write_text(f'#!/bin/sh\necho {shell.pid}\n')
    tmux.chmod(0o755)
    monkeypatch.setenv('PATH', str(tmp_path) + os.pathsep + os.environ['PATH'])
    runner = Runner(load_config(), robot_ip='192.0.2.2')
    monkeypatch.setattr(runner, 'run_remote_ssh', lambda cmd, timeout=5:
        subprocess.run(['bash', '-c', cmd], capture_output=True, text=True, timeout=timeout))
    try:
        assert not runner.is_remote_tmux_running()
    finally:
        shell.terminate()
        shell.communicate(timeout=3)

@pytest.mark.parametrize('action,handler',[('wifi','run_ops_wifi'),('timesync','run_ops_timesync')])
def test_maintenance_propagates_failure_exit_code(monkeypatch,action,handler):
    from tools.ijk import cli
    monkeypatch.setattr(cli,handler,lambda *a,**kw:1)
    monkeypatch.setattr(sys,'argv',['ijk','--mock','ops',action])
    assert cli.main()==1

def test_subnet_discovery_keeps_late_success(monkeypatch):
    import time
    from tools.ijk import discovery
    monkeypatch.setattr(discovery,'is_port_open',lambda *a,**kw:True)
    def ssh(ip,*a,**kw):
        time.sleep(.02 if ip.endswith('.1') else .06)
        return ip.endswith('.2')
    monkeypatch.setattr(discovery,'is_ssh_responsive',ssh)
    progress=[]
    assert discovery.scan_subnet_for_ssh('192.0.2.0/30','robot',timeout_sec=.001,progress=progress.append)=='192.0.2.2'
    assert any('192.0.2.2' in line for line in progress)

def test_discovery_excludes_virtual_networks(monkeypatch):
    from tools.ijk import discovery
    from types import SimpleNamespace
    monkeypatch.setattr(discovery.subprocess,'run',lambda *a,**kw:SimpleNamespace(stdout='10.82.218.0/24 dev wlo1 scope link\n172.17.0.0/16 dev docker0 scope link\n172.19.0.0/30 dev happ-xray scope link\n'))
    assert discovery.get_local_subnets()==['10.82.218.0/24']

def test_discovery_tries_tokmachka_with_configured_ssh_user(monkeypatch, tmp_path):
    from tools.ijk import config, discovery
    monkeypatch.setattr(config, 'LOCAL_CONFIG_FILE', tmp_path / 'ijk.local.yaml')
    monkeypatch.delenv('ROBOT_USER', raising=False)
    cfg=load_config()
    assert cfg.network.default_user=='otmorozki'
    assert 'tokmachka.local' in cfg.network.mdns_aliases
    names=[];users=[];cached=[]
    monkeypatch.delenv('ROBOT_IP',raising=False);monkeypatch.delenv('PI_HOST',raising=False)
    monkeypatch.setattr(discovery,'get_cached_ip',lambda:None)
    def resolve(name):
        names.append(name)
        return '192.0.2.42' if name=='tokmachka.local' else None
    def ssh(ip,user,timeout):
        users.append((ip,user))
        return True
    monkeypatch.setattr(discovery,'resolve_mdns',resolve)
    monkeypatch.setattr(discovery,'is_ssh_responsive',ssh)
    monkeypatch.setattr(discovery,'save_last_ip',cached.append)
    assert discovery.discover_robot(cfg,verbose=False)=='192.0.2.42'
    assert names==['ijkbot.local','tokmachka.local']
    assert users==[('192.0.2.42','otmorozki')]
    assert cached==['192.0.2.42']


def test_competition_uses_training_occupancy_map(tmp_path, monkeypatch):
    import json
    from types import SimpleNamespace
    from tools.ijk.profiles.competition import run_competition
    occupancy = tmp_path / 'occupancy.yaml'
    occupancy.write_text('image: occupancy.pgm\n')
    arena = tmp_path / 'arena.json'
    arena.write_text(json.dumps({'training_state': 'MAP_READY', 'version': 'reviewed',
                                 'occupancy_map': str(occupancy)}))
    monkeypatch.setenv('IJKBOT_ARENA_FILE', str(arena))
    launches = []
    runner = SimpleNamespace(local=True, domain_id=42, robot_ip=None,
                             run_local_process=launches.append, wait_with_ctrl_c=lambda: None)
    run_competition(runner, load_config(), mock=True, rviz=False)
    assert f'map:={occupancy}' in launches[0]


def test_competition_bridge_replay_shares_reference_and_disables_drivers(tmp_path, monkeypatch):
    import hashlib
    import json
    from types import SimpleNamespace

    from tools.ijk.profiles.competition import run_competition

    occupancy = tmp_path / 'occupancy.yaml'
    occupancy.write_text('image: occupancy.pgm\n')
    image = tmp_path / 'occupancy.pgm'
    image.write_bytes(b'P5\n1 1\n255\n\xff')
    checksum = hashlib.sha256(occupancy.read_bytes()+image.read_bytes()).hexdigest()
    arena = tmp_path / 'arena.json'
    arena.write_text(json.dumps({'training_state': 'MAP_READY', 'version': 'reviewed',
                                 'occupancy_map': str(occupancy), 'occupancy_sha256': checksum}))
    reference = tmp_path / 'bridge.json'
    reference.write_text(json.dumps({'arena_version': 'reviewed', 'occupancy_sha256': checksum,
                                    'calibration': {'max_speed_m_s': .10}, 'crossings': [{}]}))
    monkeypatch.setenv('IJKBOT_ARENA_FILE', str(arena))
    launches = []

    def launch(args, env_extra=None):
        launches.append((args, env_extra))

    runner = SimpleNamespace(local=True, domain_id=42, robot_ip=None,
                             run_local_process=launch, wait_with_ctrl_c=lambda: None)
    run_competition(runner, load_config(), mock=True, rviz=False, terrain_3d=True)
    assert f'bridge_reference:={reference}' in launches[0][0]
    assert {'replay:=true', 'enable_motors:=false', 'use_sim_time:=true'} <= set(launches[0][0])
    assert launches[1][1] == {'IJKBOT_BRIDGE_REFERENCE': str(reference)}


@pytest.mark.parametrize('profile_speed, expected_speed', [(0.25, 0.20), (0.12, 0.12)])
def test_navigate_realsense_uses_calibrated_depth_pipeline(monkeypatch, profile_speed, expected_speed):
    import shlex
    from tools.ijk.profiles import navigate
    cfg = load_config()
    cfg.hardware.camera_type = 'realsense'
    cfg.profiles['navigate'].max_linear_velocity = profile_speed
    cfg.profiles['mapping'].sensor_mounts_file = '~/.ros/ijk/mounts.yaml'
    runner = Runner(cfg, robot_ip='192.0.2.2')
    commands = []
    monkeypatch.setattr(runner, 'run_remote_ssh', lambda *args, **kwargs: subprocess.CompletedProcess(args, 0))
    monkeypatch.setattr(navigate, 'sync_map_to_pi', lambda *args: None)
    monkeypatch.setattr(runner, 'start_remote_launch', commands.append)
    monkeypatch.setattr(runner, 'wait_with_ctrl_c', lambda: None)
    navigate.run_navigate(runner, cfg, map_name='polygon_empty_4x4.yaml', use_amcl=True, rviz=False)
    args = shlex.split(commands[0])
    assert 'navigation_depth.launch.py' in args
    assert 'sensor_mounts_file:=~/.ros/ijk/mounts.yaml' in args
    assert 'use_amcl:=true' in args
    assert 'color_profile:=1920x1080x15' in args
    assert f'max_linear_velocity:={expected_speed}' in args


@pytest.mark.parametrize('surveyed_ramp', [False, True])
def test_navigate_requires_an_explicit_ramp_profile_request(monkeypatch, tmp_path, surveyed_ramp):
    import shlex
    from tools.ijk.profiles import navigate

    cfg = load_config()
    cfg.hardware.camera_type = 'realsense'
    map_file = tmp_path / 'field.yaml'
    map_file.touch()
    ramp = tmp_path / 'field.ramp.json'
    ramp.touch()
    runner = Runner(cfg, robot_ip='192.0.2.2')
    commands, sync = [], []
    monkeypatch.setattr(runner, 'run_remote_ssh', lambda *args, **kwargs: subprocess.CompletedProcess(args, 0))
    monkeypatch.setattr(navigate, 'sync_map_to_pi', lambda *args: sync.append(args))
    monkeypatch.setattr(runner, 'start_remote_launch', commands.append)
    monkeypatch.setattr(runner, 'wait_with_ctrl_c', lambda: None)
    navigate.run_navigate(runner, cfg, map_name=str(map_file), use_amcl=True, rviz=False,
                          surveyed_ramp=surveyed_ramp)
    assert sync == [(runner, map_file, ramp) if surveyed_ramp else (runner, map_file)]
    args = shlex.split(commands[0])
    assert (f'ramp_profile:={runner.remote_ws}/src/nav2/maps/field.ramp.json' in args) is surveyed_ramp
    assert ('max_linear_velocity:=0.05' in args) is surveyed_ramp


def test_navigate_does_not_publish_saved_map_preview(monkeypatch, tmp_path):
    from tools.ijk.profiles import navigate

    map_file = tmp_path / 'field.yaml'
    map_file.touch()
    map_file.with_suffix('.preview.npz').touch()
    runner = Runner(load_config(), mock=True)
    commands = []
    monkeypatch.setattr(runner, 'run_local_process', commands.append)
    monkeypatch.setattr(runner, 'wait_with_ctrl_c', lambda: None)
    navigate.run_navigate(runner, runner.config, map_name=str(map_file), mock=True)
    assert not any('saved_cloud_preview.py' in command for command in commands)


def test_navigate_camera_uses_a_single_compressed_view(monkeypatch, tmp_path):
    import yaml

    from tools.ijk.profiles import navigate

    map_file = tmp_path / 'field.yaml'
    map_file.touch()
    runner = Runner(load_config(), mock=True)
    commands = []

    def launch(args):
        commands.append(args)
        if 'rviz2' in args:
            config = yaml.safe_load(Path(args[-1]).read_text())
            displays = {d.get('Name'): d for d in config['Visualization Manager']['Displays']}
            image = displays['Камера Navigate · YOLO и QR']
            assert image['Enabled'] and image['Transport Hint'] == 'compressed'
            assert image['Topic']['Value'] == '/navigation/camera/image'
            assert not displays['QR Camera (Green Box)']['Enabled']

    monkeypatch.setattr(runner, 'run_local_process', launch)
    monkeypatch.setattr(runner, 'wait_with_ctrl_c', lambda: None)
    navigate.run_navigate(runner, runner.config, map_name=str(map_file), mock=True, terrain_3d=True)
    assert ['ros2', 'run', 'vision', 'navigation_camera'] in commands
