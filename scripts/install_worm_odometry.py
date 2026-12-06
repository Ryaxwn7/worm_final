#!/usr/bin/env python3
"""Selectively install fresh IMU + planar EKF; never restarts or drives a car."""
import argparse
from datetime import datetime
import getpass
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import xml.etree.ElementTree as ET
import paramiko

ROOT = Path(__file__).resolve().parents[1]


def patch_serial(text, scale_profile="preserve"):
    if 'WORM_ODOMETRY_SERIAL_V1' in text:
        return patch_scales(text, scale_profile)
    nl = '\r\n' if '\r\n' in text else '\n'
    pattern = r'<node\b[^>]*\bpkg="my_minimal_nodes"[^>]*\bname="witmotion_imu"[^>]*>[\s\S]*?</node>'
    match = re.search(pattern, text)
    if not match:
        raise ValueError('Cannot uniquely find external IMU node; inspect personalized launch')
    old = match.group(0)
    old_condition = 'if="$(arg use_witmotion_imu)"'
    if old_condition not in old:
        raise ValueError('Unexpected external IMU condition')
    legacy = old.replace(old_condition, 'if="$(eval arg(\'use_witmotion_imu\') and arg(\'legacy_odometry\'))"')
    fresh = old.replace(old_condition, 'if="$(eval arg(\'use_witmotion_imu\') and not arg(\'legacy_odometry\'))"')
    fresh = fresh.replace('pkg="my_minimal_nodes"', 'pkg="worm_odometry"').replace('type="my_minimal_nodes_node"', 'type="witmotion_fresh.py"')
    text = text[:match.start()]+legacy+nl+'  '+fresh+text[match.end():]
    text = text.replace('<launch>', '<launch>'+nl+'  <!-- WORM_ODOMETRY_SERIAL_V1 -->'+nl+
                        '  <arg name="legacy_odometry" default="$(optenv WORM_LEGACY_ODOMETRY false)" />', 1)
    text = patch_scales(text, scale_profile)
    ET.fromstring(text)
    return text


def patch_scales(text, scale_profile):
    # Calibration belongs to each vehicle; copying worm1 requires an explicit flag.
    if scale_profile == 'preserve':
        return text
    if scale_profile != 'worm1':
        raise ValueError('Unknown scale profile: '+scale_profile)
    for key, value in [('odom_x_scale', .978), ('odom_y_scale', .86),
                       ('odom_z_scale_positive', .723), ('odom_z_scale_negative', .719)]:
        pattern = r'(<param\s+name="'+key+r'"[^>]*\bvalue=")[^"]+("\s*/>)'
        text, count = re.subn(pattern, lambda m: m.group(1)+str(value)+m.group(2), text)
        if count != 1:
            raise ValueError('Expected one '+key)
    return text


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='192.168.1.141')
    parser.add_argument('--user', default='wheeltec')
    parser.add_argument('--workspace', default='/home/wheeltec/worm_final')
    parser.add_argument('--scale-profile', choices=['preserve', 'worm1'], default='preserve',
                        help='preserve vehicle calibration, or explicitly use worm1 initial coefficients')
    parser.add_argument('--manifest', type=Path, default=ROOT/'analysis/worm_odometry_install.json')
    args = parser.parse_args()
    password = os.environ.get('WORM_SSH_PASSWORD')
    client = paramiko.SSHClient();client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    try:
        client.connect(args.host, username=args.user, password=password, timeout=8)
    except paramiko.AuthenticationException:
        client.connect(args.host, username=args.user, password=getpass.getpass('SSH password: '), timeout=8)
    preflight = 'source /opt/ros/melodic/setup.bash; rospack find robot_localization && python -c '+shlex.quote("import serial; assert tuple(int(v) for v in serial.VERSION.split('.')[:2]) >= (3, 3), 'pyserial >=3.3 required'")
    _, stdout, stderr = client.exec_command(preflight, timeout=15)
    if stdout.channel.recv_exit_status():
        raise RuntimeError('Install robot_localization / pyserial>=3.3 first: '+stderr.read().decode())
    sftp = client.open_sftp()
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    backup = '/home/'+args.user+'/worm_backups/odometry_'+stamp
    def mkdir(path):
        try:sftp.stat(path)
        except IOError:
            mkdir(str(Path(path).parent));sftp.mkdir(path)
    mkdir(backup)
    records = []
    def read(path):
        with sftp.open(path, 'rb') as f:return f.read()
    def put(path, data, executable=False):
        mkdir(str(Path(path).parent))
        try:old = read(path)
        except IOError:old = None
        if old == data:return
        if old is not None:
            name = path.replace(args.workspace+'/', '').replace('/', '__')
            with sftp.open(backup+'/'+name, 'wb') as f:f.write(old)
        staged = path+'.odometry_pending'
        with sftp.open(staged, 'wb') as f:f.write(data)
        sftp.chmod(staged, 0o755 if executable else 0o644)
        sftp.posix_rename(staged, path)
        records.append({'path': path, 'previous_existed': old is not None, 'sha256': hashlib.sha256(data).hexdigest()})
    remote_package = args.workspace+'/src/worm_odometry'
    local_package = ROOT/'src/turn_on_ws/src/worm_odometry'
    if not local_package.is_dir():
        local_package = ROOT/'src/worm_odometry'
    if not local_package.is_dir():
        raise RuntimeError('worm_odometry source package is missing')
    for file in sorted(local_package.rglob('*')):
        if not file.is_file() or '__pycache__' in file.parts or file.suffix == '.pyc':continue
        put(remote_package+'/'+str(file.relative_to(local_package)), file.read_bytes(), file.parent.name == 'scripts')
    serial = args.workspace+'/src/turn_on_wheeltec_robot/launch/include/base_serial.launch'
    serial_text = patch_serial(read(serial).decode(), args.scale_profile)
    ekf = args.workspace+'/src/turn_on_wheeltec_robot/launch/include/robot_pose_ekf.launch'
    legacy = args.workspace+'/src/turn_on_wheeltec_robot/launch/include/robot_pose_ekf_legacy.launch'
    old_ekf = read(ekf)
    if b'WORM_ODOMETRY_SELECTOR_V1' not in old_ekf:
        try:read(legacy)
        except IOError:put(legacy, old_ekf)
        else:raise ValueError('Legacy file exists before initial install; inspect before changing it')
    # Validate all templates before committing vendor launch modifications.
    selector = (ROOT/'integration/worm_final/robot_pose_ekf_selector.launch').read_bytes()
    ET.fromstring(selector)
    put(serial, serial_text.encode())
    put(ekf, selector)
    put(args.workspace+'/src/wheeltec_robot_rc/scripts/nav_twist_to_command.py',
        (ROOT/'integration/worm_final/nav_twist_to_command.py').read_bytes(), True)
    sftp.close()
    command = 'source /opt/ros/melodic/setup.bash; cd '+shlex.quote(args.workspace)+'; catkin_make --pkg worm_odometry -j2'
    _, stdout, stderr = client.exec_command(command, timeout=180)
    output, error = stdout.read().decode(), stderr.read().decode()
    status = stdout.channel.recv_exit_status()
    args.manifest.parent.mkdir(parents=True, exist_ok=True)
    args.manifest.write_text(json.dumps({'host': args.host, 'scale_profile': args.scale_profile, 'backup': backup, 'changed': records,
                                        'build_exit': status, 'processes_restarted': False}, indent=2)+'\n')
    print(output[-2000:]);print(error[-1000:])
    print('Backup:', backup);print('Manifest:', args.manifest)
    client.close()
    if status:raise SystemExit(status)


if __name__ == '__main__':
    main()
