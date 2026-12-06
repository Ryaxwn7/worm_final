#!/usr/bin/env python3
"""Incrementally configure worm vehicles without starting ROS or moving them."""
import argparse
from datetime import datetime
import getpass
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import xml.etree.ElementTree as ET
import paramiko

ROOT = Path(__file__).resolve().parents[1]
ADAPTERS = {
    'amcl_periodic_scan.py': 'src/turn_on_wheeltec_robot/scripts/amcl_periodic_scan.py',
    'wait_mapping_tf.py': 'src/turn_on_wheeltec_robot/scripts/wait_mapping_tf.py',
    'nav_twist_bridge.launch': 'src/wheeltec_robot_rc/launch/nav_twist_bridge.launch',
    'worm_gather_bringup.launch': 'src/turn_on_wheeltec_robot/launch/worm_gather_bringup.launch',
    'start_worm_robot.sh': 'start_worm_robot.sh',
}
# Shared localization settings from the tested worm1 profile. Frames, initial
# poses, hardware model, LiDAR version/TF, and serial devices stay vehicle-local.
AMCL_REFERENCE = {'odom_model_type': 'omni-corrected', 'odom_alpha1': .2,
                  'odom_alpha2': .2, 'odom_alpha3': .2, 'odom_alpha4': .2,
                  'odom_alpha5': .1}


def patch_amcl(text):
    for key, value in AMCL_REFERENCE.items():
        pattern = r'(<param\b[^>]*\bname="'+key+r'"[^>]*\bvalue=")[^"]+("[^>]*/>)'
        visible = re.sub(r'<!--[\s\S]*?-->', lambda m: ' '*len(m.group(0)), text)
        matches = list(re.finditer(pattern, visible))
        if len(matches) != 1:
            raise ValueError('Expected one AMCL parameter '+key+'; inspect custom launch')
        match = matches[0]
        text = text[:match.start()]+match[1]+str(value)+match[2]+text[match.end():]
    ET.fromstring(text)
    return text


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('robots', type=int, nargs='+', choices=range(1, 7))
    p.add_argument('--master-ip', default='192.168.1.100')
    p.add_argument('--user', default='wheeltec')
    p.add_argument('--scale-profile', choices=['preserve', 'worm1'], default='preserve')
    p.add_argument('--no-deps', action='store_true', help='skip dependency installation')
    p.add_argument('--output', type=Path, default=ROOT/'analysis/worm_fleet_install')
    args = p.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9_.-]+', args.master_ip):
        p.error('Invalid master IP/host')
    password = os.environ.get('WORM_SSH_PASSWORD') or getpass.getpass('Robot SSH/sudo password: ')
    env = dict(os.environ, WORM_SSH_PASSWORD=password)
    args.output.mkdir(parents=True, exist_ok=True)
    for robot in dict.fromkeys(args.robots):
        host = '192.168.1.'+str(140+robot)
        ws = '/home/'+args.user+'/worm_final'
        print('\n=== worm%d / %s / scales=%s ===' % (robot, host, args.scale_profile), flush=True)
        c = paramiko.SSHClient();c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        c.connect(host, username=args.user, password=password, timeout=8)
        def run(command, sudo=False):
            if sudo:command = 'sudo -S -p "" sh -c '+shlex.quote(command)
            i,o,e = c.exec_command(command, timeout=600)
            if sudo:i.write(password+'\n');i.flush();i.channel.shutdown_write()
            output,error=o.read().decode(),e.read().decode()
            status=o.channel.recv_exit_status()
            if status:raise RuntimeError('Remote command failed (%d): %s\n%s\n%s' % (status, command, output[-2500:], error[-1500:]))
            return output
        s=c.open_sftp()
        def mkdir(path):
            try:s.stat(path)
            except IOError:mkdir(str(Path(path).parent));s.mkdir(path)
        def read(path):
            with s.open(path,'rb') as f:return f.read()
        backup='/home/'+args.user+'/worm_backups/configure_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        mkdir(backup);changes=[]
        def put(relative,data,executable=False):
            path=ws+'/'+relative
            try:old=read(path)
            except IOError:old=None
            if old!=data:
                if old is not None:
                    with s.open(backup+'/'+relative.replace('/','__'),'wb') as f:f.write(old)
                mkdir(str(Path(path).parent))
                with s.open(path+'.configure_pending','wb') as f:f.write(data)
                s.chmod(path+'.configure_pending',0o755 if executable else 0o644)
                s.posix_rename(path+'.configure_pending',path)
                changes.append(relative)
            elif executable:s.chmod(path,0o755)
        # Hash every vendor launch except the explicitly patched integration points.
        # This detects accidentally replacing a per-car TF or LiDAR launch.
        protected_code = '''import os,hashlib,json
root=%r
out={}
for parent,dirs,files in os.walk(root+'/src/turn_on_wheeltec_robot'):
 for name in files:
  path=os.path.join(parent,name);rel=os.path.relpath(path,root)
  if not (name.endswith('.launch') or '/urdf/' in path):continue
  if name in ['base_serial.launch','robot_pose_ekf.launch','robot_pose_ekf_legacy.launch','worm_gather_bringup.launch','amcl.launch']:continue
  out[rel]=hashlib.sha256(open(path,'rb').read()).hexdigest()
print(json.dumps(out,sort_keys=True))''' % ws
        protected_command='python -c '+shlex.quote(protected_code)
        before=json.loads(run(protected_command))
        # Validate all personalized launch patches before writing any adapter.
        amcl_path='src/turn_on_wheeltec_robot/launch/include/amcl.launch'
        amcl=patch_amcl(read(ws+'/'+amcl_path).decode())
        sys.path.insert(0,str(ROOT/'scripts'))
        from install_worm_odometry import patch_serial
        patch_serial(read(ws+'/src/turn_on_wheeltec_robot/launch/include/base_serial.launch').decode(),args.scale_profile)
        if not args.no_deps:
            print('Checking/installing Melodic dependencies (no network restart)...',flush=True)
            packages=['ros-melodic-robot-localization','ros-melodic-amcl','ros-melodic-map-server','python-serial']
            missing=[]
            for package in packages:
                state=run("dpkg-query -W -f='${Status}' "+shlex.quote(package)+" 2>/dev/null || true")
                if 'install ok installed' not in state:missing.append(package)
            if missing:
                run('DEBIAN_FRONTEND=noninteractive apt-get -o Acquire::Retries=1 -o Acquire::http::Timeout=20 install -y '+' '.join(missing),sudo=True)
        for source,dest in ADAPTERS.items():
            put(dest,(ROOT/'integration/worm_final'/source).read_bytes(),source.endswith(('.py','.sh')))
        for name in ['worm-network-prepare','prepare_ros_network.sh']:
            put('integration/network/'+name,(ROOT/'integration/network'/name).read_bytes(),True)
        put('scripts/install_ros_network.sh',(ROOT/'scripts/install_ros_network.sh').read_bytes(),True)
        put(amcl_path,amcl.encode())
        # Vendor initial-pose script content stays untouched; fix executable mode.
        s.chmod(ws+'/src/turn_on_wheeltec_robot/scripts/pub_initial_pose.py',0o755)
        # Explicit per-vehicle namespace; no hardcoded robot_1 in the start entry.
        config="ROBOT_NAME='robot_%d'\nROS_MASTER_URI_VALUE='http://%s:11311'\nROS_IP_VALUE='%s'\n" % (robot,args.master_ip,host)
        put('config/worm_vehicle.conf',config.encode())
        wrapper='''#!/usr/bin/env bash
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$WS/config/worm_vehicle.conf"
export ROS_MASTER_URI="$ROS_MASTER_URI_VALUE" ROS_IP="$ROS_IP_VALUE"
unset ROS_HOSTNAME
if [[ -f "$WS/src/turn_on_wheeltec_robot/launch/worm_gather_vehicle.launch" ]]; then
  "$WS/integration/network/prepare_ros_network.sh"
  source "$WS/devel/setup.bash"
  exec roslaunch turn_on_wheeltec_robot worm_gather_vehicle.launch robot_name:="$ROBOT_NAME" "$@"
fi
exec "$WS/start_worm_robot.sh" robot_name:="$ROBOT_NAME" "$@"
'''
        put('start_gather_robot.sh',wrapper.encode(),True)
        s.close()
        run('cd '+shlex.quote(ws)+' && bash scripts/install_ros_network.sh',sudo=True)
        subprocess.run([sys.executable,str(ROOT/'scripts/install_worm_odometry.py'),
                        '--host',host,'--user',args.user,'--workspace',ws,
                        '--scale-profile',args.scale_profile,
                        '--manifest',str(args.output/('worm%d_odometry.json'%robot))],env=env,check=True)
        after=json.loads(run(protected_command))
        if before!=after:raise RuntimeError('Protected vendor launch/URDF checksum changed')
        # Parse without starting any ROS nodes; validate localization and bridge graphs.
        prefix='source /opt/ros/melodic/setup.bash; source '+shlex.quote(ws+'/devel/setup.bash')+'; '
        for use_amcl in ['false','true']:
            run(prefix+'roslaunch --nodes turn_on_wheeltec_robot worm_gather_bringup.launch robot_name:=robot_%d run_amcl:=%s'%(robot,use_amcl))
        run(prefix+'roslaunch --nodes wheeltec_robot_rc nav_twist_bridge.launch robot_name:=robot_%d'%robot)
        run('bash -n '+shlex.quote(ws+'/start_gather_robot.sh'))
        result={'robot':robot,'host':host,'backup':backup,'adapter_changed':changes,
                'scale_profile':args.scale_profile,'protected_vendor_files':len(before),
                'protected_unchanged':True,'launch_parse':True,'network_prepared':True,
                'processes_started':False,'navigation_enabled':False}
        (args.output/('worm%d.json'%robot)).write_text(json.dumps(result,indent=2)+'\n')
        c.close();print('worm%d configured; hardware/TF preserved. No ROS processes started.'%robot,flush=True)

if __name__=='__main__':main()
