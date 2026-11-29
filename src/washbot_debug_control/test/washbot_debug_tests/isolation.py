"""Enter a fresh network namespace before loading real controller components.

Only the fixed V2 stack-preparation command is allowed. No host interfaces or
routes survive; credentials are dropped before importing ROS or workspace code.
"""
import argparse
import os
import json
from pathlib import Path
import subprocess


def verify_links(rows):
    if not any(row['ifname']=='lo' and row['link_type']=='loopback' for row in rows):
        raise ValueError('Loopback missing')
    defaults={'tunl0':'ipip','sit0':'sit'}
    for row in rows:
        if row['ifname']=='lo':continue
        # RDK kernel creates these inert fallback tunnel devices in every new
        # namespace. They have no endpoint, address, route, or UP state.
        if (defaults.get(row['ifname'])!=row['link_type'] or row['operstate']!='DOWN'
                or 'UP' in row['flags'] or row.get('address')!='0.0.0.0'):
            raise ValueError('Non-isolated interface: '+row['ifname'])
    return rows


def isolated_links():
    return verify_links(json.loads(subprocess.check_output(['/usr/sbin/ip','-j','link','show'])))


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--workspace',type=Path,required=True)
    p.add_argument('--mode',choices=['47','48.1','48.1-legacy','48.2'],required=True)
    p.add_argument('--seconds',type=float,required=True)
    p.add_argument('--session-dir',type=Path,required=True)
    p.add_argument('--options',default='{}')
    a=p.parse_args()
    options=json.loads(a.options)
    allowed={'with_mapping','exercise_lifecycle','fixture_inputs'}
    if not isinstance(options,dict) or set(options)-allowed:raise ValueError('Unreviewed isolation options')
    root=a.workspace.resolve()
    if root!=Path('/home/sunrise/ros2_ws') or not 1<=a.seconds<=60:
        raise ValueError('Unreviewed isolation workspace/window')
    uid=int(os.environ.get('SUDO_UID','0'));gid=int(os.environ.get('SUDO_GID','0'))
    if not uid or os.geteuid()!=0:raise ValueError('sudo namespace bootstrap required')
    if Path('/proc/self/ns/net').stat().st_ino==Path('/proc/1/ns/net').stat().st_ino:
        raise ValueError('Host network namespace is forbidden')
    isolated_links()
    subprocess.run(['/usr/sbin/ip','link','set','lo','up'],check=True)
    os.setgroups([]);os.setgid(gid);os.setuid(uid)
    env={'HOME':'/home/sunrise','USER':'sunrise','PATH':'/usr/bin:/bin','LANG':'C.UTF-8',
         'ROS_DOMAIN_ID':'187','ROS_LOCALHOST_ONLY':'1','FINAL_MOTION_CHAIN_READY':'0',
         'WASHBOT_DEBUG_ISOLATED_TEST':'1','WASHBOT_V2_CANDIDATE_PREFIX':str(root/'install_v2'),
         'RMW_IMPLEMENTATION':'rmw_fastrtps_cpp',
         'FASTRTPS_DEFAULT_PROFILES_FILE':str(root/'install_v2/washbot_debug_control/share/washbot_debug_control/config/isolated_udp.xml'),
         'PYTHONPATH':str(root/'src/washbot_debug_control/test'),
         'PYTHONDONTWRITEBYTECODE':'1','ROS_LOG_DIR':str(a.session_dir/'ros_logs')}
    cmd=['/bin/bash','--noprofile','--norc','-c',
         'set -e; source "$1"; source "$2"; shift 2; exec "$@"','washbot-isolated-components',
         '/opt/ros/humble/setup.bash',str(root/'install_v2/local_setup.bash'),
         '/usr/bin/python3',str(root/'src/washbot_debug_control/test/core_session.py'),'--workspace',str(root),
         '--session-dir',str(a.session_dir),'prepare-stack',a.mode,'--backend','isolated_real_components',
         '--observe-seconds',str(a.seconds),'--inside-network-namespace']
    for name in ('with_mapping','exercise_lifecycle','fixture_inputs'):
        if options.get(name) is True:cmd.append('--'+name.replace('_','-'))
        elif options.get(name) not in (False,None):raise ValueError('Boolean isolation option required')
    os.execve(cmd[0],cmd,env)


if __name__=='__main__':main()
