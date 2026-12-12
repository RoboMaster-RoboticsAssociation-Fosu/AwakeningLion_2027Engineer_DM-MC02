"""Own the desktop ROS process and the loopback VR tunnel for this CoRig project."""
import ipaddress
import json
import os
from pathlib import Path
import subprocess
import threading
import time

active_host=None
child=None
vr_tunnel=None
latest=None
message='等待打开 ROS'
vr_error=''


def close():
    global child,latest,message
    if vr_tunnel is not None and vr_tunnel.poll() is None:
        vr_tunnel.terminate()
    if child is not None and not child.stdin.closed:
        child.stdin.close()  # Dedicated WSL supervisor terminates its process group on EOF.
    latest=None
    message='正在关闭 ROS' if child is not None and child.poll() is None else 'ROS 已停止'


def on_pause(service):close()
def on_stop(service):close()


def action_stop_ros(inputs,state):
    close()
    return {'result':{'stopped':True}}


def action_open_ros(inputs,state):
    global child,vr_tunnel,latest,message,active_host,vr_error
    if child is not None and child.poll() is None:return {'result':{'running':True}}
    args=inputs['args']
    host=str(ipaddress.IPv4Address(args['host']))
    mass='0.4' if args['loaded'] else '0.0'
    workspace='/home/xuyan/workspace/vr_right_arm_load_compensation_ws/'
    flags=getattr(subprocess,'CREATE_NO_WINDOW',0)
    ssh=Path(os.environ['WINDIR'])/'System32/OpenSSH/ssh.exe'
    # Use the Pi identity already trusted by Windows. The VR listener stays on Pi loopback.
    identity=['-o','HostKeyAlias=192.168.137.55'] if host == '10.42.0.1' else []
    vr_tunnel=subprocess.Popen([str(ssh),'-N','-o','BatchMode=yes','-o','StrictHostKeyChecking=yes',
        '-o','ExitOnForwardFailure=yes','-o','ConnectTimeout=5','-o','ServerAliveInterval=5',
        '-L','127.0.0.1:18792:127.0.0.1:18792',*identity,'xuyan@'+host],
        stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,creationflags=flags)
    tunnel=vr_tunnel
    vr_error=''
    def drain_tunnel():
        global vr_error
        for data in tunnel.stderr:
            if vr_tunnel is tunnel:
                vr_error=data.decode('utf-8',errors='replace').strip()
    threading.Thread(target=drain_tunnel,daemon=True).start()
    try:
        child=subprocess.Popen(['wsl.exe','-d','Ubuntu-24.04-E','-u','xuyan','--','python3',
            workspace+'scripts/run_owned_ros.py','bash',workspace+'scripts/start_load_compensation_hardware.sh',
            'pi_host:='+host,'known_payload_kg:='+mass],
            stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,creationflags=flags)
    except OSError:
        vr_tunnel.terminate()
        raise
    active_host=host
    process=child
    latest=None
    message='正在启动 ROS'
    def read():
        global latest,message
        for data in process.stdout:
            line=data.decode('utf-8',errors='replace').strip()
            if child is not process:continue
            if 'H7_COMPARE ' in line:
                try:latest=time.monotonic(),json.loads(line.split('H7_COMPARE ',1)[1])
                except ValueError:continue
            elif 'ERROR' in line or 'Traceback' in line:message=line[-240:]
        if tunnel.poll() is None:
            tunnel.terminate()
        if child is process:
            message='ROS 已退出 · '+message
    threading.Thread(target=read,daemon=True).start()
    return {'result':{'starting':True}}


def process(inputs,state):
    packet=latest
    current=dict(packet[1]) if packet else {}
    current.update(ui_time_ms=round(time.time()*1000),host=active_host or '',
                   loopback=bool(active_host and ipaddress.IPv4Address(active_host).is_loopback))
    running=child is not None and child.poll() is None
    if running and child.stdin.closed:
        current.update(fresh=False,running=True,message='正在关闭 ROS')
        state.update(current)
        return {'status':current}
    # Refresh vr_error on every cycle: a healthy tunnel must clear the failure text
    # left in the persisted node state, otherwise the panel keeps the stale banner.
    if running and vr_tunnel is not None and vr_tunnel.poll() not in (0,None):
        current['vr_error']=vr_error or f'SSH 退出码 {vr_tunnel.returncode}'
    else:
        current['vr_error']=''
    if not running or packet is None:
        current.update(fresh=False,message=message)
    elif time.monotonic()-packet[0]>.45:
        current.update(fresh=False,message='桌面状态已过期，正在重连')
    current['running']=running
    state.update(current)
    return {'status':current}
