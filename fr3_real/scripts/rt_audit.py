#!/usr/bin/env python3
"""Report the host settings inherited by the FR3 launch and select its control CPU."""

import argparse
import json
import os
from pathlib import Path
import platform
import resource
import subprocess
import sys


CPU_ROOT = Path('/sys/devices/system/cpu')


def read(path, default='unavailable'):
    try:
        return Path(path).read_text().strip()
    except OSError:
        return default


def cpu_list(text):
    cpus = set()
    for item in text.split(','):
        first, _, last = item.partition('-')
        if first.isdecimal() and (not last or last.isdecimal()):
            cpus.update(range(int(first), int(last or first) + 1))
    return cpus


def select_cpu(requested, isolated):
    if requested == '':
        return None
    inherited = os.sched_getaffinity(0)
    online = cpu_list(read(CPU_ROOT / 'online', '')) or inherited
    if requested == 'auto':
        candidates = sorted(online & isolated, reverse=True) + sorted(online - isolated, reverse=True)
    elif requested.isascii() and requested.isdecimal() and int(requested) in online:
        candidates = [int(requested)]
    else:
        raise ValueError(f'control CPU {requested!r} must be an online logical CPU, auto, or empty')

    # Probe in this short-lived process so inherited taskset masks can be expanded
    # while respecting hard cpuset restrictions. Restore the mask before auditing.
    for cpu in candidates:
        try:
            os.sched_setaffinity(0, {cpu})
        except OSError:
            continue
        os.sched_setaffinity(0, inherited)
        return cpu
    raise ValueError(f'no eligible control CPU for {requested!r} in this process cpuset')


def network_report(robot_ip):
    try:
        route = subprocess.run(['ip', '-j', 'route', 'get', robot_ip],
                               capture_output=True, text=True, check=True, timeout=2)
        nic = json.loads(route.stdout)[0]['dev']
    except (OSError, subprocess.SubprocessError, ValueError, IndexError, KeyError):
        return [f'WARN could not identify the local interface to {robot_ip}']
    iface = Path('/sys/class/net') / nic
    stats = iface / 'statistics'
    return [
        f'Robot link {robot_ip} via {nic} | {read(iface / "operstate")} | '
        f'{read(iface / "speed")} Mb/s {read(iface / "duplex")} duplex',
        f'NIC counters since boot | RX errors/drops {read(stats / "rx_errors")}/'
        f'{read(stats / "rx_dropped")} | TX errors/drops {read(stats / "tx_errors")}/'
        f'{read(stats / "tx_dropped")} | carrier changes {read(iface / "carrier_changes")}',
    ]


def report(cpu, isolated, robot_ip):
    realtime = read('/sys/kernel/realtime') == '1'
    lines = [f'FR3 startup RT audit | Linux {platform.release()} | PREEMPT_RT '
             f'{"active" if realtime else "not detected (WARN)"}']
    if cpu is None:
        lines.append('Control loop uses inherited affinity')
    else:
        tickless = cpu_list(read(CPU_ROOT / 'nohz_full', ''))
        freq = CPU_ROOT / f'cpu{cpu}' / 'cpufreq'
        governor = read(freq / 'scaling_governor')
        lines.append(f'Control CPU {cpu} | {"isolated" if cpu in isolated else "shared (WARN)"} | '
                     f'nohz_full {"yes" if cpu in tickless else "no"} | governor {governor}')
        lines.append(f'CPU frequency min/current/max kHz | {read(freq / "scaling_min_freq")}/'
                     f'{read(freq / "scaling_cur_freq")}/{read(freq / "scaling_max_freq")}')

    rtprio, _ = resource.getrlimit(resource.RLIMIT_RTPRIO)
    memlock, _ = resource.getrlimit(resource.RLIMIT_MEMLOCK)
    priority = 'unlimited' if rtprio == resource.RLIM_INFINITY else str(rtprio)
    lock = 'unlimited' if memlock == resource.RLIM_INFINITY else f'{memlock / 2**30:g} GiB'
    lines.append(f'Session soft limits | rtprio {priority} | memlock {lock}')
    if rtprio != resource.RLIM_INFINITY and rtprio < 98:
        lines.append('WARN rtprio is below the controller manager priority of 98')
    if memlock != resource.RLIM_INFINITY and memlock < 8 * 2**30:
        lines.append('WARN memlock is below 8 GiB, the budget used for the full native FR3 stack')
    return lines + network_report(robot_ip)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cpu', default='auto', help='auto, a logical CPU number, or empty')
    parser.add_argument('--robot-ip', default='192.168.1.1', help='FCI destination for the local route check')
    parser.add_argument('--select', action='store_true', help='Print just the selected CPU on stdout')
    args = parser.parse_args()
    isolated = cpu_list(read(CPU_ROOT / 'isolated', ''))
    try:
        cpu = select_cpu(args.cpu, isolated)
    except ValueError as exc:
        parser.error(str(exc))
    print('\n'.join(report(cpu, isolated, args.robot_ip)), file=sys.stderr if args.select else sys.stdout)
    if args.select and cpu is not None:
        print(cpu)


if __name__ == '__main__':
    main()
