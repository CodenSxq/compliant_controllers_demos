"""Prepare the sensor Fast DDS profile after the container drops privileges."""

import os
import socket
import sys
from ipaddress import IPv4Address
from pathlib import Path
from xml.etree import ElementTree as ET

NS = 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'


def wired_address(value):
    import psutil

    ip = str(IPv4Address(value))
    names = [name for name, addrs in psutil.net_if_addrs().items()
             if any(a.family == socket.AF_INET and a.address == ip for a in addrs)]
    if len(names) != 1:
        raise ValueError(f'{ip} must belong to exactly one local interface')
    nic = Path('/sys/class/net') / names[0]
    if (not (nic / 'device').exists() or (nic / 'wireless').exists()
            or (nic / 'phy80211').exists() or (nic / 'type').read_text().strip() != '1'
            or (nic / 'operstate').read_text().strip() != 'up'
            or (nic / 'carrier').read_text().strip() != '1'):
        raise ValueError(f'{nic.name} must be a connected physical Ethernet interface')
    return ip


def configure(template, output, address):
    ET.register_namespace('', NS)
    profile = ET.parse(template)
    if address:
        ip = wired_address(address)
        udp, = profile.findall(".//d:transport_descriptor[d:type='UDPv4']", {'d': NS})
        allowed = ET.SubElement(udp, f'{{{NS}}}interfaceWhiteList')
        ET.SubElement(allowed, f'{{{NS}}}address').text = ip
    profile.write(output, encoding='utf-8', xml_declaration=True)


if __name__ == '__main__':
    try:
        configure('/sensor_transports.xml', os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'],
                  os.environ.get('ROBOT_DDS_IP'))
    except (ValueError, OSError, ET.ParseError) as exc:
        sys.exit(f'Sensor DDS setup failed (ROBOT_DDS_IP): {exc}')
    os.execvp(sys.argv[1], sys.argv[1:])
