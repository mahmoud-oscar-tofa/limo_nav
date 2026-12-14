"""Read-only lab inventory and launch compatibility. Never opens serial devices."""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import sys

IMAGES = {
    'first': 'sha256:ba683c62c16e853ba6bd3fce0d8a1d0bbda43ef8a0ee53dab5e98bc6bef1a4fa',
    'second': 'sha256:02e330184201eb334bfb20b6838e957ff10736dbf30a24d4d21c9b5dc4e19ceb',
}
# Existing launcher compatibility only. No profile certifies readiness or permits motion.
PROFILES = {
    'limo003367': ('16', 'first', {'course'}),
    'limo003520': ('14', 'second', {'hallway'}),
}


def read_fields(path, names):
    fields = {}
    for line in path.read_text().splitlines():
        key, sep, value = line.partition('=')
        if sep and key in names:
            if key in fields:
                raise ValueError('Duplicate '+key)
            fields[key] = value.strip().strip('"').strip("'")
    return fields


def identify(host, lab, jazzy):
    if not re.fullmatch(r'limo[0-9]{6}',host):
        raise ValueError('Unrecognized LIMO hostname')
    digits = host[4:]
    domain = lab.get('ROS_DOMAIN_ID','')
    port = jazzy.get('LIMO_BASE_PORT','')
    if (lab.get('ROBOT_NAME') != 'LM-'+digits or
            jazzy.get('LIMO_NAMESPACE') != 'limo_pro_'+str(int(digits))):
        raise ValueError('Robot label, hostname and namespace disagree')
    if (not re.fullmatch('[0-9]{1,3}',domain) or int(domain)>232 or
            jazzy.get('ROS_DOMAIN_ID') != '42' or port != 'ttyTHS0'):
        raise ValueError('Unexpected domain or chassis port. Review lab configuration.')
    expected, image, modes = PROFILES.get(host,(None,None,set()))
    if expected and domain != expected:
        raise ValueError('Lab domain differs from reviewed profile')
    return dict(host=host, label=lab['ROBOT_NAME'], namespace=jazzy['LIMO_NAMESPACE'],
                lab_domain=int(domain), jazzy_domain=42, base='/dev/'+port,
                image=IMAGES.get(image), launcher_modes=sorted(modes))


def local():
    return identify(os.uname().nodename,
                    read_fields(Path('/etc/limo/robot.env'), {'ROBOT_NAME','ROS_DOMAIN_ID'}),
                    read_fields(Path('/etc/limo-jazzy/limo-jazzy.env'),
                                {'LIMO_NAMESPACE','ROS_DOMAIN_ID','LIMO_BASE_PORT'}))


def require(mode):
    profile = local()
    if mode not in profile['launcher_modes'] or not Path(profile['base']).is_char_device():
        raise ValueError(f"{mode} launch unavailable for {profile['host']}. Review unit commissioning.")
    return profile


def offline_image():
    installed = subprocess.check_output(['docker','image','ls','--no-trunc','-q'],
                                        text=True, timeout=10).splitlines()
    preferred = PROFILES.get(os.uname().nodename,(None,'second'))[1]
    for image in [IMAGES[preferred], *IMAGES.values()]:
        if image in installed:
            return image
    raise ValueError('No reviewed offline image installed')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', nargs='?', default='inventory',
                        choices=('inventory','offline-image','course','hallway'))
    action = parser.parse_args().action
    if action == 'offline-image':
        print(offline_image())
    elif action != 'inventory':
        print(require(action)['image'])
    else:
        profile = local()
        profile.update(base_present=Path(profile['base']).is_char_device(),
                       lidar=str(Path('/dev/ydlidar').resolve()),
                       camera_present=Path('/dev/video0').is_char_device(),
                       motion_verified=False)
        print(json.dumps(profile,indent=2))


if __name__ == '__main__':
    try:
        main()
    except (OSError,ValueError,subprocess.SubprocessError) as error:
        sys.exit(str(error))
