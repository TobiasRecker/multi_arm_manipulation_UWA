#!/usr/bin/env python3
"""Install the USB stereo acquisition shortcut on ROSmini."""
import os
from pathlib import Path


def main():
    applications = Path(os.environ.get('XDG_DATA_HOME', Path.home() / '.local/share')) / 'applications'
    applications.mkdir(parents=True, exist_ok=True)
    script = str(Path(__file__).resolve().with_name('usb_stereo_calibration.sh'))
    for special in ('\\', '"', '`', '$'):
        script = script.replace(special, '\\' + special)
    entry = applications / 'uwa-usb-stereo-calibration.desktop'
    entry.write_text('[Desktop Entry]\nType=Application\nName=UWA USB Stereo Calibration\n'
                     'Comment=Preview and capture synchronized raw OAK stereo pairs\n'
                     f'Exec=/usr/bin/bash "{script}"\nIcon=camera-photo\nTerminal=false\n'
                     'Categories=Graphics;\nStartupNotify=true\n')
    print(entry)


if __name__ == '__main__':
    main()
