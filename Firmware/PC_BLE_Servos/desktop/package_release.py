"""Assemble the built app, notices, source, and matching firmware for delivery."""
from importlib.metadata import distribution, distributions
from pathlib import Path
import hashlib
import json
import shutil
import sys
import tarfile
import zipfile

root = Path(__file__).resolve().parent.parent
app = root / 'GimbalDesk'
exe = app / 'GimbalDesk.exe'
assert exe.is_file(), 'Build the executable first'
report = json.loads((root / '.build/desktop-exe-test.json').read_text())
assert report['ok'] and report['frozen'], 'Run the packaged Demo check first'
assert (root / '.build/desktop-exe-test.json').stat().st_mtime >= exe.stat().st_mtime, 'Test the current executable'

firmware = root / 'MPU9250_Head_Gimbal.zip'
with zipfile.ZipFile(firmware,'w',zipfile.ZIP_DEFLATED) as archive:
    archive.write(root / 'HEAD_MPU9250.md','HEAD_MPU9250.md')
    for folder in ('HeadMPU9250','ServoReceiverBLE','octave'):
        for path in sorted((root / folder).iterdir()):
            if path.suffix in ('.ino','.h','.m'):
                archive.write(path,path.relative_to(root).as_posix())
with zipfile.ZipFile(firmware) as archive:
    assert archive.testzip() is None
    assert archive.read('HeadMPU9250/RecenterRequest.h') == (root/'HeadMPU9250/RecenterRequest.h').read_bytes()
    assert archive.read('HeadMPU9250/HeadTrackingFilter.h') == (root/'HeadMPU9250/HeadTrackingFilter.h').read_bytes()
    assert archive.read('ServoReceiverBLE/ServoMotion.h') == (root/'ServoReceiverBLE/ServoMotion.h').read_bytes()
    assert archive.read('ServoReceiverBLE/MotionSettings.h') == (root/'ServoReceiverBLE/MotionSettings.h').read_bytes()
    assert archive.read('HeadMPU9250/LinkConfig.h') == archive.read('ServoReceiverBLE/LinkConfig.h')
    for folder in ('HeadMPU9250','ServoReceiverBLE'):
        assert b'COMMAND_RECENTER = 8' in archive.read(folder+'/LinkConfig.h')
shutil.copy2(firmware,app / firmware.name)

notices = ['Gimbal Desk - third-party notices\n\nThe executable includes the following software.\n']
dependencies = ['numpy','matplotlib','pillow','contourpy','cycler','fonttools','kiwisolver',
             'packaging','pyparsing','python-dateutil','six','psutil','Jinja2','MarkupSafe',
             'charset-normalizer','certifi','PyYAML','typing_extensions','PyInstaller','bleak']
dependencies += sorted({d.metadata['Name'] for d in distributions() if d.metadata['Name'].lower().startswith('winrt')})
for name in dependencies:
    package = distribution(name)
    for path in package.files or []:
        if any(word in path.name.lower() for word in ('license','copying')) and path.suffix not in ('.py','.pyc'):
            source = Path(package.locate_file(path))
            if source.is_file():
                notices.append(f'\n\n===== {name} {package.version}: {path} =====\n'+source.read_text(errors='replace'))
notices.append('\n\n===== Python =====\n'+(Path(sys.base_prefix)/'LICENSE.txt').read_text())
notices.append('\n\n===== Tcl/Tk =====\n'+(Path(sys.base_prefix)/'tcl/tk8.6/license.terms').read_text())
serial_archive = root/'.build/licenses/pyserial-3.5.tar.gz'
if serial_archive.exists():
    with tarfile.open(serial_archive) as archive:
        member = archive.getmember('pyserial-3.5/LICENSE.txt')
        serial_license = archive.extractfile(member).read().decode()
else:
    # The public checkout includes the published build's complete notices.
    # Reuse its pyserial 3.5 license when the original download cache is absent.
    assert distribution('pyserial').version == '3.5', 'Update the bundled serial license for a different version'
    existing = (app/'THIRD_PARTY_NOTICES.txt').read_text(encoding='utf-8')
    marker = '===== pyserial 3.5 =====\n'
    assert marker in existing, 'The bundled pyserial license is missing'
    serial_license = existing.split(marker,1)[1].split('\n\n===== ',1)[0]
notices.append('\n\n===== pyserial 3.5 =====\n'+serial_license)
(app/'THIRD_PARTY_NOTICES.txt').write_text(''.join(notices),encoding='utf-8')

delivery = root / 'GimbalDesk_Package.zip'
with zipfile.ZipFile(delivery,'w',zipfile.ZIP_DEFLATED) as archive:
    for path in sorted(app.iterdir()):
        if path.is_file():
            archive.write(path,path.relative_to(root).as_posix())
    archive.write(root/'HEAD_MPU9250.md','HEAD_MPU9250.md')
    for path in sorted((root/'desktop').iterdir()):
        if path.suffix in ('.py','.spec','.txt'):
            archive.write(path,path.relative_to(root).as_posix())
with zipfile.ZipFile(delivery) as archive:
    assert archive.testzip() is None
live_path=root/'.build/bluetooth-live-test.json'
upload_path=root/'.build/firmware-upload.json'
live=json.loads(live_path.read_text()) if live_path.exists() else None
uploads=json.loads(upload_path.read_text()) if upload_path.exists() else None
jitter_path=root/'.build/anti-jitter-test.json'
jitter=json.loads(jitter_path.read_text()) if jitter_path.exists() else None
motion_path=root/'.build/motion-roll-test.json'
motion=json.loads(motion_path.read_text()) if motion_path.exists() else None
manifest = {'exe':str(exe),'bytes':exe.stat().st_size,
            'sha256':hashlib.sha256(exe.read_bytes()).hexdigest(),
            'gui_test':report,'firmware_archive':str(firmware),'package':str(delivery),
            'bluetooth_live_test':live,'firmware_uploads':uploads,
            'anti_jitter_test':jitter,
            'motion_roll_update':motion,
            'physical_servo_motion_tested':False}
for field,filename in (('display_before','performance-before-final.json'),
                       ('display_after','performance-after-exe.json'),
                       ('speed_update','speed-update.json')):
    path=root/'.build'/filename
    if path.exists(): manifest[field]=json.loads(path.read_text())
(root/'.build/desktop-release.json').write_text(json.dumps(manifest,indent=2))
print(json.dumps(manifest,indent=2))
