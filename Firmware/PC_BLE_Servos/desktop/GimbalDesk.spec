# Build with: python -m PyInstaller --noconfirm --distpath ../GimbalDesk GimbalDesk.spec
from pathlib import Path
root = Path(SPECPATH)
a = Analysis(
    [str(root / 'GimbalDesk.py')],
    pathex=[str(root)], binaries=[], datas=[], hiddenimports=[],
    hookspath=[], hooksconfig={'matplotlib': {'backends': ['TkAgg']}},
    runtime_hooks=[],
    excludes=['PyQt5','PyQt6','PySide2','PySide6','pyqtgraph','OpenGL',
              'pytest','IPython','pandas','scipy','sympy','numba','jupyter'],
    noarchive=False,
)
pyz = PYZ(a.pure)
exe = EXE(pyz, a.scripts, a.binaries, a.datas, [],
          name='GimbalDesk', debug=False, bootloader_ignore_signals=False,
          strip=False, upx=False, console=False, disable_windowed_traceback=False)
