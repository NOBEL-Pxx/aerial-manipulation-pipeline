# -*- coding: utf-8 -*-
"""Four 20-second altitude-step diagnostics using the workbench controller."""
import subprocess
import sys
from pathlib import Path
if __name__ == '__main__':
    for height in (1.60,.95,.92,.85):
        subprocess.run([sys.executable,'-u','-X','utf8',str(Path(__file__).with_name('teleop_m1.py')),
                        '--headless','--hover-diagnostic',str(height),'--hold','0',*sys.argv[1:]],check=True)
