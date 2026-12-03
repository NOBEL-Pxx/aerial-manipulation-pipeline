# -*- coding: utf-8 -*-
"""Grab the whole desktop so the Isaac window state is recorded as an image."""
import sys
from PIL import ImageGrab

path = sys.argv[1]
img = ImageGrab.grab()
img.save(path)
print(img.size, path)
