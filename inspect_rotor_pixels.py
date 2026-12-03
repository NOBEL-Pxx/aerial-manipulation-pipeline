"""Pixel-coordinate inspection plate for manual hub-center verification."""
from pathlib import Path
import numpy as np
from PIL import Image
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
out=Path(__file__).parent/'results/azimuth'
a=np.asarray(Image.open(out/'gap_top_view.png'))
fig,axes=plt.subplots(2,2,figsize=(10,10))
for ax,(x,y),name in zip(axes.flat,[(213,225),(419,225),(213,415),(419,415)],
                        ['back_left','front_left','back_right','front_right']):
    ax.imshow(a);ax.set_xlim(x-25,x+25);ax.set_ylim(y+25,y-25)
    ax.set_xticks(np.arange(x//5*5-25,x//5*5+30,5));ax.set_yticks(np.arange(y//5*5-25,y//5*5+30,5))
    ax.grid(alpha=.5);ax.set_title(name+' | original image pixels')
fig.tight_layout();fig.savefig(out/'hub_pixel_inspection.png',dpi=160)
