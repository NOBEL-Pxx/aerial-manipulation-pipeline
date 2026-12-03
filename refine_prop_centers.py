"""Explicit manual pixel annotation of partly occluded rotor hubs.

See hub_pixel_inspection.png. Z remains automatic multi-view blade-plane
measurement; xy is not inferred from rigid-link origins or any bounding box.
"""
import json
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
OUT=Path(__file__).parent/'results/azimuth'
d=json.loads((OUT/'prop_levels.json').read_text())
ppm=float(np.median([v['ppm'] for v in d['views']]))*(1.2/.85)*.5
pixels={'back_left_prop':[212.,225.],'back_right_prop':[212.,414.],
        'front_left_prop':[416.,224.],'front_right_prop':[417.,414.]}
side_axis={'back_left_prop':817.,'back_right_prop':550.,'front_left_prop':728.,'front_right_prop':467.}
im=Image.open(OUT/'gap_top_view.png');draw=ImageDraw.Draw(im)
for p in d['props']:
    u,v=pixels[p['name']]
    p.update(x=(u-319.5)/ppm,y=(319.5-v)/ppm,top_hub_pixel=[u,v],
        manual_pixel_uncertainty=3,xy_uncertainty_m=3/ppm,
        side20_axis_u_manual=side_axis[p['name']])
    measured=next(x for x in d['views'][0]['props'] if x['name']==p['name'])
    p['side20_axis_v']=measured['v']
    p['side20_visible_span_px']=measured['span_px']
    draw.ellipse((u-4,v-4,u+4,v+4),outline='red',width=2)
    draw.text((u-70,v-30),p['name'],fill='red')
d['xy_method']='manually verified top-view hub pixels; scale transferred from measured orthographic side calibration'
d['top_scale_px_per_m']=ppm
d['method']='pixel metrology; automatic z, explicit manual occluded-hub xy correction, no bbox'
mid=(min(p['z'] for p in d['props'])+max(p['z'] for p in d['props']))/2
upper=[p for p in d['props'] if p['z']>mid];lower=[p for p in d['props'] if p['z']<=mid]
d['upper_mean_z']=float(np.mean([p['z'] for p in upper]))
d['lower_mean_z']=float(np.mean([p['z'] for p in lower]))
d['mean_layer_difference']=d['upper_mean_z']-d['lower_mean_z']
(OUT/'prop_levels_centers.json').write_text(json.dumps(d,indent=2),encoding='utf-8')
im.save(OUT/'top_hubs_annotated.png')
print(json.dumps(d['props'],indent=2))
