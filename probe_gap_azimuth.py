"""Gap from the calibrated top render: +x right=0deg, +y up=90deg."""
from pathlib import Path
import json
import numpy as np
from PIL import Image,ImageDraw
OUT=Path(__file__).parent/'results'/'azimuth'

def main():
    image=np.array(Image.open(OUT/'gap_top_view.png').convert('RGB'))
    y,x=np.indices(image.shape[:2]);cx=(image.shape[1]-1)/2;cy=(image.shape[0]-1)/2
    dx=(x-cx)*.85/image.shape[1];dy=(cy-y)*.85/image.shape[0]
    r=np.hypot(dx,dy);angle=np.degrees(np.arctan2(dy,dx))%360
    # Color-independent contrast against white corner background.
    bg=np.median(np.array([image[5,5],image[-6,5],image[5,-6],image[-6,-6]]),axis=0)
    frame=np.linalg.norm(image.astype(float)-bg,axis=2)>35
    annulus=(r>=.20)&(r<=.31)
    bucket=(angle//10).astype(int)
    counts=np.bincount(bucket[frame&annulus],minlength=36)
    low=counts<.2*np.median(counts[counts>0])
    starts=[i for i in range(36) if low[i] and not low[(i-1)%36]]
    runs=[]
    for start in starts:
        length=1
        while length<36 and low[(start+length)%36]:length+=1
        runs.append(dict(start_deg=start*10,end_deg=((start+length)*10)%360,
                         width_deg=length*10,center_deg=(start*10+length*5)%360))
    if not runs:raise RuntimeError('No supported gap; inspect top image, do not invent a center')
    runs.sort(key=lambda r:r['width_deg'],reverse=True)
    if len(runs)>1 and runs[1]['width_deg']>=runs[0]['width_deg']:
        raise RuntimeError('Ambiguous openings '+str(runs))
    report=dict(gap=runs[0],other_candidates=runs[1:],counts=counts.tolist(),
                convention='+x=0, +y=90, CCW positive in body frame',
                annulus_m=[.20,.31],angular_bin_deg=10,quantization_uncertainty_deg=5,
                note='gap aperture in top projection, not a 3D swept-arm clearance certificate')
    (OUT/'gap.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    Image.fromarray((frame&annulus).astype('uint8')*255).save(OUT/'gap_top_mask.png')
    marked=Image.fromarray(image);draw=ImageDraw.Draw(marked)
    for boundary in [runs[0]['start_deg'],runs[0]['end_deg']]:
        a=np.radians(boundary);draw.line((cx,cy,cx+230*np.cos(a),cy-230*np.sin(a)),fill='red',width=2)
    marked.save(OUT/'gap_top_annotated.png')
    print(json.dumps(report,indent=2))

if __name__=='__main__':main()
