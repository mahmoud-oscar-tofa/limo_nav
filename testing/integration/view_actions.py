"""One real scanner observation or one detector overlay for the SSH viewer."""
import math
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def detect(jpeg):
    bgr = cv2.imdecode(np.frombuffer(jpeg,np.uint8),cv2.IMREAD_COLOR)
    bgr = cv2.resize(bgr,(640,480))
    raw = cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB).tobytes()
    process = subprocess.run(['bash',str(HERE/'box_gpu.sh')],input=raw,stdout=subprocess.PIPE,timeout=80,check=True)
    detection = json.loads(process.stdout)
    if detection['rgb_sha256'] != hashlib.sha256(raw).hexdigest():
        raise ValueError('detector frame mismatch')
    for candidate in detection['candidates']:
        x,y,u,v = map(round,candidate['box'])
        cv2.rectangle(bgr,(x,y),(u,v),(0,195,255),3)
        cv2.putText(bgr,'Box candidate {:.2f}'.format(candidate['score']),(max(1,x),max(22,y-4)),
                    cv2.FONT_HERSHEY_SIMPLEX,.6,(0,195,255),2)
    return bgr, dict(result=detection['status'],candidates=len(detection['candidates']))


def local_map():
    folder = ROOT/'PROJECT_RECOVERY/experiments/EXP_SCAN_WIDTH_023'
    # The scanner claim checks the real device and rejects any active camera/base/scanner owner.
    run = Path(tempfile.mkdtemp(prefix='live-view-',dir=str(folder)))
    with (run/'scan.json').open('x') as out, (run/'scan.stderr').open('x') as err:
        try:
            subprocess.run(['bash',str(folder/'run.sh'),'capture-approved',str(run)],cwd=ROOT,
                           stdout=out,stderr=err,check=True,timeout=42)
        finally:
            subprocess.run([sys.executable,'-B',str(folder/'close.py'),str(run)],cwd=ROOT,
                           stdout=subprocess.DEVNULL,check=True,timeout=12)
    observation=json.loads((run/'scan.json').read_text())
    return render_map(observation)


def render_map(observation):
    if not observation['physical_scan_passed'] or not observation['rows']:
        raise ValueError('incomplete physical scan')
    row=observation['rows'][-1]
    img=np.full((501,501,3),145,np.uint8)
    hits=[]
    for i,r in enumerate(row['ranges_m']):
        if r is None or not row['range_min'] <= r <= row['range_max']:
            continue
        a=row['angle_min']+i*row['angle_increment']
        x=250-round(50*r*math.sin(a)); y=250-round(50*r*math.cos(a))
        cv2.line(img,(250,250),(x,y),(250,250,250),1)
        if 0<=x<501 and 0<=y<501:
            hits.append((x,y))
    for point in hits:
        cv2.circle(img,point,2,(25,25,25),-1)
    cv2.arrowedLine(img,(250,250),(250,235),(20,105,205),2)
    return img,dict(frame=row['frame_id'],metres_per_pixel=.02,scan_stamp_ns=row['stamp_ns'],
                    visible_hits=len(hits),legend='Forward up. Dark = return, white = measured ray, gray = unknown.')
