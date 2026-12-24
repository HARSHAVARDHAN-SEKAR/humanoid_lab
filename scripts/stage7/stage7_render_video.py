#!/usr/bin/env python3
"""Render truthful Stage 7 MuJoCo robot poses recorded by stage7_experiment.py.

Offline *visual replay* of the actual simulation state; does not re-run the
physics and does not recreate contacts. Annotated force/CoM/contact data come
from the matching CSV. No video is produced for unexecuted stages.
"""
from __future__ import annotations
import argparse
import csv
import math
import subprocess
from pathlib import Path
import numpy as np


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--run-dir',type=Path,required=True)
    ap.add_argument('--model',type=Path,required=True)
    ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--fps',type=int,default=30)
    args=ap.parse_args()
    if not 10<=args.fps<=60: ap.error('fps must be 10-60')
    from PIL import Image,ImageDraw,ImageFont
    import mujoco
    with np.load(args.run_dir/'stage7_qpos.npz',allow_pickle=False) as z:
        qpos=z['qpos'];t=z['time_s'];ph=z['phase']
    with (args.run_dir/'stage7_timeseries.csv').open(newline='',encoding='utf-8') as f:
        records=list(csv.DictReader(f))
    if not (len(qpos)==len(records)==len(t)==len(ph)) or qpos.shape[1]!=19:
        raise ValueError('Pose/CSV mismatch or invalid free-base qpos shape; rerun Stage 7')
    if any(str(ph[i])!=records[i]['phase'] for i in range(len(t))):
        raise ValueError('Pose phases do not match time-series CSV')
    model=mujoco.MjModel.from_xml_path(str(args.model))
    if model.nq!=19:raise ValueError('Renderer requires free-floating 19-qpos model')
    data=mujoco.MjData(model)
    model.vis.global_.offwidth=1200
    model.vis.global_.offheight=800
    camera=mujoco.MjvCamera()
    camera.type=mujoco.mjtCamera.mjCAMERA_FREE
    camera.lookat[:]=[0.01,0.02,0.50]
    camera.azimuth=142
    camera.elevation=-12
    camera.distance=1.85
    width,height,strip=960,540,100
    try: font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',20)
    except OSError: font=ImageFont.load_default()
    try: small=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',16)
    except OSError: small=ImageFont.load_default()
    import json
    summary=json.loads((args.run_dir/'stage7_summary.json').read_text())
    groups=[('7A - BACKWARD PUSH',[i for i,p in enumerate(ph) if p.startswith('7A_')], 'A'),
            ('7B - LATERAL WEIGHT SHIFT',[i for i,p in enumerate(ph) if p=='7B_SHIFT'],'B'),
            ('7C - SINGLE-SUPPORT LIFT',[i for i,p in enumerate(ph) if p=='7C_LIFT'],'C'),
            ('7D - SWING / TOUCHDOWN',[i for i,p in enumerate(ph) if p.startswith('7D_')],'D')]
    groups=[g for g in groups if g[1]]
    if not groups:raise ValueError('No recorded Stage 7 phases')
    args.output.parent.mkdir(parents=True,exist_ok=True)
    cmd=['ffmpeg','-hide_banner','-loglevel','error','-y','-f','rawvideo',
         '-pixel_format','rgb24','-video_size',f'{width}x{height+strip}',
         '-framerate',str(args.fps),'-i','pipe:0','-an','-c:v','libx264',
         '-preset','veryfast','-crf','25','-pix_fmt','yuv420p',
         '-movflags','+faststart',str(args.output)]
    proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,stderr=subprocess.PIPE)
    n_frames=0
    try:
        with mujoco.Renderer(model,width=width,height=height) as renderer:
            for title,indices,key in groups:
                sample_times=t[indices]
                # Time resets between the 7A and 7B independent plants.
                sample_dt=max(0.001,float(np.median(np.diff(sample_times)))) if len(sample_times)>1 else .01
                target_times=np.arange(sample_times[0],sample_times[-1]+sample_dt/2,1.0/args.fps)
                idx_array=np.asarray(indices,dtype=int)
                print(f'Rendering {title}: {len(target_times)} video frames, observed status={summary.get(key)}',flush=True)
                for target in target_times:
                    j=min(len(indices)-1,int(np.searchsorted(sample_times,target,side='left')))
                    idx=int(idx_array[j]); row=records[idx]
                    data.qpos[:]=qpos[idx]
                    mujoco.mj_forward(model,data)
                    renderer.update_scene(data,camera=camera)
                    rgb=renderer.render()
                    frame=Image.new('RGB',(width,height+strip),(14,20,30))
                    frame.paste(Image.fromarray(rgb),(0,0))
                    dr=ImageDraw.Draw(frame)
                    dr.rectangle((0,0,width,52),fill=(14,20,30))
                    dr.text((18,10),'HUMANOID-LAB   |   ROS 2 + MuJoCo   |   SIMULATION',font=font,fill=(245,247,250))
                    status=summary.get(key,'UNKNOWN')
                    dr.text((width-145,14),f'{key}: {status}',font=small,fill=(255,183,112) if status=='FAIL' else (190,232,206))
                    dr.rectangle((0,height,width,height+strip),fill=(14,20,30))
                    com_y=1000*float(row['com_y_m'])
                    left=100*float(row['left_load_fraction'])
                    tilt=float(row['torso_tilt_deg'])
                    poly='VALID' if int(row['support_valid']) else 'DEGENERATE'
                    dr.text((18,height+5),title,font=font,fill=(220,235,248))
                    dr.text((18,height+39),f'sim t={float(row["time_s"]):.2f}s   CoM Y={com_y:+.1f} mm   Left load={left:.1f}%',font=small,fill=(220,235,248))
                    dr.text((18,height+66),f'Torso tilt={tilt:.2f} deg   Contact polygon={poly}   Phase={row["phase"]}',font=small,fill=(220,235,248))
                    proc.stdin.write(frame.tobytes())
                    n_frames+=1
        proc.stdin.close()
        err=proc.stderr.read().decode('utf-8','replace')
        rc=proc.wait()
        if rc:raise RuntimeError(f'ffmpeg failed ({rc}): {err[-1500:]}')
    except BaseException:
        if proc.poll() is None:proc.kill()
        proc.wait()
        raise
    print(f'Created {args.output} ({n_frames} frames)')
    print('CAUTION: This video is a visual replay of captured MuJoCo qpos, not a second physics run.')
    print('Unexecuted stages have no animation, and failed stages remain labeled FAIL.')

if __name__=='__main__':main()
