#!/usr/bin/env python3
"""HUMANOID-LAB Stage 7 A-D: one-command ROS 2/MuJoCo gated experiment.

PROTOTYPE: a separate ROS 2 experimental node owns a MuJoCo simulation
and its actuators. It does not launch /mujoco_bridge or Stage 6 controllers;
never run two command owners against one plant. Do not equate scheduled
commands with a validated unsupported step.

Usage (inside official Docker image):
  python3 /stage7/stage7_experiment.py --model /models/humanoid_biped.xml \
      --output-dir /results/stage7_run --ros

Part 7A repeats a DIAGNOSTIC backward push in a fresh simulator and logs all
solver contact points and loads. Part 7B-D run a second, freshly initialized
simulator with evidence-gated weight shift -> foot lift -> step and touchdown.
If B fails, C and D are NOT_RUN; if C fails D is NOT_RUN.
"""
from __future__ import annotations
import argparse
import csv
import json
import math
import os
from pathlib import Path
import sys
import time

import mujoco
import numpy as np
from stage7_math import clamp, smoothstep, rate_limit, polygon_metrics, weighted_cop, l2_damped_ik, LateralRollPI

G = 9.81
DT = 0.010
JOINT_TYPES = ('hip_yaw','hip_roll','hip_pitch','knee_pitch','ankle_pitch','ankle_roll')
JOINT_NAMES = [f'{side}_{part}_joint' for side in ('right','left') for part in JOINT_TYPES]


def jsonsafe(v):
    if isinstance(v, dict): return {k:jsonsafe(val) for k,val in v.items()}
    if isinstance(v, (list,tuple)): return [jsonsafe(a) for a in v]
    if isinstance(v, (np.integer,np.floating)): return float(v)
    if isinstance(v, np.ndarray): return jsonsafe(v.tolist())
    if isinstance(v, float) and not math.isfinite(v): return None
    return v


class Plant:
    """Dedicated full free-base MuJoCo plant. This is not Stage 6 bridge."""
    def __init__(self, path):
        self.model = mujoco.MjModel.from_xml_path(str(path))
        self.data = mujoco.MjData(self.model)
        if (self.model.nq, self.model.nv, self.model.nu) != (19,18,12):
            raise RuntimeError('Stage 7 requires free-base (nq,nv,nu)=(19,18,12)')
        self.mass = float(np.sum(self.model.body_mass))
        self.floor = self.obj(mujoco.mjtObj.mjOBJ_GEOM,'floor')
        self.foot_geoms = {side:self.obj(mujoco.mjtObj.mjOBJ_GEOM,f'{side}_foot_geom') for side in ('left','right')}
        self.foot_sites = {side:self.obj(mujoco.mjtObj.mjOBJ_SITE,f'{side}_foot_site') for side in ('left','right')}
        self.torso = self.obj(mujoco.mjtObj.mjOBJ_BODY,'torso')
        self.qadr={};self.dadr={};self.act={};self.limits={}
        for jname in JOINT_NAMES:
            j=self.obj(mujoco.mjtObj.mjOBJ_JOINT,jname)
            a=self.obj(mujoco.mjtObj.mjOBJ_ACTUATOR,jname.replace('_joint','_act'))
            self.qadr[jname]=int(self.model.jnt_qposadr[j]);self.dadr[jname]=int(self.model.jnt_dofadr[j]);self.act[jname]=a
            lo,hi=self.model.jnt_range[j];self.limits[jname]=(float(lo),float(hi))
        # Match the tested bridge's initialization: hip->ankle relative z=-0.55m.
        knee=math.acos(clamp((.55**2-.3**2-.3**2)/(2*.3*.3),-1,1))
        hip=-knee/2.0
        ankle=-(hip+knee)
        self.nominal={j:0.0 for j in JOINT_NAMES}
        for side in ('right','left'):
            self.nominal[f'{side}_hip_pitch_joint']=hip
            self.nominal[f'{side}_knee_pitch_joint']=knee
            self.nominal[f'{side}_ankle_pitch_joint']=ankle
        self.cmd=dict(self.nominal)
        self.data.qpos[:7]=[0.,0.,.58,1.,0.,0.,0.]
        for j,val in self.nominal.items():self.data.qpos[self.qadr[j]]=val
        self.apply(self.cmd)
        mujoco.mj_forward(self.model,self.data)
        self.prev_com=None
        self.vcom=np.zeros(3)
        self.com_ref=None
        self.last_roll=0.0
        self.roll_pi=LateralRollPI()
        self.target_y_ref=float("nan")
        self.swing_origin=None
        self.steps_per_tick=round(DT/self.model.opt.timestep)
        if self.steps_per_tick<1 or abs(self.steps_per_tick*self.model.opt.timestep-DT)>1e-8:
            raise RuntimeError('Model timestep must divide 0.010 s exactly')

    def obj(self,kind,name):
        result=mujoco.mj_name2id(self.model,kind,name)
        if result<0:raise ValueError(f'Missing model object: {name}')
        return result

    def apply(self,targets):
        for j,val in targets.items():
            if not math.isfinite(val):raise ValueError(f'Nonfinite command {j}')
            lo,hi=self.limits[j];a=self.act[j]
            ctrl_lo,ctrl_hi=self.model.actuator_ctrlrange[a]
            self.data.ctrl[a]=clamp(val,max(lo,float(ctrl_lo)),min(hi,float(ctrl_hi)))
        self.cmd=dict(targets)

    def step(self,push_force=0.0):
        for _ in range(self.steps_per_tick):
            self.data.xfrc_applied[self.torso,:]=0.0
            self.data.xfrc_applied[self.torso,0]=float(push_force)
            mujoco.mj_step(self.model,self.data)
        self.data.xfrc_applied[self.torso,:]=0.0

    def measure(self,phase):
        d=self.data;m=self.model
        com=np.sum(m.body_mass[:,None]*d.xipos,axis=0)/self.mass
        if self.prev_com is not None:
            raw=(com-self.prev_com)/DT
            self.vcom=.8*self.vcom+.2*raw
        self.prev_com=com.copy()
        if self.com_ref is None:self.com_ref=com.copy()
        loads={'left':0.0,'right':0.0};contacts=[]
        for i in range(d.ncon):
            c=d.contact[i]
            a,b=int(c.geom1),int(c.geom2)
            if self.floor not in (a,b) or c.efc_address<0:continue
            other=b if a==self.floor else a
            side=next((side for side,gid in self.foot_geoms.items() if gid==other),None)
            if side is None:continue
            wrench=np.zeros(6,dtype=float)
            mujoco.mj_contactForce(m,d,i,wrench)
            f=float(wrench[0])
            if not math.isfinite(f) or f<=.1:continue
            loads[side]+=f
            contacts.append({'side':side,'xyz':[float(v) for v in c.pos],'normal_n':f,'frame_force6':[float(v) for v in wrench]})
        support=polygon_metrics([c['xyz'][:2] for c in contacts],com[:2])
        cop=weighted_cop(contacts)
        feet={side:[float(v) for v in d.site_xpos[sid]] for side,sid in self.foot_sites.items()}
        pitches={}
        for side,sid in self.foot_sites.items():
            R=d.site_xmat[sid].reshape(3,3)
            pitches[side]=math.degrees(math.atan2(-R[2,0],math.hypot(R[0,0],R[1,0])))
        R=d.xmat[self.torso].reshape(3,3)
        tilt=math.degrees(math.acos(clamp(float(R[2,2]),-1,1)))
        ftotal=loads['left']+loads['right']
        row={
            'time_s':round(float(d.time),5),'phase':phase,
            'com_x_m':float(com[0]),'com_y_m':float(com[1]),'com_z_m':float(com[2]),
            'com_vx_mps':float(self.vcom[0]),'com_vy_mps':float(self.vcom[1]),
            'torso_x_m':float(d.xpos[self.torso,0]),'torso_y_m':float(d.xpos[self.torso,1]),
            'torso_z_m':float(d.xpos[self.torso,2]),'torso_tilt_deg':tilt,
            'left_force_n':loads['left'],'right_force_n':loads['right'],
            'left_load_fraction':loads['left']/ftotal if ftotal>.001 else 0.0,
            'n_loaded_contacts':len(contacts),'support_valid':int(support['valid']),
            'support_area_m2':float(support['area_m2']),
            'support_margin_m':float(support['margin_m']) if support['margin_m'] is not None else float('nan'),
            'cop_x_m':float(cop[0]),'cop_y_m':float(cop[1]),
            'right_foot_x_m':feet['right'][0],'right_foot_y_m':feet['right'][1],'right_foot_z_m':feet['right'][2],
            'left_foot_x_m':feet['left'][0],'left_foot_y_m':feet['left'][1],'left_foot_z_m':feet['left'][2],
            'right_foot_pitch_deg':pitches['right'],'left_foot_pitch_deg':pitches['left'],
            'roll_command_rad':float(self.last_roll),
            'roll_desired_rad':float(self.roll_pi.last_desired),
            'roll_integral_term_rad':float(self.roll_pi.last_integral_term),
            'roll_error_m':float(self.roll_pi.last_error),
            'roll_saturated':int(self.roll_pi.saturated),
            'target_y_ref_m':float(self.target_y_ref) if math.isfinite(self.target_y_ref) else float('nan'),
        }
        return row,contacts

    def guard(self,row):
        values=[row[k] for k in ('torso_z_m','torso_tilt_deg','com_x_m','com_y_m','left_force_n','right_force_n')]
        if not all(math.isfinite(v) for v in values):return 'Nonfinite simulation state'
        if row['torso_z_m']<.43:return f'Torso fell below 0.43 m ({row["torso_z_m"]:.3f} m)'
        if row['torso_tilt_deg']>24:return f'Torso tilted {row["torso_tilt_deg"]:.1f} degrees (>24)'
        if not np.all(np.isfinite(self.data.qpos)) or not np.all(np.isfinite(self.data.qvel)):
            return 'Nonfinite generalized state'
        return None

    def control_stand(self,row,target_y=None,swing_xyz=None):
        """Exploratory ankle pitch + opposing hip/ankle roll references.

        Roll signs follow MJCF mirrored roll axes. Not a proven whole-body
        controller. Foot x/z resolved-rate IK is applied only in swing phases.
        """
        targets=dict(self.nominal)
        dx=float(row['com_x_m']-self.com_ref[0])
        vx=float(row['com_vx_mps'])
        desired_pitch=clamp(-(2.5*dx+.35*vx),-.12,.12)
        self.pitch=rate_limit(getattr(self,'pitch',0.0),desired_pitch,1.0,DT)
        if target_y is not None:
            self.target_y_ref=float(target_y)
            self.last_roll=self.roll_pi.update(
                target_y=target_y,com_y=float(row['com_y_m']),
                com_vy=float(row['com_vy_mps']),dt=DT)
        r=self.last_roll
        targets['right_hip_roll_joint']=-r
        targets['left_hip_roll_joint']=r
        targets['right_ankle_roll_joint']=r
        targets['left_ankle_roll_joint']=-r
        targets['left_ankle_pitch_joint']+=self.pitch
        targets['right_ankle_pitch_joint']+=self.pitch if swing_xyz is None else 0.0
        if swing_xyz is not None:
            # 2D resolved-rate IK in world X/Z. The torso stays free and moves
            # under physics; therefore recompute the site Jacobian every tick.
            jacp=np.zeros((3,self.model.nv)); jacr=np.zeros((3,self.model.nv))
            mujoco.mj_jacSite(self.model,self.data,jacp,jacr,self.foot_sites['right'])
            names=[f'right_{s}_joint' for s in ('hip_pitch','knee_pitch','ankle_pitch')]
            dofs=[self.dadr[n] for n in names]
            site=self.data.site_xpos[self.foot_sites['right']]
            e=np.asarray([swing_xyz[0]-site[0],swing_xyz[2]-site[2]])
            # Mild resolved-rate damping avoids large commands near singularities.
            dq=l2_damped_ik(jacp[[0,2]][:,dofs],e,damping=.055)
            for j,d in zip(names,dq):
                ref=float(self.data.qpos[self.qadr[j]])+clamp(1.2*float(d),-.035,.035)
                targets[j]=rate_limit(self.cmd[j],ref,1.4,DT)
        for j in JOINT_NAMES:
            lo,hi=self.limits[j]
            targets[j]=clamp(targets[j],lo,hi)
        self.apply(targets)


class Telemetry:
    def __init__(self,enabled):
        self.node=None
        if not enabled:return
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import String, Float64MultiArray, Bool
        from geometry_msgs.msg import PointStamped
        rclpy.init()
        self.rclpy=rclpy
        self.String=String;self.Float64MultiArray=Float64MultiArray;self.Bool=Bool;self.PointStamped=PointStamped
        self.node=Node('stage7_experiment')
        self.pub_phase=self.node.create_publisher(String,'/stage7/phase',10)
        self.pub_loads=self.node.create_publisher(Float64MultiArray,'/stage7/foot_loads_n',10)
        self.pub_com=self.node.create_publisher(PointStamped,'/stage7/com_position',10)
        self.pub_support=self.node.create_publisher(Bool,'/stage7/support_polygon_valid',10)
    def send(self,row):
        if self.node is None:return
        a=self.String();a.data=row['phase'];self.pub_phase.publish(a)
        b=self.Float64MultiArray();b.data=[row['left_force_n'],row['right_force_n']];self.pub_loads.publish(b)
        c=self.PointStamped();c.header.frame_id='world';c.header.stamp=self.node.get_clock().now().to_msg()
        c.point.x=row['com_x_m'];c.point.y=row['com_y_m'];c.point.z=row['com_z_m'];self.pub_com.publish(c)
        d=self.Bool();d.data=bool(row['support_valid']);self.pub_support.publish(d)
        self.rclpy.spin_once(self.node,timeout_sec=0.0)
    def close(self):
        if self.node is not None:
            self.node.destroy_node()
            if self.rclpy.ok():self.rclpy.shutdown()


class Store:
    def __init__(self,out):
        out.mkdir(parents=True,exist_ok=True)
        self.out=out
        self.csvfile=(out/'stage7_timeseries.csv').open('w',newline='',encoding='utf-8')
        self.writer=None
        self.contactsfile=(out/'stage7_contacts.jsonl').open('w',encoding='utf-8')
        self.n=0
        self.by_phase={}
        # Captured full simulator state is for OFFLINE VIDEO / validation only.
        # The controller never reads this list as feedback.
        self.qpos_frames=[]
        self.qpos_times=[]
        self.qpos_phases=[]
    def add(self,row,contacts,qpos):
        if self.writer is None:
            self.writer=csv.DictWriter(self.csvfile,fieldnames=list(row.keys()))
            self.writer.writeheader()
        self.writer.writerow(row)
        self.contactsfile.write(json.dumps({'time_s':row['time_s'],'phase':row['phase'],
                  'polygon_valid':bool(row['support_valid']),'area_m2':row['support_area_m2'],
                  'contact_points':contacts},allow_nan=False)+'\n')
        self.n+=1
        self.by_phase.setdefault(row['phase'],[]).append(row)
        qpos=np.asarray(qpos,dtype=np.float64)
        if qpos.shape!=(19,) or not np.isfinite(qpos).all():
            raise ValueError('Expected finite 19-element free-base qpos for replay')
        self.qpos_frames.append(qpos.copy())
        self.qpos_times.append(float(row['time_s']))
        self.qpos_phases.append(str(row['phase']))
    def close(self):
        self.csvfile.flush();self.csvfile.close()
        self.contactsfile.flush();self.contactsfile.close()
        if self.qpos_frames:
            # Never call this data an independent physics rollout: qpos is
            # sampled from the actual MuJoCo simulation performed above.
            np.savez_compressed(self.out/'stage7_qpos.npz',
                qpos=np.stack(self.qpos_frames),
                time_s=np.asarray(self.qpos_times,dtype=np.float64),
                phase=np.asarray(self.qpos_phases,dtype='U24'))


def mean(rows,key):
    if not rows:return float('nan')
    return sum(float(r[key]) for r in rows)/len(rows)


def last_rows(rows,sec=.5):
    if not rows:return []
    cutoff=rows[-1]['time_s']-sec
    return [r for r in rows if r['time_s']>=cutoff]


def run(args):
    out=Path(args.output_dir).expanduser().resolve()
    logger=Store(out)
    telemetry=Telemetry(args.ros)
    summary={
        'scope':'Simulation-only provisional Stage 7 A-D experiment; ROS node embeds its own MuJoCo plant',
        'architecture_note':'Separate experimental ROS2/MuJoCo node; not the existing Stage6 bridge or a whole-body torque controller',
        'A':'NOT_RUN','B':'NOT_RUN','C':'NOT_RUN','D':'NOT_RUN',
        'observations':{},'failure_reason':None,'completed':False,
        'artifacts':['stage7_timeseries.csv','stage7_contacts.jsonl','stage7_summary.json','stage7_qpos.npz'],
        'criteria':'Experimental development gates, not validated hardware safety limits',
    }
    start=time.monotonic()

    def take(plant,phase,push=0):
        plant.step(push_force=push)
        row,cs=plant.measure(phase)
        logger.add(row,cs,plant.data.qpos)
        if logger.n%10==0:telemetry.send(row)
        if args.realtime:time.sleep(DT)
        fault=plant.guard(row)
        if fault:raise RuntimeError(fault)
        return row

    try:
        # Separate diagnostic trial A. Recreate baseline and inject backward
        # force over 0.1 simulated seconds. Do NOT demand it reproduce Stage6L.
        a=Plant(args.model)
        row,_=a.measure('A_INIT')
        print('7A: recording baseline / -40N push / detailed contacts',flush=True)
        a_error=None
        for tick in range(640):
            if tick>0:
                a.control_stand(row,target_y=None)
            force=-40.0 if 200<=tick<210 else 0.0
            try:
                row=take(a,'7A_PUSH' if force else ('7A_RECOVERY' if tick>=210 else '7A_BASELINE'),force)
            except RuntimeError as exc:
                # A is diagnostic and runs in its own simulator. A fall or
                # excessive tilt does not prevent an independent 7B test.
                a_error=str(exc)
                print('7A diagnostic stopped early:',a_error,flush=True)
                break
        diagnostics=logger.by_phase.get('7A_RECOVERY',[])
        invalid=[r for r in diagnostics if not r['support_valid']]
        summary['A']='RECORDED_PARTIAL' if a_error else 'RECORDED'
        summary['observations']['7A']={
            'recorded_samples':sum(len(v) for k,v in logger.by_phase.items() if k.startswith('7A_')),'postpush_samples':len(diagnostics),
            'early_stop_reason':a_error,
            'invalid_support_samples':len(invalid),
            'min_valid_margin_m':min((r['support_margin_m'] for r in diagnostics if r['support_valid']),default=None),
            'first_invalid_time_s':invalid[0]['time_s'] if invalid else None,
            'last_invalid_time_s':invalid[-1]['time_s'] if invalid else None,
            'note':'A is a diagnostic run. It is NOT the historic Stage 6L test and may differ.'
        }
        print('7A: saved contact-level diagnostic; invalid postpush samples:',len(invalid),flush=True)

        # Fresh plant for 7B-D. No leftover disturbance from A.
        p=Plant(args.model)
        row,_=p.measure('BCD_INIT')
        print('7B: settling, then shifting CoM left in free-base MuJoCo',flush=True)
        for tick in range(200):
            if tick>0:p.control_stand(row,target_y=float(p.com_ref[1]))
            row=take(p,'SETTLE')
        origin_y=float(p.com_ref[1])
        desired_y=origin_y+args.shift_y_m
        for tick in range(args.shift_ticks):
            ref=origin_y+args.shift_y_m*smoothstep((tick+1)/220.0)
            p.control_stand(row,target_y=ref)
            row=take(p,'7B_SHIFT')
        b_rows=logger.by_phase['7B_SHIFT']
        b_end=last_rows(b_rows,.50)
        b_left=mean(b_end,'left_load_fraction')
        b_shift=mean(b_end,'com_y_m')-origin_y
        b_tilt=max(float(r['torso_tilt_deg']) for r in b_end)
        b_support=sum(r['support_valid'] for r in b_end)/len(b_end)
        b_max_tilt_all=max(float(r['torso_tilt_deg']) for r in b_rows)
        b_support_all=sum(r['support_valid'] for r in b_rows)/len(b_rows)
        b_right_load=mean(b_end,'right_force_n')
        summary['observations']['7B']={
            'left_load_fraction_mean_last_0p5s':b_left,'com_y_shift_m_last_0p5s':b_shift,
            'max_torso_tilt_deg_last_0p5s':b_tilt,'valid_polygon_ratio_last_0p5s':b_support,
            'requested_shift_m':args.shift_y_m,
            'shift_duration_s':args.shift_ticks*DT,
            'max_torso_tilt_deg_all_shift':b_max_tilt_all,
            'valid_polygon_ratio_all_shift':b_support_all,
            'right_force_n_mean_last_0p5s':b_right_load,
            'roll_command_rad_mean_last_0p5s':mean(b_end,'roll_command_rad'),
            'roll_integral_term_rad_mean_last_0p5s':mean(b_end,'roll_integral_term_rad'),
            'roll_saturated_fraction_last_0p5s':mean(b_end,'roll_saturated'),
            'com_y_error_m_mean_last_0p5s':mean(b_end,'roll_error_m')}
        success_b=(b_left>=.70 and b_shift>=.025 and b_tilt<12 and b_support>=.95
                   and b_max_tilt_all<12 and b_support_all>=.95
                   and b_right_load>=20.0)
        summary['B']='PASS' if success_b else 'FAIL'
        print(f'7B {summary["B"]}: left load ratio={b_left:.3f}, CoM shift={b_shift:.3f} m, polygon ratio={b_support:.3f}, roll={mean(b_end,"roll_command_rad"):.3f} rad, integral={mean(b_end,"roll_integral_term_rad"):.3f} rad',flush=True)
        if not success_b:
            summary['failure_reason']='Weight-transfer acceptance gate failed; NOT attempting foot lift or step'
            return summary

        # 7C: lift the right foot at its *measured* world location. No world
        # fixture; still monitor load loss and torso stability.
        p.swing_origin=np.array(p.data.site_xpos[p.foot_sites['right']],dtype=float).copy()
        lift_origin=p.swing_origin.copy()
        print('7C: attempting a 25mm right-foot lift after verified weight shift',flush=True)
        for tick in range(170):
            s=smoothstep((tick+1)/100.0)
            target=lift_origin.copy()
            target[2]+=.025*s
            p.control_stand(row,target_y=desired_y,swing_xyz=target)
            row=take(p,'7C_LIFT')
        c_rows=last_rows(logger.by_phase['7C_LIFT'],.5)
        c_z=mean(c_rows,'right_foot_z_m')-float(lift_origin[2])
        c_right=mean(c_rows,'right_force_n')
        c_left=mean(c_rows,'left_force_n')
        c_tilt=max(r['torso_tilt_deg'] for r in c_rows)
        summary['observations']['7C']={
            'right_foot_lift_m':c_z,'right_normal_load_mean_n':c_right,
            'left_normal_load_mean_n':c_left,'max_tilt_deg':c_tilt}
        success_c=(c_z>=.015 and c_right<=15 and c_left>=80 and c_tilt<12)
        summary['C']='PASS' if success_c else 'FAIL'
        print(f'7C {summary["C"]}: measured lift={c_z:.3f} m, right force={c_right:.1f} N, left force={c_left:.1f} N',flush=True)
        if not success_c:
            summary['failure_reason']='Single-support acceptance gate failed; NOT attempting step advance'
            return summary

        # 7D: translate lifted right foot forward, lower it, and redistribute
        # load. This is a commanded exploratory step subject to measurement.
        print('7D: attempting a 50mm forward swing + contact-confirmed touchdown',flush=True)
        for tick in range(120):
            target=lift_origin.copy();target[0]+=.05*smoothstep((tick+1)/120);target[2]+=.025
            p.control_stand(row,target_y=desired_y,swing_xyz=target)
            row=take(p,'7D_ADVANCE')
        for tick in range(120):
            target=lift_origin.copy();target[0]+=.05;target[2]+=.025*(1-smoothstep((tick+1)/120))
            p.control_stand(row,target_y=desired_y,swing_xyz=target)
            row=take(p,'7D_LOWER')
        for tick in range(150):
            target=lift_origin.copy();target[0]+=.05
            yref=desired_y+(origin_y-desired_y)*smoothstep((tick+1)/150)
            p.control_stand(row,target_y=yref,swing_xyz=target)
            row=take(p,'7D_SETTLE')
        d_rows=last_rows(logger.by_phase['7D_SETTLE'],.5)
        d_dx=mean(d_rows,'right_foot_x_m')-float(lift_origin[0])
        d_right=mean(d_rows,'right_force_n')
        d_left=mean(d_rows,'left_force_n')
        d_tilt=max(r['torso_tilt_deg'] for r in d_rows)
        d_valid=sum(r['support_valid'] for r in d_rows)/len(d_rows)
        summary['observations']['7D']={
            'measured_right_foot_advance_m':d_dx,
            'right_foot_normal_load_mean_n':d_right,
            'left_foot_normal_load_mean_n':d_left,
            'max_torso_tilt_deg':d_tilt,'valid_support_ratio':d_valid,
            'note':'A pass is only a single simulated transition, not repeatable walking.'}
        success_d=(d_dx>=.025 and d_right>=20 and d_left>=20 and d_tilt<12 and d_valid>=.95)
        summary['D']='PASS' if success_d else 'FAIL'
        if not success_d:summary['failure_reason']='Foot advance, contact-confirmation, or stability gate failed'
        print(f'7D {summary["D"]}: measured step={d_dx:.3f} m, right load={d_right:.1f}N, valid fraction={d_valid:.3f}',flush=True)
        return summary
    except (KeyboardInterrupt,RuntimeError,ValueError,mujoco.FatalError) as exc:
        summary['failure_reason']=str(exc)
        print('Stage 7 interrupted/failed:',exc,file=sys.stderr,flush=True)
        if summary['A']=='NOT_RUN':summary['A']='FAIL'
        elif summary['B']=='NOT_RUN':summary['B']='FAIL' if summary['A']=='RECORDED' else 'NOT_RUN'
        return summary
    finally:
        logger.close()
        telemetry.close()
        summary['n_samples']=logger.n
        summary['walltime_s']=round(time.monotonic()-start,3)
        summary['completed']=all(summary[k]=='PASS' for k in ('B','C','D')) and summary['A']=='RECORDED'
        with (out/'stage7_summary.json').open('w',encoding='utf-8') as f:
            json.dump(jsonsafe(summary),f,indent=2,allow_nan=False)
        print('Results:',out,flush=True)
        print('Status:',{k:summary[k] for k in ('A','B','C','D')},flush=True)
        if summary['failure_reason']:print('Reason:',summary['failure_reason'],flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model',default='/models/humanoid_biped.xml')
    parser.add_argument('--output-dir',default='/results/stage7_run')
    parser.add_argument('--shift-y-m',type=float,default=.075)
    parser.add_argument('--shift-ticks',type=int,default=450,help='7B shift run in 10ms ticks; 220-tick ramp followed by hold')
    parser.add_argument('--ros',action='store_true',help='Publish live ROS 2 Stage 7 telemetry')
    parser.add_argument('--realtime',action='store_true',help='Throttle approximate sim-time to wall-time')
    args=parser.parse_args()
    if not .035<=args.shift_y_m<=.085:parser.error('Shift target must be 0.035-0.085 m')
    if not 300<=args.shift_ticks<=600:parser.error('Shift duration must be 300-600 ticks')
    result=run(args)
    return 0 if result['completed'] else 2

if __name__=='__main__':
    raise SystemExit(main())
