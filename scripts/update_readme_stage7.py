#!/usr/bin/env python3
"""Conservative, idempotent Stage 7 progress addendum for the project README."""
from pathlib import Path
root=Path(__file__).resolve().parents[1]
p=root/'README.md'
s=p.read_text(encoding='utf-8')
heading='## Stage 7 experiment — December 11, 2026'
if heading not in s:
    anchor='## Verified status — 4 November 2026'
    if anchor not in s:
        raise SystemExit('README anchor not found: stop, do not overwrite a changed README')
    section='''## Stage 7 experiment — December 11, 2026

The next research objective is contact-aware lateral weight transfer and, eventually, one unsupported step. The Stage 7 A–D runner is a **separate experimental ROS 2/MuJoCo plant**, not a merged full-body walking controller.

- Stage 7A: a new −40 N diagnostic captured **45 invalid post-push contact-polygon samples** in its own trial.
- Stage 7B: with a 75 mm lateral CoM reference and a bounded PI roll controller, **71 mm CoM shift** and **65.2% left-foot load share** were measured. The required **70%** load-transfer threshold was **not reached** (**FAIL**).
- Stage 7C single-support lift: **NOT RUN** because Stage 7B failed.
- Stage 7D unsupported forward step: **NOT RUN** because Stage 7B failed.

These are experimental measurements; they do not prove self-balanced walking. The Stage 7 code, replay tools, and detailed results are documented in [Stage 7 progress](docs/STAGE7_PROGRESS_2026-12-11.md). Only pose traces captured from a real MuJoCo run should be rendered as Stage 7 footage; an offline visual replay is not a second physics simulation.

'''
    s=s.replace(anchor,section+anchor,1)
old='git clone --branch experiment/stage6-freebase-balance \\\n'
new='git clone --branch main \\\n'
if old in s:
    s=s.replace(old,new,1)
p.write_text(s,encoding='utf-8')
print('Updated README with transparent Stage 7 research status and main quick start.')
