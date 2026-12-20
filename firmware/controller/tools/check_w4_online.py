"""Continuous R66/W4 bounds from the frozen V1 surfaces. No hardware I/O."""
import argparse
import json
import math
from pathlib import Path
import sys

parser = argparse.ArgumentParser()
parser.add_argument('project', type=Path, help='project containing the full CAD and outputs')
parser.add_argument('--output', type=Path)
args = parser.parse_args()
pre = args.project / 'outputs' / 'r66_preflight_20261220'
k3 = pre.parent / 'r66_k3_20261220'
sys.path.insert(0, str(pre))
from clearance import groups, load, np, plate, read, ref, ref_file, rotate, sha, test

domain = k3 / 'w4_domain.json'
assert sha(domain) == 'c40b67dbd3814f8aac756f860016c8a9d1be3c967cdca342d050d7d03a40b550'
cert = read(domain)
for key, path in [('reference', ref_file), ('snapshot', k3/'w4_snapshot.json'),
                  ('wrist', pre/'wrist_clearance.json'), ('body', pre/'body_clearance.json')]:
    assert cert[key+'_sha256'] == sha(path)
base = read(pre/'wrist_clearance.json')
assert sha(pre/'clearance.py') == base['script_sha256']
snap = read(k3/'w4_snapshot.json')
assert sha(args.project/snap['source_step']) == snap['source_sha256'][Path(snap['source_step']).name]
parts, inventory = load('expanded_gap5')
assert inventory['files'] == base['profiles']['expanded_gap5']['files']
assert cert['allowance_deg'] == 5.25 and cert['outer_top_sw_y_mm'] == -9.2
assert read(pre/'body_clearance.json')['limits_deg'] == [52.75,45.25]


def peak(c, s, limit):
    """Exact maximum of c*cos(t)+s*sin(t) on a symmetric interval."""
    t = np.minimum(math.radians(limit), np.arctan2(np.abs(s), c))
    return c*np.cos(t) + np.abs(s)*np.sin(t)


def bounds(v, side, role, a, b):
    # Same parent/child rotations as the original W4 proof. Extremize B
    # first, then A; a linear functional on a triangle peaks at a vertex.
    A, B = [np.array(groups[n+str(side)]['origin_m'])*1000 for n in 'AB']
    ax, bx = [np.array(groups[n+str(side)]['axis']) for n in 'AB']
    oa, ob = ref['joint_offsets_deg'][2*side-2:2*side]
    ra = rotate(ax,oa)
    assert abs(ax[1]) == 1 and np.linalg.norm(ra@bx-[0,0,1]) < 1e-10
    sign = 2*side-3
    if role == 'A':
        x, y, z = ((v-A)@ra.T).T
        x, y = np.abs(x), sign*(y+A[1])
    else:
        u, w, z = ((v-B)@rotate(bx,ob).T@ra.T).T
        off = ra@(B-A)
        x = np.maximum(off[0]+peak(u,-w,b), -off[0]+peak(-u,w,b))
        y = sign*(off[1]+A[1])-peak(-sign*w,-sign*u,b)
        z = z+off[2]
    low = 45.-peak(-z,x,a).max()
    center = math.hypot(max(0,y.min()-30), max(0,low-2.55))
    return [float(low+9.2-.05), center-.05]


def down(value):
    return math.floor(value*1000)/1000


def phase_study(surfaces, side, flap):
    # Study only: exact nominal phase relation, not independent joint slew.
    # Both channels share the warped phase. For 0 <= e=|EQ| <= 3.75,
    # e + min(45,46-e)*|cos| is nondecreasing. Each interval includes ramp
    # and straight returns through zero, plus the original tracking allowance.
    def amplitude(t):
        return abs(math.cos(math.radians(t)))
    lower = math.inf
    for phase in range(0,180,2):
        a = 3.75+42.25*max(amplitude(phase-30),amplitude(phase-28))
        b = flap*max(amplitude(phase-90),amplitude(phase-88))
        # 30 and 90 degrees are cell edges, so maxima occur at endpoints.
        for role,v in surfaces.items():
            outer,center = bounds(v,side,role,a+5.25,b+5.25)
            lower = min(lower,outer,center)
    return down(lower-.68)


report = {key:cert[key] for key in ('reference_id','reference_sha256','geometry_inventory_sha256',
                                     'motion_source_sha256','snapshot_sha256','body_sha256')}
report.update(parent_sha256=sha(domain), verifier_sha256=sha(Path(__file__)),
              command_deg=[46,40], allowance_deg=5.25, surface_deduction_mm=.05,
              extra_budget_mm=.68, required_outer_mm=10, loaded_flexible_qualified=False, sides={})
for side in (1,2):
    k = str(side)
    part = snap['parts'][f'双鳍模块_单侧_R66-{side}/R66_背偏圆耳_66x42_T1-1']
    sw = plate['surface_mm']@np.array(part['t'][:9]).reshape(3,3) + 1000*np.array(part['t'][9:12])
    actual = sw[:,[2,0,1]]+[0,0,groups['A'+k]['origin_m'][2]*1000-45]
    assert np.linalg.norm(actual-parts['plate'+k][1],axis=1).max() < .005
    surfaces = {role:parts[role+k][1] for role in ('A','B','plate')}
    surfaces['actual'] = actual
    for role,v in surfaces.items():
        old = cert['sides'][k]['open_actual_step' if role=='actual' else role]
        assert abs(bounds(v,side,role,42.75,45.25)[0]-old['outer_lower_mm']) < 1e-7
    result = {}
    _, body = test(dict(parts,wrist=parts['base']),side)
    _, bracket = test(dict(parts,wrist=parts['A'+k]),side)
    for a,b in [(37.5,40),(45,40),(46,40),(47.5,40),(46,42),(46,45)]:
        limits = [bounds(v,side,role,a+5.25,b+5.25) for role,v in surfaces.items()]
        outer,center = np.min(limits,axis=0)
        entry = dict(outer_mm=down(outer),central_mm=down(center),net_mm=down(outer-.68))
        if b > 40:
            # B expansion is a study only, outside the frozen body proof.
            joint = -ref['joint_offsets_deg'][2*side-2]
            check = bracket('plate',joint,joint,-b-5.25,b+5.25,4)
            entry['bracket_4mm_certified'] = check['ok']
            entry['bracket_sample_mm'] = down(check['sample'])
            check = body('plate',-a-5.25,a+5.25,-b-5.25,b+5.25,8)
            entry['body_8mm_certified'] = check['ok']
            entry['body_sample_mm'] = down(check['sample'])
        result[f'{a}/{b}'] = entry
    result['nominal_phase_only_net_mm'] = {str(b):phase_study(surfaces,side,b) for b in (40,42,45)}
    report['sides'][k] = result
    print(k, result)
    assert result['46/40']['net_mm'] >= 10 and result['46/40']['central_mm'] >= 10.68
if args.output:
    args.output.write_bytes((json.dumps(report,sort_keys=True,indent=2)+'\n').encode())
    print(sha(args.output))
