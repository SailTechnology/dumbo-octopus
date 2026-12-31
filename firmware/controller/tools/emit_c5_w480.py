"""Package the frozen W480 policy. No training, device access or deployment."""
import argparse
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
INC = ROOT / 'include'
DOC = ROOT / 'docs'
POLICY = '7b30c96cc8a4b70b903be896d18f61a30f8cab3ec557ba26a0d8c709ade13ae4'
PARENT = '66afb371c70f1b1bd3d3f8984f339ac6ac2874ede5d429c21d80890f94293af7'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def array(name, data, shape):
    def code(x, dims):
        if not dims:
            n = format(x, '.9g')
            return n + ('f' if '.' in n or 'e' in n else '.0f')
        if len(x) != dims[0]:
            raise ValueError(name)
        sep = ',\n' if len(dims) > 1 else ','
        return '{' + sep.join(code(v, dims[1:]) for v in x) + '}'
    dims = ''.join(f'[{n}]' for n in shape)
    return f'static const float c5_{name}{dims}=' + code(data, shape) + ';\n'


def emit(base, cert):
    parent = DOC / 'r66_c5_gate.json'
    policy = base / 'policy.json'
    audit = base / 'policy-audit.json'
    if sha(parent) != PARENT or sha(policy) != POLICY:
        raise ValueError('Frozen policy or parent gate mismatch')
    old, p, a, gate = [json.loads(f.read_bytes()) for f in (parent, policy, audit, cert)]
    if not (p['parent'] == old['policy_sha256'] and sha(cert) == p['gate'] and gate['ok']
            and all(gate[k] == old[k] for k in gate)
            and all(p[k] == old[k] for k in ('reference_id', 'reference_sha256', 'geometry_inventory_sha256'))
            and p['roll_total'] == p['flap'] == old['command_limit_deg'] == 54.9
            and p['request_abs_mN'] == 480 and a['sha256'] == POLICY and a['bound_max'] < 60/.066
            and all(a[k]['reverse'] == 0 for k in ('Fx', 'Fz', 'Mz'))
            and sha(INC / 'r66_pilot9_model.h') == old['motion_source_sha256']):
        raise ValueError('W480 audit or geometry mismatch')
    proof = DOC / 'r66_c5_w480_gate.json'
    meta = {k: old[k] for k in ('configuration', 'reference_id', 'reference_sha256',
            'geometry_inventory_sha256', 'motion_source_sha256', 'command_limit_deg',
            'roll_us', 'flap_us', 'tracking_margin_deg', 'required_above_membrane_peak_mm')}
    meta.update(model='r66-c5-w480-v1', policy_sha256=POLICY, parent_gate_sha256=PARENT,
                frontend_sha256={name: sha(INC / name) for name in
                    ('water_task.h','r66_pilot9.h','r66_coord.h','r66_coord_adaptive.h',
                     'r66_water.h','r66_wrist_front.h')},
                full_stroke=dict(s2_us=[500,2500,500], frequency_hz=[.2,1], duty=[32,10,58],
                    sweep_deg=[42,40], fin_only_m=.15, moving_geometry_verified=False,
                    moving_wrist_proxy_valid=False),
                geometry_certificate_sha256=sha(cert), decoder_sha256=sha(INC / 'r66_c5.h'),
                weights_parent_sha256=p['parent'], audit_sha256=sha(audit),
                force_z_mn=[-320, 480], force_x_mn=[0, 200], torque_z_mnm=[-12, 12],
                wet_release=p['wet_release'], source_allow_pwm=p['allow_pwm'],
                physical_clearance_verified=False, independent_cfd=a['independent_CFD'])
    proof.write_bytes((json.dumps(meta, indent=2, allow_nan=False) + '\n').encode())
    header = '/* Generated W480 OPEN, offline candidate, no wet validation. */\n#pragma once\n'
    header += f'#define C5_SHA "{POLICY}"\n#define C5_PROOF "{sha(proof)}"\n'
    for i, (n, m) in enumerate(((4, 48), (48, 48), (48, 14))):
        layer = p['layers'][i]
        header += array('w' + str(i), layer['w'], (m, n))
        header += array('b' + str(i), layer['b'], (m,))
    header += array('coeff', p['forward'], (15, 3))
    (INC / 'r66_c5_weights.h').write_bytes(header.replace('\n', '\r\n').encode())
    print('C5_PROOF', sha(proof))


if __name__ == '__main__':
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument('base', type=Path)
    args.add_argument('cert', type=Path)
    opts = args.parse_args()
    emit(opts.base, opts.cert)
