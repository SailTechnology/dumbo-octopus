"""Five-channel parameter read/write/restore with per-channel backups; no PWM commands."""
import argparse
import json
from pathlib import Path
import sys
from datetime import datetime, timezone
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'地面站'))
from ptk_bridge import PtkBridge, canonical

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--url',default='http://172.20.10.11')
parser.add_argument('--output',type=Path,required=True)
args=parser.parse_args()
args.output.parent.mkdir(parents=True,exist_ok=True)
result={'started_utc':datetime.now(timezone.utc).isoformat(),'completed':False,
        'scope':'gain_one_step_write_independent_readback_restore_original',
        'pwm_commands':0,'before':[],'channels':[]}
bridges=[PtkBridge(args.url,servo=i,backup_dir=args.output.parent/'parameter_backups') for i in range(5)]

def save(): args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')

try:
    # Every channel must first return a complete, independently decoded block.
    for index,bridge in enumerate(bridges):
        snapshot=bridge.read()
        result['before'].append(snapshot);save()
        print(f'S{index}: full 38-byte parameters read and validated',flush=True)
    for index,bridge in enumerate(bridges):
        before=bridge.read()
        original_gain=before['parameters']['gain']
        target=original_gain+1 if original_gain<255 else original_gain-1
        record={'servo':index,'original_gain':original_gain,'temporary_gain':target,'restored':False}
        result['channels'].append(record);save()
        try:
            written=bridge.write({'gain':target},before['snapshot_id'])
            record['write']=written;save()
            restored=bridge.restore(Path(written['backup']).name)
            record['restore']=restored
            after=bridge.read()
            record['after']=after
            record['restored']=canonical(bytes.fromhex(before['raw_frame']))==canonical(bytes.fromhex(after['raw_frame']))
            if not written['verified'] or not restored['verified'] or not record['restored']:
                raise RuntimeError(f'S{index}: parameter verification failed')
            print(f'S{index}: gain {original_gain}->{target}->{original_gain}, ACK/readback and full-block restore verified',flush=True)
        except Exception:
            # Never repeat an ambiguous write. Preserve its receipt for recovery.
            record['recovery_required']=True;save();raise
        save()
    result['completed']=True
except Exception as error:
    result['error']=str(error)
finally:save()
print(json.dumps({'completed':result['completed'],'channels_read':len(result['before']),
    'channels_restored':sum(r['restored'] for r in result['channels']),'error':result.get('error')},ensure_ascii=False))
if not result['completed']:raise SystemExit(1)
