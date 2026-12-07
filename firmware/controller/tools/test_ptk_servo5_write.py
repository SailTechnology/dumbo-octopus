"""S4-only parameter write/readback/automatic-restore bench; requires --apply."""
import argparse
import dataclasses
import datetime
import importlib.util
import json
from pathlib import Path
import sys
import urllib.request


def codec_module():
    path=Path(__file__).resolve().parents[3]/'outputs/ptk_protocol_20261028/ptk_protocol.py'
    spec=importlib.util.spec_from_file_location('ptk_write_offline_codec',path)
    codec=importlib.util.module_from_spec(spec);sys.modules[spec.name]=codec;spec.loader.exec_module(codec)
    return codec


def target_frame(original,action,delta):
    target=bytearray(original)
    if action=='neutral_cycle':
        value=int.from_bytes(original[12:14],'big')+delta
        target[12:14]=value.to_bytes(2,'big')
    elif action=='gain_cycle':target[2]+=delta
    elif action!='reapply':raise ValueError('Recovery target must come from saved controller recovery state')
    target[-1]=(sum(target[:-1])-1)&255
    return bytes(target)


def same_parameters(a,b,codec):
    if any(codec.decode(frame)['kind']!='parameter_block' for frame in (a,b)):
        return False
    def normalized(frame):
        data=bytearray(frame[:-1]);data[29]&=0x7f
        return data
    return normalized(a)==normalized(b)


def validate_result(p,original,action,delta,codec):
    if p.get('device_id')!='ac276ed30abc' or p.get('servo')!=4 or p.get('gpio')!=8 or p.get('format')!='8N1':
        raise RuntimeError('Wrong write test target')
    if bytes.fromhex(p['original_hex'])!=original:raise RuntimeError('Original snapshot changed')
    target=bytes.fromhex(p['target_hex'])
    if action!='recover' and target!=target_frame(original,action,delta):raise RuntimeError('Unexpected changed bytes')
    original_decoded=codec.decode(original)
    target_decoded=codec.decode(target)
    reads=[];writes=[];acks=[]
    for step in p['steps']:
        tx=bytes.fromhex(step['tx_hex']);rx=bytes.fromhex(step['rx_hex'])
        if not step.get('tx_idle_completed'):raise RuntimeError('Incomplete TX')
        if step['action']=='block_write':
            decoded=codec.decode(tx)
            if not decoded['write_marker']:raise RuntimeError('Missing write marker')
            expected=bytearray(target if not writes else original)
            expected[29]|=0x80;expected[-1]=(sum(expected[:-1])-1)&255
            if action!='recover' and tx!=expected:raise RuntimeError('Write differs from requested target or original restore')
            writes.append(tx.hex(' '))
        elif tx!=codec.BLOCK_READ_REQUEST:raise RuntimeError('Unexpected command')
        if step['response_valid']:
            reply=bytes.fromhex(step['response_hex'])
            echo=len(tx) if rx.startswith(tx) else 0
            if rx!=tx[:echo]+reply:raise RuntimeError('Extra RX data')
            if any(step.get(k,0) for k in ('framing_errors','parity_errors','break_events','overflow_errors','discarded_bytes','pending_fifo_bytes','pending_driver_bytes')):
                raise RuntimeError('UART errors in accepted response')
            item=codec.decode(reply)
            if step['action']=='block_write':
                if reply!=codec.BLOCK_WRITE_ACK:raise RuntimeError('Invalid write ACK')
                acks.append(reply.hex(' '))
            else:
                if item['kind']!='parameter_block':raise RuntimeError('Invalid readback')
                reads.append(reply)
    if p.get('accepted'):
        if not p['preflight_passed'] or not p['write_sent'] or not p['target_ack'] or not p['target_verified'] or not p['restored'] or p['recovery_pending']:
            raise RuntimeError('Success flags incomplete')
        expected_reads=[original,original,target,target]
        if p['restore_attempted']:
            expected_reads.extend([original,original])
            if not p['restore_ack']:raise RuntimeError('Restore ACK missing')
        if action!='recover' and (len(reads)!=len(expected_reads) or
                not all(same_parameters(a,b,codec) for a,b in zip(reads,expected_reads))):
            raise RuntimeError('Two matching target/restored readbacks required')
    params=codec.ModernParameters(**target_decoded['parameters'])
    vendor=codec.encode_block_write(bytes.fromhex(original_decoded['raw_payload_hex']),params)
    return {'accepted':p['accepted'],'target_parameters':target_decoded['parameters'],
            'original_parameters':original_decoded['parameters'],'writes':len(writes),'acks':len(acks),
            'restored':p['restored'],'vendor_encoder_equivalent':bool(writes and bytes.fromhex(writes[0])==vendor)}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url',default='http://172.20.10.11')
    parser.add_argument('--action',choices=('reapply','neutral_cycle','gain_cycle','recover'),required=True)
    parser.add_argument('--delta',type=int)
    parser.add_argument('--apply',action='store_true')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    delta=args.delta if args.delta is not None else 8 if args.action=='neutral_cycle' else 1 if args.action=='gain_cycle' else 0
    if args.action=='neutral_cycle' and (not delta or not -8<=delta<=8):parser.error('neutral delta must be -8..8 excluding zero')
    if args.action=='gain_cycle' and delta not in (-1,1):parser.error('gain delta must be -1 or 1')
    if args.action in ('reapply','recover') and delta:parser.error('this action has no delta')
    codec=codec_module();opener=urllib.request.build_opener(urllib.request.ProxyHandler({}));base=args.url.rstrip('/')
    def call(path,body=None):
        req=urllib.request.Request(base+path,data=None if body is None else json.dumps(body).encode(),headers={} if body is None else {'Content-Type':'application/json'})
        with opener.open(req,timeout=15) as r:return json.load(r)
    result={'started_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'action':args.action,'delta':delta,'apply':args.apply,'completed':False}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    try:
        before=call('/api/status');result['before']=before
        if before['device_id']!='ac276ed30abc' or before['servo_pwm_enabled'] or before['servo_test']['locked_out']:
            raise RuntimeError('Wrong target or active PWM')
        n=before['navigation']
        if n['recording'] or n['calibrating'] or n['accel_calibrating']:raise RuntimeError('Another experiment is active')
        ch=before['power']['channels'][4]
        if not ch['valid'] or not 4.8<=ch['bus_v']<=8.6 or abs(ch['current_a'])>=.6:raise RuntimeError('Unloaded power guard')
        ota=call('/api/ota');result['ota_before']=ota
        if ota['device_id']!='ac276ed30abc' or ota['busy'] or not ota['boot_confirmed']:raise RuntimeError('OTA not ready')
        p=call('/api/ptk',{'servo':4,'action':'block','window_ms':500});result['saved_before_write']=p
        if not p['response_valid'] or p['framing_errors'] or p['response_family']!='block':raise RuntimeError('No valid baseline')
        original=bytes.fromhex(p['response_hex'])
        result['request']={'servo':4,'action':args.action,'delta':delta,'expected_hex':original.hex()}
        # Persist a complete baseline BEFORE any physical parameter write.
        args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        if args.apply:
            response=call('/api/ptk-write',result['request']);result['write_response']=response
            result['validation']=validate_result(response,original,args.action,delta,codec)
            if not response['accepted']:raise RuntimeError('Write cycle not accepted: '+response['reason'])
            final=call('/api/ptk',{'servo':4,'action':'block','window_ms':500});result['final_read']=final
            if not final['response_valid']:raise RuntimeError('Final read failed')
            if args.action!='recover' and not same_parameters(bytes.fromhex(final['response_hex']),original,codec):
                raise RuntimeError('Original parameter block not restored')
            result['after']=call('/api/status')
            if result['after']['servo_pwm_enabled'] or result['after']['servo_test']['locked_out'] or result['after']['uptime_ms']<before['uptime_ms']:
                raise RuntimeError('Unexpected PWM, ownership or restart')
            result['original_restored']=True
        result['completed']=True
    except Exception as e:
        result['error']=str(e);raise
    finally:
        args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(json.dumps({'completed':result['completed'],'applied':args.apply,'validation':result.get('validation'),
                      'original_restored':result.get('original_restored'),'output':str(args.output.resolve())},ensure_ascii=False))


if __name__=='__main__':main()
