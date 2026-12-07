"""USB 导出 / ROM原始分区离线解析。标准库解析；串口操作需 pyserial。"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import struct
import time
import zlib

MAGIC = 0x31525450
FIELDS = [
    'magic','version','kind','seq','boot_id','us_lo','us_hi','reset_reason','flags',
    'cpu0_batches','cpu1_batches','cpu0_errors','cpu1_errors','cpu0_batch_us','cpu1_batch_us',
    'sram_passes','sram_errors','sram_pass_us','psram_passes','psram_errors','psram_pass_us',
    'psram_test_bytes','sram_test_bytes','flash_passes','flash_errors','flash_test_us',
    'chip_temp_mc','internal_heap_free','internal_heap_min','running','stop_reason',
    'first_error_offset','first_expected','first_actual','first_region',
    'detected_flash_bytes','detected_psram_bytes','mac_lo','mac_hi','coverage',
]
ERROR_FIELDS = ['cpu0_errors','cpu1_errors','sram_errors','psram_errors','flash_errors']
RESET_NAMES = {0:'unknown',1:'power_on',2:'external',3:'software',4:'panic',
               5:'interrupt_watchdog',6:'task_watchdog',7:'other_watchdog',8:'deep_sleep',
               9:'brownout',10:'sdio',11:'usb',12:'jtag',13:'efuse',14:'power_glitch',15:'cpu_lockup'}

def decode(blob):
    records, invalid, holes = [], [], []
    if len(blob) % 256:
        invalid.append({'slot':len(blob)//256, 'reason':'truncated_record'})
    for slot in range(len(blob)//256):
        raw = blob[slot*256:(slot+1)*256]
        if raw == b'\xff'*256:
            holes.append(slot)
            continue
        w = struct.unpack('<64I',raw)
        if w[0] != MAGIC or w[1] != 1 or zlib.crc32(raw[:252]) != w[63]:
            invalid.append({'slot':slot, 'reason':'magic_version_or_crc'})
            continue
        rec = dict(zip(FIELDS,w))
        rec['slot'] = slot
        rec['uptime_s'] = ((w[6]<<32)|w[5])/1e6
        rec['chip_temp_c'] = None if w[26]==0x80000000 else struct.unpack('<i',raw[104:108])[0]/1000
        rec['device_mac'] = raw[148:154].hex(':')
        rec['app_elf_sha256'] = raw[160:192].hex()
        rec['reset_name'] = RESET_NAMES.get(w[7],str(w[7]))
        rec['clock_schema'] = w[54]
        rec['xtal_cycles_slow_window'] = w[48]
        rec['xtal_cycles_fast_div256_window'] = w[49]
        rec['rtc_raw_ticks'] = (w[51]<<32)|w[50]
        rec['rtc_source'] = w[52]
        rec['clock_window_rc_cycles'] = w[53]
        clock_ok = w[54]==1 and w[48]>0 and w[49]>0 and w[53]>0
        rec['xtal_over_rc_slow'] = w[48]/w[53] if clock_ok else None
        rec['xtal_over_rc_fast_div256'] = w[49]/w[53] if clock_ok else None
        rec['rc_fast_over_rc_slow'] = 256*w[48]/w[49] if clock_ok else None
        if w[3] != slot:
            invalid.append({'slot':slot,'reason':'sequence_mismatch'})
        if w[2] not in (1,2,3,4,5):
            invalid.append({'slot':slot,'reason':'unknown_record_kind'})
        records.append(rec)
    # Blank tail of a raw partition is normal; a blank hole inside used data is not.
    last = max([r['slot'] for r in records]+[e['slot'] for e in invalid]+[-1])
    invalid += [{'slot':s,'reason':'erased_hole'} for s in holes if s<last]
    return records, invalid

def summarize(records, invalid, expected_retrieval=False):
    failures, limitations = [], []
    if invalid: failures.append('损坏、撕裂或缺失的日志记录；需结合断电时刻调查')
    run = [r for r in records if r['kind'] in (1,2,3)]
    recoveries = [r for r in records if r['kind']==4]
    samples = [r for r in run if r['kind']==2]
    if not run or not samples: limitations.append('没有有效测试区间')
    run_boots = {r['boot_id'] for r in run}
    if len(run_boots)>1: failures.append('一个数据文件包含多个测试启动身份')
    maxima = {key:max((r[key] for r in run),default=0) for key in ERROR_FIELDS}
    if any(maxima.values()): failures.append('运算或存储测试出现非零错误计数')
    fatal_flags = 0
    for r in records:
        if r['kind']!=5: fatal_flags |= r['flags'] & ~16
    if fatal_flags: failures.append(f'固件故障标志 0x{fatal_flags:02x}')
    if any(r['flags'] & 16 for r in run): limitations.append('部分芯片内部温度读数不可用')
    if run and run[-1]['coverage'] != 31: limitations.append('测试覆盖尚未完成：需要双核、六种内存模式及Flash读写')
    if any(r['detected_flash_bytes']!=8388608 or r['detected_psram_bytes']!=8388608 for r in run):
        failures.append('实测存储容量与N8R8配置不符')
    for a,b in zip(run,run[1:]):
        if a['boot_id']==b['boot_id'] and (b['uptime_s']<=a['uptime_s'] or b['uptime_s']-a['uptime_s']>10):
            failures.append('记录时间倒退或存在超过10秒的空档'); break
        if any(b[k]<a[k] for k in ERROR_FIELDS):
            failures.append('累计错误计数倒退'); break
    if recoveries:
        bad_reset = [r for r in recoveries if r['reset_reason'] not in (1,)]
        if bad_reset: failures.append('检测到非上电原因的重启：'+','.join(r['reset_name'] for r in bad_reset))
        elif not expected_retrieval:
            limitations.append('存在重新上电；需确认是否仅为出罐读取而重新供电')
        if len(recoveries)>1: limitations.append('存在多次重新上电，逐次核对人为操作记录')
    ended = bool(run and run[-1]['kind']==3 and run[-1]['stop_reason'] in (1,2))
    if not ended:
        limitations.append('没有正常结束标记：最后一条之后的运行情况未知，末尾不足5秒可能未落盘')
    elapsed = run[-1]['uptime_s']-run[0]['uptime_s'] if len(run)>1 else 0
    if elapsed<60: limitations.append('记录区间不足60秒')
    outcome = '检测到故障' if failures else ('证据不完整' if limitations else '已记录区间未检测到错误')
    return {'conclusion':outcome,'failures':list(dict.fromkeys(failures)),
            'limitations':list(dict.fromkeys(limitations)), 'record_count':len(records),
            'sample_count':len(samples),'recorded_duration_s':elapsed,'error_maxima':maxima,
            'normal_end':ended,'recovery_boots':[{'slot':r['slot'],'reset':r['reset_name']} for r in recoveries],
            'invalid_records':invalid,
            'clock_valid_samples':sum(r['clock_schema']==1 and r['xtal_over_rc_slow'] is not None for r in samples),
            'scope':'运算/已分配内存/Flash抽测与晶振对两路RC的相对频率；没有绝对时间认证，未测压力、供电电压、电流或所有外设。'}

def analyze(path, output, expected=False):
    blob=path.read_bytes()
    records, invalid=decode(blob)
    result=summarize(records,invalid,expected)
    result['source_sha256']=hashlib.sha256(blob).hexdigest()
    output.mkdir(parents=True,exist_ok=True)
    report_path=output/'summary.json'
    csv_path=output/'records.csv'
    # Existing exports are evidence; never overwrite them silently.
    with report_path.open('x',encoding='utf-8') as f:
        json.dump(result,f,ensure_ascii=False,indent=2)
    with csv_path.open('x',newline='',encoding='utf-8-sig') as f:
        if records:
            writer=csv.DictWriter(f,fieldnames=list(records[0]))
            writer.writeheader(); writer.writerows(records)
    print(json.dumps(result,ensure_ascii=False,indent=2))
    return 2 if result['failures'] else (3 if result['limitations'] else 0)

def connect(port):
    import serial
    ser=serial.Serial(port=None,baudrate=115200,timeout=0.25,write_timeout=3)
    ser.dtr=False; ser.rts=False; ser.port=port; ser.open()
    return ser

def request(port, command, output=None):
    with connect(port) as ser:
        ser.reset_input_buffer()
        ser.write((command+'\n').encode('ascii'))
        if command != 'DUMP':
            until=time.monotonic()+60
            while time.monotonic()<until:
                line=ser.readline()
                if line:
                    text=line.decode('ascii',errors='replace').strip(); print(text)
                    if text.startswith('ERROR'): raise RuntimeError(text)
                    if text.startswith(('OK ','STATUS ')): return
            raise TimeoutError('未收到设备确认')
        output.mkdir(parents=True,exist_ok=True)
        raw_path=output/'testlog.bin'
        began=False; count=0; expected=None; last=time.monotonic(); buf=b''
        # Save each complete record immediately. Partial exports remain clearly incomplete.
        with raw_path.open('xb') as f:
            while time.monotonic()-last<15:
                block=ser.read(4096)
                if not block: continue
                last=time.monotonic(); buf+=block
                while b'\n' in buf:
                    line,buf=buf.split(b'\n',1); line=line.strip()
                    if line.startswith(b'ERROR'): raise RuntimeError(line.decode('ascii',errors='replace'))
                    if line.startswith(b'BEGIN PTR1 '):
                        if began: raise RuntimeError('导出时设备再次启动导出')
                        began=True
                        expected=int(line.split(b'slots=')[1].split()[0])
                    elif line.startswith(b'REC '):
                        if not began: raise RuntimeError('缺少BEGIN')
                        raw=bytes.fromhex(line[4:].decode('ascii'))
                        if len(raw)!=256: raise RuntimeError('记录长度错误')
                        f.write(raw); f.flush(); count+=1
                    elif line.startswith(b'END '):
                        n=int(line.split(b'slots=')[1])
                        if not began or n!=expected or n!=count: raise RuntimeError('导出记录数不一致')
                        return raw_path
                if len(buf)>4096: raise RuntimeError('串口帧超长')
        raise TimeoutError('日志导出中断；testlog.bin仅为部分数据，不可当作完整试验')

def main():
    p=argparse.ArgumentParser(description=__doc__)
    sub=p.add_subparsers(dest='action',required=True)
    for action in ('status','stop','prepare','dump'):
        a=sub.add_parser(action); a.add_argument('--port',required=True)
        if action=='prepare': a.add_argument('--erase-logs',action='store_true',required=True,
                                            help='明确删除旧测试日志，设置下次上电开始测试')
        if action=='dump':
            a.add_argument('--out',type=Path,required=True)
            a.add_argument('--expected-retrieval-power-cycle',action='store_true')
    a=sub.add_parser('analyze'); a.add_argument('binary',type=Path)
    a.add_argument('--out',type=Path,required=True)
    a.add_argument('--expected-retrieval-power-cycle',action='store_true')
    args=p.parse_args()
    if args.action=='analyze': return analyze(args.binary,args.out,args.expected_retrieval_power_cycle)
    if args.action=='dump':
        raw=request(args.port,'DUMP',args.out)
        return analyze(raw,args.out,args.expected_retrieval_power_cycle)
    commands={'status':'STATUS','stop':'STOP','prepare':'ERASE_AND_ARM_NEXT_BOOT'}
    request(args.port,commands[args.action]); return 0

if __name__=='__main__':
    raise SystemExit(main())

