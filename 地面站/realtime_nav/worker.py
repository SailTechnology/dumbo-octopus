"""Private numerical subprocess, newline JSON only. Never opens a device."""
import json
import os
import queue
import sys
import threading
import time
from .engine import RealtimeSession, clean, warmup
from .publication import age_output


def main():
    started=time.perf_counter()
    warmup()  # Native imports finish before the stdin reader thread exists.
    prepared_startup=None
    if os.environ.get('DUMBO_NAV_PREPARE_STARTUP')=='1':
        from .algorithm.startup_worker import StartupWorker
        prepared_startup=StartupWorker()
    def emit(row):
        row['published_monotonic_s']=time.perf_counter()
        print(json.dumps(clean(row),ensure_ascii=False,allow_nan=False,separators=(',',':')),flush=True)
    emit({'type':'ready','warmup_ms':1000*(time.perf_counter()-started)})
    inbox=queue.Queue(maxsize=8)
    def read():
        while True:
            line=sys.stdin.readline(2_000_001)
            inbox.put((time.perf_counter(),line))
            if not line: return
    threading.Thread(target=read,daemon=True).start()
    session=None
    last_received=time.perf_counter()
    try:
        while True:
            try:received,line=inbox.get(timeout=.1)
            except queue.Empty:
                if session is not None and not session.fault and time.perf_counter()-last_received>1.:
                    session.invalidate('host_input_idle_timeout_reset_required')
                    emit(session.status(session.last_arrival or 0.))
                continue
            if not line:break
            last_received=received
            if len(line)>2_000_000:raise ValueError('oversized input')
            e=json.loads(line)
            if e.get('type') in ('init','reset'):
                if session is not None:
                    if e['type']!='reset':raise ValueError('explicit reset required')
                    session.close()
                session=RealtimeSession(e,startup_worker=prepared_startup)
                if prepared_startup is not None and session.startup is prepared_startup:
                    prepared_startup=None
                emit({'type':'initialized','boot_id':session.boot,'session_id':session.session_id,
                      'heading_source':session.nav.heading_source,'motion_test_ready':False})
                continue
            if session is None:raise ValueError('init required')
            if e.get('type')=='stop':break
            queued=max(0.,time.perf_counter()-float(e.get('host_enqueued_s',received)))
            if queued>.35:session.invalidate('input_queue_over_350ms_reset_required')
            capture_age=max(queued,time.perf_counter()-float(e.get('host_sampled_s',e.get('host_enqueued_s',received))))
            if capture_age>.35:session.invalidate('input_capture_age_over_350ms_reset_required')
            result=session.process(e)
            result['host_queue_age_s']=queued
            result['host_capture_age_s']=capture_age
            age_output(result,capture_age)
            emit(result)
    except Exception as exc:
        emit({'type':'error','position_cm':None,'position_valid':False,'control_eligible':False,
              'motion_test_ready':False,'error':f'{type(exc).__name__}: {exc}'})
    finally:
        if prepared_startup is not None:prepared_startup.close()
        if session is not None:
            session.invalidate('input_stream_ended')
            emit(session.status(session.last_arrival or 0.))
            session.close()


if __name__=='__main__':main()
