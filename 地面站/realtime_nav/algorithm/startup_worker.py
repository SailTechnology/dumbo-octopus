"""Experimental sensor-only startup, isolated from the navigation process."""
import multiprocessing as mp
import queue
import sys
from pathlib import Path
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation

HERE=Path(__file__).resolve().parent

def _worker(requests,replies):
    try:
        from .startup import Startup
        instance=Startup()
        replies.put({'status':'WORKER_READY'})
        while True:
            request=requests.get()
            if request is None:break
            window,now=request
            result=instance.consume(window,now)
            if result['status']=='READY':
                replies.put(result)
                return
    except Exception as e:
        replies.put({'status':'FAILED','reason':f'{type(e).__name__}: {e}'})

def observation(prepared):
    w=prepared['window']
    return dict(times=np.array([prepared['center_s']]),
        bodies=Rotation.from_matrix(np.array([w['R']])),
        sens=pd.DataFrame([{'pressure_depth_cm':prepared['depth_cm']}]),
        features=prepared['frame'].copy(deep=True),index=np.zeros(len(w['angle']),dtype=int),
        angle=w['angle'].copy(),lever=w['lever'].copy(),lamp=w['lamp'].copy(),weight=w['weight'].copy(),
        elevation_index=w['ei'].copy(),elevation=w['elevation'].copy(),elevation_weight=w['ew'].copy())

class StartupWorker:
    def __init__(self):
        ctx=mp.get_context('spawn')
        self.requests=ctx.Queue(maxsize=4)
        self.replies=ctx.Queue(maxsize=2)
        self.process=ctx.Process(target=_worker,args=(self.requests,self.replies),daemon=True)
        self.process.start()
        # Warm before acknowledging a session, not inside the quarter-second loop.
        try:ready=self.replies.get(timeout=10.)
        except queue.Empty:
            self.close();raise RuntimeError('startup_worker_not_ready')
        if ready['status']!='WORKER_READY':
            self.close();raise RuntimeError(str(ready))
        self.accepted=None
        self.last_submitted=None

    def poll(self,now):
        if self.accepted is not None:return self.accepted
        try:result=self.replies.get_nowait()
        except queue.Empty:return None
        if result['status']!='READY':raise RuntimeError(str(result))
        if result['event']['available_s']>now+1e-9:raise ValueError('future_startup_result')
        # Availability is when the main loop actually receives this result.
        result['received_s']=float(now)
        self.accepted=result
        return result

    def submit(self,prepared,now):
        if self.accepted is not None:return
        if self.last_submitted is not None and now<=self.last_submitted:raise ValueError('startup_input_time_regression')
        try:self.requests.put_nowait((observation(prepared),float(now)))
        except queue.Full:raise RuntimeError('startup_backlog_reset_required')
        self.last_submitted=float(now)

    def close(self):
        if getattr(self,'closed',False):return
        self.closed=True
        # READY ends the worker; queued observation snapshots then intentionally
        # have no consumer. Do not join a feeder blocked on that abandoned pipe.
        self.requests.cancel_join_thread();self.replies.cancel_join_thread()
        try:self.requests.put_nowait(None)
        except (queue.Full,ValueError):pass
        self.process.join(timeout=.1)
        if self.process.is_alive():
            self.process.terminate();self.process.join(timeout=1.)
        self.requests.close();self.replies.close()

