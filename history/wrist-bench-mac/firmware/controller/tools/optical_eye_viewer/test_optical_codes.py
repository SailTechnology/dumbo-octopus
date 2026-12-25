import math
import random
from optical_codes import decode


def signal(enabled=(), saturate=False):
    rng=random.Random(42)
    frames=[]
    # Uneven sampling and staggered channel timestamps, as on the real ADC.
    for i in range(230):
        times=[round((i*.0209+ch*.0047+rng.uniform(-.0003,.0003))*1e6) for ch in range(4)]
        raw=[]
        for ch,t in enumerate(times):
            v=.9+.001*t/1e6+rng.gauss(0,.0004)
            for hz in enabled:
                v-=(.025+ch*.004)*(1 if math.sin(2*math.pi*hz*t/1e6+.7)>0 else 0)
            raw.append(round((.001 if saturate else v)*8388608/2.8))
        frames.append({'eye':0,'seq':i+1,'boot_id':1,'raw':raw,'read_us_ch':times})
    return frames


for enabled in ((),(3,),(7,),(3,7)):
    result=decode(signal(enabled))
    assert result['valid'],result
    assert [x['frequency_hz'] for x in result['ids'] if x['present']]==list(enabled),result
assert decode(signal((3,),True))['reason']=='saturated'
assert decode(signal((3,))[:30])['reason']=='warming_up'
frames=signal((3,));frames[120:140]=[]
assert decode(frames)['reason']=='sample_gap'
frames=signal((3,));frames[100]['seq']+=1
assert decode(frames)['reason']=='sequence_gap'
frames=signal((3,));frames[-1]['boot_id']=2
assert decode(frames)['reason']=='restarted'
print('PASS: off/LED1/LED2/both on noisy staggered timestamps; clipping, startup, gaps and restart rejected (synthetic).')
