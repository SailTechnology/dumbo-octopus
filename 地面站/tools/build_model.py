"""Package original V1 CAD tessellation and verified saved fin placements."""
import array
import gzip
import hashlib
import json
import math
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
PROJECT=ROOT.parent
SOURCE=ROOT/'qa/model_current'

def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def read(path):return json.loads(Path(path).read_text(encoding='utf-8'))
def floats(path):
    a=array.array('f');a.frombytes(Path(path).read_bytes());return a
def color(name):
    if '主体灌封' in name:return [.79,.86,.85,.28]
    if '腕膜' in name or '硅胶' in name:return [.64,.78,.76,.43]
    if '碳' in name:return [.105,.15,.17,1]
    if 'PCB' in name:return [.12,.34,.24,1]
    if '遮光罩' in name:return [.075,.105,.12,1]
    if 'PTK' in name:return [.16,.19,.22,1]
    if '电池' in name:return [.73,.76,.77,1]
    if '316L' in name or '钢环' in name or '螺' in name or 'Horn' in name or '金属' in name:return [.62,.67,.7,1]
    if '骨架' in name:return [.34,.39,.4,1]
    if '衬眼' in name:return [.82,.81,.7,1]
    return [.47,.57,.58,1]

def build():
    source=read(SOURCE/'model_source.json')
    assert all(x['before']==x['after']==sha(x['path']) for x in source['sources']), 'CAD source changed'
    audit=read(PROJECT/'outputs/总装V1更新_20261026/final_cold.json')
    assert audit['sha256']==sha(source['source']), 'Saved fin assembly placement does not match current root assembly'
    parts={p['index']:{**p,'vertices':floats(SOURCE/p['mesh']),'normals_data':floats(SOURCE/p['normals'])} for p in source['parts']}
    components=list(source['components'])
    fin_receipts=[]
    for index,kind in enumerate(['carbon','silicone'],100):
        folder=ROOT/f'qa/model_fin_{kind}'
        receipt=read(folder/'source.json');fin_receipts.append(receipt)
        assert receipt['before']==receipt['after']==sha(receipt['path'])
        parts[index]={'path':receipt['path'],'vertices':floats(folder/'part.f32'),'normals_data':floats(folder/'normals.f32')}
        filename=Path(receipt['path']).name
        fin_components=[c for c in audit['audit']['Components'] if Path(c['Path']).name==filename and not c['Suppressed']]
        assert len(fin_components)==2, 'Expected two independently placed native fin leaves'
        for c in fin_components:components.append({'name':c['Name'],'part':index,'visible':1,'transform':c['Transform']})
    groups=[];data=array.array('f');low=[math.inf]*3;high=[-math.inf]*3
    for component in components:
        if component['visible']==0:continue
        part=parts[component['part']];v=part['vertices'];n=part['normals_data'];t=component['transform'];start=len(data)//6
        assert len(v)==len(n) and len(v)%9==0
        for i in range(0,len(v),3):
            p=[sum(v[i+k]*t[k*3+j] for k in range(3))*t[12]+t[9+j] for j in range(3)]
            normal=[sum(n[i+k]*t[k*3+j] for k in range(3)) for j in range(3)]
            norm=math.hypot(*normal) or 1
            for j in range(3):low[j]=min(low[j],p[j]);high[j]=max(high[j],p[j])
            data.extend(p);data.extend(x/norm for x in normal)
        groups.append({'name':component['name'],'part':part['path'],'start':start,'count':len(v)//3,'color':color(part['path'])})
    center=[(a+b)/2 for a,b in zip(low,high)]
    for i in range(0,len(data),6):
        for j in range(3):data[i+j]-=center[j]
    bounds_min=[low[j]-center[j] for j in range(3)];bounds_max=[high[j]-center[j] for j in range(3)]
    radius=max(math.hypot(*data[i:i+3]) for i in range(0,len(data),6))
    out=ROOT/'web';binary=data.tobytes();(out/'model.bin').write_bytes(binary)
    (out/'model.bin.gz').write_bytes(gzip.compress(binary,compresslevel=6,mtime=0))
    metadata={'source_label':'V1 / 装配体.SLDASM','configuration':source['configuration'],'source':source['source'],
        'units':'m; original CAD X/Y/Z, Y up','center_cad_m':center,'bounds_min_m':bounds_min,'bounds_max_m':bounds_max,
        'dimensions_mm':[(b-a)*1000 for a,b in zip(low,high)],'radius_m':radius,'triangles':len(data)//18,'groups':groups,
        'no_geometry_decimation':True,'geometry_note':'原生显示三角化；非制造网格。颜色与透明度仅为地面站显示效果。'}
    (out/'model.json').write_text(json.dumps(metadata,ensure_ascii=False,separators=(',',':')),encoding='utf-8')
    manifest={'source':source,'fin_supplements':fin_receipts,'fin_placement_audit':str(PROJECT/'outputs/总装V1更新_20261026/final_cold.json'),
        'saved_root_hash_matches_placement_audit':True,'parts':len(parts),'visible_leaf_components':len(groups),
        'triangles':metadata['triangles'],'dimensions_mm':metadata['dimensions_mm'],'binary_sha256':sha(out/'model.bin'),
        'source_hashes_unchanged':True,'no_source_save':True,'no_rebuild':True,
        'note':'鳍片历史引用目录已移动；从当前AI中间文件/鳍片最终方案_12款读取两叶原生件，并使用与当前总装哈希完全一致的保存总装校核位姿。'}
    (out/'model-manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps({k:manifest[k] for k in ['parts','visible_leaf_components','triangles','dimensions_mm','binary_sha256']},ensure_ascii=False))

if __name__=='__main__':build()
