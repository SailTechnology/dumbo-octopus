import concurrent.futures, hashlib, json, pathlib, subprocess, sys
root=pathlib.Path(__file__).resolve().parent
spec=json.loads((root/'runtime-sources.json').read_text(encoding='utf-8'))
dest=pathlib.Path(spec['download_dir']);dest.mkdir(parents=True,exist_ok=True)
def get(item):
    target=dest/item['name']
    if target.is_file() and hashlib.sha256(target.read_bytes()).hexdigest()==item['sha256']:
        return {'file':item['name'],'status':'cached','sha256':item['sha256']}
    partial=target.with_name(target.name+'.partial')
    command=['curl.exe','--fail','--location','--connect-timeout','15','--max-time','240','--retry','2','--retry-delay','1','--silent','--show-error','--output',str(partial),item['url']]
    print('Downloading '+item['name'],flush=True)
    subprocess.run(command,check=True)
    actual=hashlib.sha256(partial.read_bytes()).hexdigest()
    if actual!=item['sha256']:raise RuntimeError('SHA256 mismatch '+item['name'])
    partial.replace(target)
    return {'file':item['name'],'status':'downloaded','sha256':actual,'bytes':target.stat().st_size}
with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
    jobs=[pool.submit(get,spec[k]) for k in ('python','numpy')]
    for job in concurrent.futures.as_completed(jobs):print(json.dumps(job.result(),ensure_ascii=False),flush=True)
