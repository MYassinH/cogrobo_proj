"""Install the reviewable hemisphere overlay without overwriting unrelated edits."""
import argparse,hashlib,json,shutil
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
WORKSPACE=Path('/home/nurchools/cogrobo_proj/strawberry_sim_ws')


def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest() if path.exists() else None


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--apply',action='store_true');args=parser.parse_args()
    manifest=json.loads((ROOT/'hemisphere/deployment.json').read_text());changes=[]
    for item in manifest['files']:
        source=ROOT/item['local'];target=Path(item['target'])
        if not target.is_relative_to(WORKSPACE):raise ValueError('Unexpected deployment destination')
        actual=digest(target);desired=digest(source)
        if desired is None:raise ValueError('Missing staged source '+str(source))
        if actual not in (item['baseline_sha256'],item.get('installed_sha256'),desired):
            raise ValueError('Destination changed since snapshot: '+str(target))
        if actual!=desired:changes.append((source,target))
    if args.apply:
        for source,target in changes:
            target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(source,target)
        for item in manifest['files']:item['installed_sha256']=digest(ROOT/item['local'])
        (ROOT/'hemisphere/deployment.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(('Installed ' if args.apply else 'Validated ')+str(len(changes))+' hemisphere source changes; baseline checks passed.')


if __name__=='__main__':main()
