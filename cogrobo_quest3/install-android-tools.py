#!/usr/bin/env python3
"""Install the SDK/NDK/JDK versions specified by Unity's official release metadata."""
import argparse
import json
import os
from pathlib import Path
import shutil
import stat
import subprocess
import urllib.request
import zipfile

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--accept-android-licenses',action='store_true')
args=parser.parse_args()
if not args.accept_android_licenses:
    raise SystemExit('Review https://developer.android.com/studio/terms then rerun with --accept-android-licenses only if you accept those terms.')
editor=Path.home()/'Unity/Hub/Editor/6000.0.66f2'
player=editor/'Editor/Data/PlaybackEngines/AndroidPlayer'
if not (player/'UnityEditor.Android.Extensions.dll').exists():
    raise SystemExit('Install matching Android Build Support in Unity Hub first.')
url='https://services.api.unity.com/unity/editor/release/v1/releases?version=6000.0.66f2&platform=LINUX&architecture=X86_64'
release=json.load(urllib.request.urlopen(url,timeout=30))['results'][0]
android=next(m for m in release['downloads'][0]['modules'] if m['id']=='android')
sdk=next(m for m in android['subModules'] if m['id']=='android-sdk-ndk-tools')
modules=[next(m for m in android['subModules'] if m['id'].startswith('android-open-jdk')),*sdk['subModules']]
cache=Path.home()/'.cache/cogrobo-quest3-installers'
cache.mkdir(parents=True,exist_ok=True)

def extract(archive,destination):
    destination.mkdir(parents=True,exist_ok=True)
    with zipfile.ZipFile(archive) as z:
        files=[x for x in z.infolist() if not x.is_dir()]
        roots={x.filename.split('/')[0] for x in files}
        strip=next(iter(roots))+'/' if len(roots)==1 and next(iter(roots)) not in ('bin','lib') else ''
        for item in z.infolist():
            name=item.filename[len(strip):] if strip else item.filename
            if not name: continue
            target=destination/name
            if not target.resolve().is_relative_to(destination.resolve()): raise ValueError('Unsafe archive member')
            if item.is_dir(): target.mkdir(parents=True,exist_ok=True); continue
            target.parent.mkdir(parents=True,exist_ok=True)
            mode=item.external_attr>>16
            if stat.S_ISLNK(mode):
                link=z.read(item).decode()
                if not (target.parent/link).resolve().is_relative_to(destination.resolve()): raise ValueError('Unsafe symlink')
                if not target.exists() and not target.is_symlink(): target.symlink_to(link)
            else:
                with z.open(item) as source,target.open('wb') as output: shutil.copyfileobj(source,output)
                target.chmod(0o755 if mode & 0o111 else 0o644)

for module in modules:
    mid=module['id']
    if mid.startswith('android-open-jdk'): destination=player/'OpenJDK'
    elif mid.startswith('android-ndk'): destination=player/'NDK'
    elif mid.startswith('cmake-'): destination=player/'SDK/cmake/3.22.1'
    elif mid.startswith('android-sdk-build-tools'): destination=player/'SDK/build-tools/36.0.0'
    elif mid.startswith('android-sdk-platform-tools'): destination=player/'SDK/platform-tools'
    elif mid.startswith('android-sdk-platforms-'): destination=player/'SDK/platforms'/('android-'+mid.rsplit('-',1)[-1])
    elif mid.startswith('android-sdk-command-line'): destination=player/'SDK/cmdline-tools/16.0'
    else: continue
    marker=destination/'.quest-install-complete'
    if marker.exists(): continue
    archive=cache/(mid+'.zip')
    if not archive.exists():
        print('Downloading',module['name'],flush=True)
        with urllib.request.urlopen(module['url'],timeout=60) as response,archive.with_suffix('.part').open('wb') as output:
            shutil.copyfileobj(response,output)
        archive.with_suffix('.part').rename(archive)
    expected=module.get('downloadSize',{}).get('value')
    if expected and archive.stat().st_size != expected: raise ValueError('Incomplete download: '+mid)
    print('Installing',mid,flush=True)
    extract(archive,destination)
    marker.touch()
env=dict(os.environ,JAVA_HOME=str(player/'OpenJDK'))
with (cache/'android-licenses.log').open('w') as log:
    subprocess.run([str(player/'SDK/cmdline-tools/16.0/bin/sdkmanager'),'--licenses','--sdk_root='+str(player/'SDK')],
                   input='y\n'*50,text=True,env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
print('Matching Android tools installed. Build with QuestPreparation.BuildAndroid.')
