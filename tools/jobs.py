#!/usr/bin/env python3
"""jobs.py: ios26/root26-darwin-tree/xpc, launchd's job list with jobs the flashed system image was made without.

launchd takes its jobs from /System/Library/xpc/launchd.plist alone; that one is on the read-only system partition (9.6 GB to
write again). Our first process shows this directory in its place (hakios/init/init.c, flash_root). ADD: the labels taken
from Apple's list, their programs being in the system image already."""
import os, plistlib, shutil
I = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) + '/ios26/'
ADD = ['com.apple.nfcd', 'com.apple.PerfPowerServices', 'com.apple.PerfPowerServicesExtended']
# On trial (2026-12-22, "a full build"): what Settings > Screen Time and iPhone Storage, Live Captions, the voices, Health's articles,
# Messages, Spotlight and the Bluetooth profiles ask for. mkjobs.py's DENY has why each was out on earlier systems.
# Still out: the modem's, the Watch's, Face ID's, Apple's cameras', restore's, updates' and the watchdog's.
ADD += ['com.apple.' + n for n in os.environ.get('TRIAL', '''ScreenTimeAgent spaceattributiond healthcontentd livetranscriptionui
    accessibility.axassetsd accessibility.axremoted spotlightknowledged sysmond syncdefaultsd imagent
    BTServer.le BTServer.pbap BTServer.map BTServer.avrcp''').split()]
src, out = I + 'image-tree-full/System/Library/xpc/', I + 'root26-darwin-tree/xpc/'
os.makedirs(out, exist_ok=True)
for name in os.listdir(src):
    if name != 'launchd.plist':
        shutil.copy(src + name, out + name)
with open(src + 'launchd.plist', 'rb') as f:
    jobs = plistlib.load(f)
with open(I + 'rootfs/System/Library/xpc/launchd.plist', 'rb') as f:
    apple = plistlib.load(f)
paths = {j.get('Label'): p for p, j in apple['LaunchDaemons'].items()}
for label in ADD:
    path = paths[label]
    job = dict(apple['LaunchDaemons'][path], StandardErrorPath='/dev/console', StandardOutPath='/dev/console')
    # (no IOKit event wakes it: what it waits for is the iPhone's controller)
    job.get('LaunchEvents', {}).pop('com.apple.iokit.matching', None)
    # (launchd skips a job for a device-tree entry that is not there: spaceattributiond's, iPhone Storage)
    job.pop('_LimitLoadToDeviceTree', None)
    jobs['LaunchDaemons'][path] = job
# mkjobs.py drops every job's LaunchEvents, from when the system hardly started. They are what wakes a job: a notification (181 jobs), a
# finished download, an alarm (scheduled Focus, Health), a Bluetooth device near by, dasd's background tasks; and networkserviceproxy opened
# no port without its saved file handles, so Safari's networking waited for ever. All back but IOKit's (Apple's hardware).
# EVENTS=handles: those of the file handles alone, as before 2026-12-23.
few, given = os.environ.get('EVENTS') == 'handles', 0
for path, job in jobs['LaunchDaemons'].items():
    events = {k: v for k, v in apple['LaunchDaemons'].get(path, {}).get('LaunchEvents', {}).items() if k != 'com.apple.iokit.matching'}
    if events and (not few or any(name.endswith('.file-descriptor-maintainer') for name in events)):
        job['LaunchEvents'] = events
        given += 1
# driverkitd wakes at every application (un)registered and asks the kernel for driver extensions: XNU without them panics
# ("driverkitd is unavailable", OSKext.cpp), so installing any application restarted the phone (2026-12-24).
for path in [p for p, j in jobs['LaunchDaemons'].items() if j.get('Label') == 'com.apple.driverkitd']:
    del jobs['LaunchDaemons'][path]
    print('jobs.py: without', path)
print('jobs.py: launch events given back to', given, 'jobs')
with open(out + 'launchd.plist', 'wb') as f:
    plistlib.dump(jobs, f, fmt=plistlib.FMT_BINARY)
print(f'jobs.py: {len(jobs["LaunchDaemons"])} jobs')
