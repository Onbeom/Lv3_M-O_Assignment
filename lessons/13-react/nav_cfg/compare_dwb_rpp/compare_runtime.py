"""Non-ROS isolation, ownership and bounded subprocess supervision."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

TOKEN_KEY = 'P3_NAV_COMPARE_RUN'
CYCLONE = '''<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>true</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'''


def isolated_env(parent, domain, token, out):
    if domain not in (77,78) or not token:
        raise ValueError('only isolated domains 77/78 are allowed')
    env = dict(parent)
    for key in list(env):
        if key.startswith(('ROS_STATIC_PEERS','CYCLONEDDS_','FASTRTPS_','FASTDDS_')) or key in (
                'ROS_DISCOVERY_SERVER','ROS_SUPER_CLIENT','ROS_LOCALHOST_ONLY'):
            env.pop(key)
    env.update(ROS_DOMAIN_ID=str(domain),ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',CYCLONEDDS_URI=CYCLONE,
        ROBOT_REQUESTS_DIR=str(Path(out)/'requests'),ROS_LOG_DIR=str(Path(out)/'ros_logs'),
        WAFFLE_ENV='sim',PYTHONUNBUFFERED='1',P3_NAV_COMPARE_RUN=token)
    return env


class Proc:
    def records(self):
        for p in Path('/proc').iterdir():
            if p.name.isdigit():
                record = self.get(int(p.name))
                if record is not None:
                    yield record

    def get(self, pid):
        p=Path('/proc')/str(pid)
        try:
            if p.stat().st_uid != os.getuid():
                return None
            stat=(p/'stat').read_text().rsplit(')',1)[1].split()
            # stat suffix starts at field3; starttime is field22.
            env=dict(x.split('=',1) for x in (p/'environ').read_bytes().decode(errors='replace').split('\0') if '=' in x)
            return {'pid':pid,'start':int(stat[19]),'state':stat[0],'env':env}
        except (FileNotFoundError,ProcessLookupError,PermissionError,ValueError):
            return None

    def send(self,pid,sig):
        os.kill(pid,sig)


def owned(current, identity, token, domain):
    return (current is not None and current['pid']==identity['pid']
            and current['start']==identity['start']
            and current['env'].get(TOKEN_KEY)==token
            and current['env'].get('ROS_DOMAIN_ID')==str(domain))


class Supervisor:
    def __init__(self,out,domain,env=None,proc=None,popen=None,clock=None,sleep=None):
        self.out=Path(out); self.domain=domain; self.token=uuid.uuid4().hex
        self.env=isolated_env(os.environ if env is None else env,domain,self.token,self.out)
        self.proc=proc or Proc(); self.popen=popen or subprocess.Popen
        self.clock=clock or time.monotonic; self.sleep=sleep or time.sleep
        self.children=[]; self.identities={}; self.logs=[]; self.persistence_errors=[]

    def preflight(self):
        if any(r['env'].get('ROS_DOMAIN_ID')==str(self.domain) for r in self.proc.records()):
            raise RuntimeError('domain already in use; no existing process was stopped')

    def snapshot(self):
        for r in self.proc.records():
            if (r['env'].get(TOKEN_KEY)==self.token
                    and r['env'].get('ROS_DOMAIN_ID')==str(self.domain)):
                old=self.identities.get(r['pid'])
                if old is None:
                    self.identities[r['pid']]={'pid':r['pid'],'start':r['start']}
        self.persist()

    def persist(self):
        try:
            (self.out/'processes.json').write_text(json.dumps(dict(token=self.token,domain=self.domain,
                processes=list(self.identities.values()),roots=[dict(pid=p.pid,name=n,returncode=p.poll())
                for n,p in self.children]),indent=2))
        except OSError as e:
            self.persistence_errors.append(str(e))  # Never prevent cleanup signals on a full disk.

    def start(self,name,command):
        handle=(self.out/f'{name}.log').open('wb'); self.logs.append(handle)
        p=self.popen(command,env=self.env,cwd=self.out,stdout=handle,stderr=subprocess.STDOUT,start_new_session=True)
        self.children.append((name,p))
        # exec may not yet have installed the inherited environment.
        deadline=self.clock()+1.
        while True:
            self.snapshot()
            if p.pid in self.identities:
                break
            if p.poll() is not None or self.clock()>=deadline:
                raise RuntimeError(f'{name} exited or ownership could not be verified')
            self.sleep(.02)
        return p

    def wait(self,target,timeout):
        end=self.clock()+timeout
        while target.poll() is None:
            if self.clock()>=end:
                raise TimeoutError('bounded run timeout')
            if any(p is not target and p.poll() is not None for _,p in self.children):
                raise RuntimeError('support process exited early')
            self.snapshot(); self.sleep(.1)
        if target.returncode:
            raise RuntimeError(f'observer exited {target.returncode}')

    def cleanup(self):
        for sig,grace in ((signal.SIGINT,3.),(signal.SIGTERM,2.),(signal.SIGKILL,1.)):
            self.snapshot()
            for ident in list(self.identities.values()):
                cur=self.proc.get(ident['pid'])
                if owned(cur,ident,self.token,self.domain) and cur['state']!='Z':
                    try: self.proc.send(ident['pid'],sig)
                    except ProcessLookupError: pass
            end=self.clock()+grace
            while self.clock()<end:
                for _,p in self.children: p.poll()
                self.snapshot()
                live=[]
                for i in self.identities.values():
                    current=self.proc.get(i['pid'])
                    if owned(current,i,self.token,self.domain) and current['state']!='Z':live.append(i)
                if not live: break
                self.sleep(.05)
        self.snapshot()
        leftovers=[]
        for ident in self.identities.values():
            cur=self.proc.get(ident['pid'])
            if owned(cur,ident,self.token,self.domain) and cur['state']!='Z': leftovers.append(ident)
        for handle in self.logs: handle.close()
        (self.out/'cleanup.json').write_text(json.dumps(dict(remaining=leftovers),indent=2))
        if leftovers: raise RuntimeError('owned processes remain; inspect cleanup.json')
        if self.persistence_errors: raise RuntimeError('process manifest persistence failed: '+self.persistence_errors[-1])
