from pathlib import Path
import threading,time,pytest,yaml
from jetmax_joint_nodes.backends import FakeBackend
from jetmax_joint_nodes.session import SharedSession
def make():
    config=yaml.safe_load((Path(__file__).parents[1]/'config/fake.yaml').read_text())
    return SharedSession(FakeBackend(),config,control_enabled=True)
def wait(pred):
    end=time.monotonic()+2.5
    while not pred() and time.monotonic()<end:time.sleep(.005)
    assert pred()
def test_startup_stall_recovers_only_after_fresh_round():
    s=make()
    original=s.backend.read
    hold,release=threading.Event(),threading.Event()
    reads=[]
    def read(sid,timeout):
        reads.append(sid)
        if len(reads)==1:
            hold.set()
            release.wait(2)
            return 999
        if sid==3 and len(reads)<8:raise TimeoutError('missing')
        return original(sid,timeout)
    s.backend.read=read
    s.start()
    try:
        assert hold.wait(1)
        wait(lambda: s._awaiting_fresh_arm)
        assert len(reads)==1 and not s.fault
        for name in s.joints:
            assert not s.snapshot(name)['control_enabled']
            with pytest.raises(ValueError):s.reserve(name,65 if name=='gripper' else 530,100)
        release.set()
        wait(lambda:len(reads)>=4)
        assert s.snapshot('arm_base')['position_raw']!=999
        wait(lambda:not s._awaiting_fresh_arm)
        assert all(s.snapshot(n)['feedback_valid'] for n in s.joints if n!='gripper')
        assert not s.fault and not s.backend.events
    finally:
        release.set()
        assert s.close()
def test_read_stall_after_reservation_remains_latched():
    s=make()
    hold,release=threading.Event(),threading.Event()
    original=s.backend.read
    def stall(sid,timeout):
        hold.set()
        release.wait(2)
        return original(sid,timeout)
    s.start()
    try:
        wait(lambda:s.snapshot('arm_base')['feedback_valid'])
        op=s.reserve('arm_base',520,1500)
        s.backend.read=stall
        assert hold.wait(1)
        wait(lambda:bool(s.fault))
        assert op.done.is_set() and op.outcome=='io_error'
        release.set()
        time.sleep(.1)
        assert s.fault and not s._awaiting_fresh_arm
        with pytest.raises(ValueError):s.reserve('arm_base',530,1500)
        assert not any(event[0]=='move' for event in s.backend.events)
    finally:
        release.set()
        assert s.close()
