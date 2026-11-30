"""Drive-controller cache expiry during slow physics. Wheel freshness remains independent."""
from concurrent.futures import Future
import json
from pathlib import Path
from types import SimpleNamespace as NS

from osp_mission.drive_readiness import DriveReadiness
from osp_mission.mission import Mission


class Client:
    def service_is_ready(self):
        return True

    def call_async(self, _request):
        self.future=Future()
        return self.future

    def remove_pending_request(self,_future):
        pass

    def reply(self,state):
        self.future.set_result(NS(controller=[NS(name='diffdrive_controller',state=state)]))


def test_slow_physics_retains_fresh_active_state_and_honors_negative_reply():
    rows=[json.loads(s) for s in (Path(__file__).parent/'drive-clock-replay.jsonl').read_text().splitlines()]
    prev,empty=next((a,b) for a,b in zip(rows,rows[1:]) if a['controllers'] and not b['controllers'])
    assert empty['sim']-empty['wheel']<.02 and empty['wall']-prev['wall']>5.
    for key,expected in [('sim',True),('wall',False)]:
        clock=[prev[key]]
        c=Client()
        drive=DriveReadiness(NS(create_client=lambda *_:c),clock=lambda:clock[0])
        drive.poll()
        c.reply('active')
        assert drive.ready()
        clock[0]=empty[key]
        assert drive.ready() is expected
        clock[0]+=1.1
        drive.poll()
        c.reply('inactive')
        assert not drive.ready()


def test_clock_reset_requires_a_new_positive_response():
    clock=[9.]
    c=Client()
    drive=DriveReadiness(NS(create_client=lambda *_:c),clock=lambda:clock[0])
    drive.poll()
    c.reply('active')
    assert drive.ready()
    clock[0]=10.1
    drive.poll()
    old=c.future
    clock[0]=1.
    assert not drive.ready()
    assert old.cancelled() and c.future is not old
    c.reply('active')
    assert drive.ready()


def test_mission_uses_simulator_time_when_configured():
    owner=NS(get_parameter=lambda _:NS(value=True),get_clock=lambda:NS(now=lambda:NS(nanoseconds=3_000_000_000)))
    assert Mission.now(owner)==3.
