import math
import pytest
from timed_twist import parse, preview, profile

def args(v=0.125, w=0., seconds=8.5, ramp=.5):
    return parse(["--vx",str(v),"--wz",str(w),"--duration",str(seconds),"--ramp",str(ramp)])

@pytest.mark.parametrize("cfg", [(0,0), (.36,0), (0,1.21), (.1,0,0.4,.21),
                                  (.2,0,1.,0), (.1,0,61), (math.nan,0), (0,math.inf),
                                  (.0002,0)])
def test_reject_bad_input(cfg):
    with pytest.raises(SystemExit):
        args(*cfg)

def test_no_publish_without_execute(capsys):
    a=args()
    assert not a.execute
    preview(a)
    assert "arc length=1.0000 m" in capsys.readouterr().out

@pytest.mark.parametrize("v,w",[(.125,0),(-.125,0),(.15,.333),(.15,-.333),(0,.4)])
def test_pulse(v,w):
    a=args(v,w)
    assert profile(a,-.1)==profile(a,0)==profile(a,8.5)==profile(a,9)==(0,0)
    assert profile(a,.25)==profile(a,8.25)==(v/2,w/2)
    assert profile(a,.5)==profile(a,8)==(v,w)
    samples=[profile(a,i/50) for i in range(426)]
    assert [sum(ch)/50 for ch in zip(*samples)]==pytest.approx([8*v,8*w])
