"""Robustness on a straight road under GPS/heading/speed noise and packet loss.
Seeded Monte Carlo; independent Gaussian noise only (real GPS error is correlated)."""

import random

import pytest

from v2v.beam_fsm import BeamController, Inputs, State
from v2v.params import Params
from tests.helpers import own_state, packet

P = Params()


def noisy_run(seed, sp, sh, sv=0.3, loss=0.0):
    r = random.Random(seed)
    ctl = BeamController(P, own_id="own")
    ya, yb, hist = -400.0, 400.0, []
    for i in range(401):
        t = round(i * 0.1, 6)
        own = own_state(t, r.gauss(0, sp), ya + r.gauss(0, sp), 20 + r.gauss(0, sv), r.gauss(0, sh))
        if r.random() >= loss:
            ctl.on_packet(packet("o", t, 3.5 + r.gauss(0, sp), yb + r.gauss(0, sp),
                                 20 + r.gauss(0, sv), (180 + r.gauss(0, sh)) % 360), own, t)
        hist.append((t, ctl.step(t, own, Inputs(True)).state))
        ya += 2.0
        yb -= 2.0
    return hist


@pytest.mark.parametrize("sp,sh,loss,min_lead", [
    (3.0, 2.0, 0.0, 4.0),
    (5.0, 5.0, 0.0, 3.0),
    (3.0, 2.0, 0.3, 3.5),
    (5.0, 5.0, 0.5, 1.5),
])
def test_noisy_head_on_always_dips_in_time_and_never_releases_early(sp, sh, loss, min_lead):
    for seed in range(40):
        h = noisy_run(seed, sp, sh, loss=loss)
        dips = [t for t, s in h if s == State.DIPPED]
        assert dips, f"seed {seed}: never dipped"
        assert 20.0 - dips[0] >= min_lead, f"seed {seed}: dipped only {20 - dips[0]:.1f}s before crossing"
        assert all(s == State.DIPPED for t, s in h if dips[0] <= t < 19.8), f"seed {seed}: released before crossing"
        rel = next((t for t, s in h if t > 20 and s != State.DIPPED), None)
        assert rel is not None and rel - 20.0 < 3.0
