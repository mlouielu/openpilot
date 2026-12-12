from types import SimpleNamespace

import numpy as np

from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE, LongitudinalMpc


def radar_state(d_rel: float, v_lead: float):
  lead = SimpleNamespace(present=True, dRel=d_rel, vLead=v_lead, aLeadK=0., aLeadTau=1.5, modelProb=0.)
  return SimpleNamespace(leadOne=lead, leadTwo=SimpleNamespace(present=False))


def plan(d_rel: float, v_ego: float, v_lead: float, stop_distance=None):
  mpc = LongitudinalMpc()
  mpc.set_cur_state(v_ego, 0.)
  mpc.update(None, radar_state(d_rel, v_lead), t_follow=1.4, stop_distance=stop_distance)
  return np.copy(mpc.a_solution)


class TestMpcStopDistance:
  def test_same_as_the_lead_nearer(self):
    # stopping 2 m nearer is the built-in STOP_DISTANCE with the lead 2 m farther away
    for d_rel, v_ego, v_lead in ((15., 5., 0.), (30., 15., 10.), (60., 25., 25.)):
      np.testing.assert_allclose(plan(d_rel, v_ego, v_lead, stop_distance=STOP_DISTANCE - 2.), plan(d_rel + 2., v_ego, v_lead), atol=1e-4)

  def test_default_unchanged(self):
    np.testing.assert_allclose(plan(20., 8., 0., stop_distance=STOP_DISTANCE), plan(20., 8., 0.), atol=1e-9)
