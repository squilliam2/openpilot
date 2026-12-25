"""Only attenuate a contribution that adds to observed outward motion."""
import pytest

from openpilot.starpilot.lateral.tests.test_sonata_lane_damping import Drive, T, picture


def response(near, drift, lead, *, prob=0.99, speed=30., changing=False):
  model = picture(place=near, heading=drift, prob=prob, plan_rate=[lead * t for t in T], v_ego=speed)
  # A planned outward movement leaves part of the side speed undamped.
  model.orientation.z = [0.0] * len(T)
  return Drive(speed).settle(model, frames=150, changing=changing)


@pytest.mark.parametrize('sign', [-1., 1.])
def test_only_outward_optional_assistance_is_reduced(sign):
  # In 1.5 s drift is 22.5 cm. Start 62 cm off-center vs on center.
  outward = sign * .005
  near = sign * .62
  base = response(0., outward, sign)
  assert base * sign > 0.
  change = response(near, outward, sign)
  assert 0. < sign * (base - change) <= 0.03 + 1e-6
  # An inward plan lead is left alone, as is a steady outward movement without a reinforcing lead.
  for lead in (-sign, 0.):
    assert response(near, outward, lead) == pytest.approx(response(0., outward, lead), abs=1e-6)
  # A return from either side gets no added resistance.
  assert response(near, -outward, -sign) == pytest.approx(response(0., -outward, -sign), abs=1e-6)


@pytest.mark.parametrize('sign', [-1., 1.])
def test_position_alone_never_steers(sign):
  assert response(sign * .74, 0., 0.) == pytest.approx(0., abs=1e-6)
  assert response(sign * .74, 0., sign) == pytest.approx(response(0., 0., sign), abs=1e-6)


@pytest.mark.parametrize('extra', [{'prob': .8}, {'speed': 18.}, {'changing': True}])
def test_uncertain_lane_slow_turn_or_signal_preserves_existing_behavior(extra):
  assert response(.62, .005, 1., **extra) == pytest.approx(response(0., .005, 1., **extra), abs=1e-6)
