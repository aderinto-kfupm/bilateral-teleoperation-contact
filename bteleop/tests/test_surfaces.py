"""End-to-end: the scripted operator (R2 fully pressed) on every surface, with the joint-torque force estimate.
The paper method (C) must pass on flat surfaces and the wall; the extension (X) must pass everywhere."""
import pytest

from bteleop.studies import trial


@pytest.mark.parametrize("surface", ["plate", "slope", "wall"])
def test_paper_method_passes_on_flat_surfaces(surface):
    m = trial("C", surface)
    assert m["success"], m["fail_reason"]
    assert abs(m["fn_mean"] - 10.0) < 1.0                      # saturation holds f_th


@pytest.mark.parametrize("surface", ["cylinder", "dome", "sshape"])
def test_extension_tracks_5N_on_curved_surfaces(surface):
    m = trial("X", surface)
    assert m["success"], m["fail_reason"]
    assert m["fn_rms_err_to_fdes"] < 1.0


def test_guidance_fixture_keeps_a_drifting_operator_on_the_dome_path():
    """Operator whose stick drifts sideways (2x the tangential speed): X leaves the path, Xguide stays on it."""
    free, guided = trial("X", "dome", wander=2.0), trial("Xguide", "dome", wander=2.0)
    assert not free["success"] and free["path_err_rms_mm"] > 15
    assert guided["success"], guided["fail_reason"]
    assert guided["path_err_rms_mm"] < 5


def test_paper_method_fails_on_the_s_surface():
    """The fixed saturation level cannot follow a surface that rises 2 cm (crest) then falls away (trough)."""
    m = trial("C", "sshape")
    assert not m["success"] and m["fn_peak"] > 20
