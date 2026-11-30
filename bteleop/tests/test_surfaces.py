"""End-to-end: the scripted operator (R2 fully pressed) on every surface, with the joint-torque force estimate.
The paper method (C) must pass on flat surfaces and the wall; the extension (X) must pass everywhere."""
import pytest

from bteleop.studies import trial


@pytest.mark.parametrize("surface", ["plate", "slope", "wall"])
def test_paper_method_passes_on_flat_surfaces(surface):
    m = trial("C", surface)
    assert m["success"], m["fail_reason"]
    assert abs(m["fn_mean"] - 10.0) < 1.0                      # saturation holds f_th


@pytest.mark.parametrize("surface", ["cylinder", "dome"])
def test_extension_tracks_5N_on_curved_surfaces(surface):
    m = trial("X", surface)
    assert m["success"], m["fail_reason"]
    assert m["fn_rms_err_to_fdes"] < 1.0
