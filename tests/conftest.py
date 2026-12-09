import numpy as np
import pytest

from scanapp import sim


@pytest.fixture(scope="session")
def sphere_project(tmp_path_factory):
    """Noise-free off-center sphere, one stop per degree."""
    return sim.write_project(tmp_path_factory.mktemp("sphere"), sim.sphere([8, 0, 25], 20),
                             np.arange(0, 360, 1.0), np.arange(5.0, 45.0, 0.25), noise_mm=0.0)
