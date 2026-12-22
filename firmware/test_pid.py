from pytest import approx
from pid import PIDController

def test_output_pid():
    pid = PIDController(1.0, 0.1, 0.05)
    assert pid.compute(100, 80, 0.1) == approx(30.2)
