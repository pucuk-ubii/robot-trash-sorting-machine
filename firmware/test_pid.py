from pytest import approx
from pid import PIDController

def test_output_pid():
    pid = PIDController(1.0, 0.1, 0.05)
    assert pid.compute(100, 80, 0.1) == approx(30.2)

def test_anti_windup():
    pid = PIDController(0, 1.0, 0, limit=5)
    for _ in range(100):
        assert pid.compute(10, 0, 0.1) <= 5
    assert pid.integral <= 5

def test_anti_windup_batas_bawah():
    pid = PIDController(0, 1.0, 0, limit=5)
    for _ in range(100):
        assert pid.compute(-10, 0, 0.1) >= -5
    assert pid.integral >= -5
