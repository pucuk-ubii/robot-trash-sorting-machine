class PIDController:
    def __init__(self, kp, ki, kd, limit=float("inf")):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.limit = limit
        self.integral = 0.0
        self.previous_error = 0.0

    def compute(self, setpoint, measured_value, dt):
        if dt <= 0:
            raise ValueError("dt harus lebih dari 0")
        error = setpoint - measured_value
        integral = self.integral + error * dt
        derivative = (error - self.previous_error) / dt
        output = self.kp * error + self.ki * integral + self.kd * derivative

        # Anti-windup: tahan integral saat keluaran saturasi
        if abs(output) <= self.limit or error * output < 0:
            self.integral = integral

        self.previous_error = error
        return max(-self.limit, min(self.limit, output))


if __name__ == "__main__":
    pid = PIDController(kp=1.0, ki=0.1, kd=0.05)
    output = pid.compute(100, 80, 0.1)

    print("Trash Sorting Robot - PID Controller")
    print(f"PID Output: {output:.2f}")


def test_anti_windup():
    pid = PIDController(0, 1.0, 0, limit=5)
    for _ in range(100):
        assert pid.compute(10, 0, 0.1) <= 5
    assert pid.integral <= 5