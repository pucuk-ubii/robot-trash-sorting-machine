
class PIDController:
    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral = 0.0
        self.previous_error = 0.0

    def compute(self, setpoint, measured_value, dt):
        if dt <= 0:
            raise ValueError("dt harus lebih dari 0")
        error = setpoint - measured_value

        self.integral += error * dt
        derivative = (error - self.previous_error) / dt

        output = (
            self.kp * error
            + self.ki * self.integral
            + self.kd * derivative
        )

        self.previous_error = error
        return output


if __name__ == "__main__":
    pid = PIDController(kp=1.0, ki=0.1, kd=0.05)

    setpoint = 100
    measured_value = 80
    dt = 0.1

    output = pid.compute(setpoint, measured_value, dt)

    print("Trash Sorting Robot - PID Controller")
    print(f"Setpoint: {setpoint}")
    print(f"Measured Value: {measured_value}")
    print(f"PID Output: {output:.2f}")
