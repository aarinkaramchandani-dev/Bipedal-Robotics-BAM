"""
The STS3215 servo models used across this repo, in one place.

  load_servo_model("m1")       BAM's simple model of the STS3215 (7.4 V)
  load_servo_model("m6")       BAM's detailed model
  load_servo_model("standin")  a simulated stand-in for our real servos: BAM's m6
                               with worn-servo changes (more friction, weaker motor).
                               Used as the "real robot" until we have hardware data.

All models run at kp=32 and 7.4 V, the settings we plan to use on the robot.
"""

from bam.model import load_model, load_model_from_dict

MOTOR = "feetech_sts3215_7_4V"
KP = 32
VIN = 7.4

# How the simulated stand-in differs from BAM's m6 model
STANDIN_FRICTION_FACTOR = 1.4  # 40% more friction (wear, tighter gears ...)
STANDIN_KT_FACTOR = 0.92       # slightly weaker motors


def standin_params():
    """Parameters of the simulated stand-in servo, as a dict BAM can load."""
    base = load_model(motor_name=MOTOR, model="m6")
    params = {k: p.value for k, p in base.get_parameters().items()}
    for k in params:
        if "friction" in k:
            params[k] *= STANDIN_FRICTION_FACTOR
    params["kt"] *= STANDIN_KT_FACTOR
    params["model"], params["actuator"] = "m6", "sts3215"
    return params


def load_servo_model(kind):
    """Load a BAM servo model ("m1" ... "m6" or "standin"), set to kp=32, 7.4 V."""
    if kind == "standin":
        model = load_model_from_dict(standin_params())
    else:
        model = load_model(motor_name=MOTOR, model=kind)
    model.actuator.kp, model.actuator.vin = KP, VIN
    return model
