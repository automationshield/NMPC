"""Continuous-time FurutaShield dynamics shared by the controller and estimator."""

import casadi as ca


def furuta_rhs(x, u, config, disturbance=None):
    """Return the time derivative of the four-state model.

    x contains arm angle, arm velocity, pendulum angle and pendulum velocity.
    u is the commanded arm acceleration. MHE supplies an acceleration
    disturbance for each joint. NMPC uses the nominal dynamics.
    """
    model = config["model"]
    inertia = model["inertia"] + model["m"] * model["l"] ** 2
    coupling = model["m"] * model["l"] / inertia
    damping = model["damping"] / inertia
    sin_angle = ca.sin(x[2])
    cos_angle = ca.cos(x[2])
    if disturbance is None:
        disturbance = ca.SX.zeros(2)

    pendulum_acceleration = (
        coupling
        * (
            model["g"] * sin_angle
            - model["arm_length"] * u * cos_angle
            + model["l"] * x[1] ** 2 * sin_angle * cos_angle
        )
        - damping * x[3]
    )
    return ca.vertcat(
        x[1], u + disturbance[0], x[3], pendulum_acceleration + disturbance[1]
    )
