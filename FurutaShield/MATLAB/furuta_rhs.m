function dx = furuta_rhs(x, u, config, disturbance)
%FURUTA_RHS Continuous-time dynamics with arm acceleration as the input.
%   x = [arm angle; arm velocity; pendulum angle; pendulum velocity].
%   MHE supplies one acceleration disturbance per joint.

if nargin < 4
    disturbance = [0; 0];
end

model = config.model;
pivotInertia = model.inertia + model.m * model.l^2;
coupling = model.m * model.l / pivotInertia;
damping = model.damping / pivotInertia;
sinAngle = sin(x(3));
cosAngle = cos(x(3));

pendulumAcceleration = coupling * (model.g * sinAngle ...
    - model.arm_length * u * cosAngle ...
    + model.l * x(2)^2 * sinAngle * cosAngle) - damping * x(4);

dx = [x(2);
      u + disturbance(1);
      x(4);
      pendulumAcceleration + disturbance(2)];
end
