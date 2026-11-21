function dx = dynamics(x, u)
    % dynamics - Computes the angular dynamics of the system
    %
    % Inputs:
    %   x : [theta; theta_dot]  -> angular position and velocity [rad, rad/s]
    %   u : control input (motor current)
    %
    % Output:
    %   dx : [theta_dot; theta_ddot]  -> state derivatives

    % === Global parameters ===
    global I_total lever2motor b_bearing K g ...
           m_motor m_imuss lever2imuss

    % === State unpacking ===
    theta     = x(1);   % angular position [rad]
    theta_dot = x(2);   % angular velocity [rad/s]

    % Positive theta is counterclockwise. Gravity acts downward, so its
    % torque is -m*g times the horizontal position in the fixed frame.
    x_motor = lever2motor(1)*cos(theta) - lever2motor(2)*sin(theta);
    x_imuss = lever2imuss(1)*cos(theta) - lever2imuss(2)*sin(theta);
    tau_gravity = -g*(m_motor*x_motor + m_imuss*x_imuss);
    tau_thrust = K*u*lever2motor(1);
    theta_ddot = (tau_gravity + tau_thrust - b_bearing*theta_dot)/I_total;

    % === State derivative ===
    dx = [theta_dot; theta_ddot];
end
