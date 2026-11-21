function linearized_tf = linearizedTF()
    % linearizedTF - Constructs the linearized transfer function of the system.
    %
    % Output:
    %   linearized_tf : Linearized transfer function (tf object)
    %
    % Example:
    %   G = linearizedTF();
    %   step(G);    % Visualize step response

    % === Global parameters ===
    global K L I_total b_bearing g m_motor m_imuss lever2motor lever2imuss

    % Define Laplace variable
    s = tf('s');

    % Gravity contributes +k_g*theta on the right side of the motion law.
    k_g = g*(m_motor*lever2motor(2) + m_imuss*lever2imuss(2));
    linearized_tf = K*L/(I_total*s^2 + b_bearing*s - k_g);
end
