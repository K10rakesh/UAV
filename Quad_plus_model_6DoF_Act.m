% Contains the Newton-Euler 6Dof State Equations with motor dynamics

function Xdot = Quad_plus_model_6DoF_Act(t,x)
parameters;
global T1d_ T2d_ T3d_ T4d_ ;
    phi_ = x(1);     % Euler Angles
    theta_ = x(2);
    psi_ = x(3);
    x_i = x(4);      % Inertial Cordinates
    y_i = x(5);
    z_i = x(6);
    u_ = x(7);       % Velocity Along body frame
    v_ = x(8);
    w_ = x(9);
    p_ = x(10);      % Angular velocy along body frame
    q_ = x(11);
    r_ = x(12);
    T1_ = x(13) ;
    T2_ = x(14) ;
    T3_ = x(15) ;
    T4_ = x(16) ;

    % ================= FORCES =================
    
    Fbx = -m_*g_*sin(theta_);
    Fby = m_*g_*cos(theta_)*sin(phi_);
    Fbz = -(T1_ + T2_ + T3_ + T4_) + m_*g_*cos(theta_)*cos(phi_);
    
    % ================= TORQUES =================
    
    tau_x = l_*(T4_ - T2_);
    tau_y = l_*(T1_ - T3_);
    tau_z = (d_*(-T1_ + T2_ -T3_ + T4_))/b_;
    
    % ================= ROTATION MATRIX =================
    
    R = [cos(theta_)*cos(psi_) ...
         sin(phi_)*sin(theta_)*cos(psi_) - cos(phi_)*sin(psi_) ...
         cos(phi_)*sin(theta_)*cos(psi_) + sin(phi_)*sin(psi_);
    
         cos(theta_)*sin(psi_) ...
         sin(phi_)*sin(theta_)*sin(psi_) + cos(phi_)*cos(psi_) ...
         cos(phi_)*sin(theta_)*sin(psi_) - sin(phi_)*cos(psi_);
    
         -sin(theta_) ...
         sin(phi_)*cos(theta_) ...
         cos(phi_)*cos(theta_)];
    
    % ================= POSITION KINEMATICS =================
    
    pos_dot = R*[u_; v_; w_];
    
    x_dot = pos_dot(1);
    y_dot = pos_dot(2);
    z_dot = pos_dot(3);
    
    % ================= EULER RATE EQUATIONS =================
    
    phi_dot   = p_ + q_*sin(phi_)*tan(theta_) + r_*cos(phi_)*tan(theta_);
    theta_dot = q_*cos(phi_) - r_*sin(phi_);
    psi_dot   = q_*sin(phi_)/cos(theta_) + r_*cos(phi_)/cos(theta_);
    
    % ================= TRANSLATIONAL DYNAMICS =================
    
    u_dot = r_*v_ - q_*w_ + Fbx/m_;
    v_dot = p_*w_ - r_*u_ + Fby/m_;
    w_dot = q_*u_ - p_*v_ + Fbz/m_;
    
    % ================= ROTATIONAL DYNAMICS =================
    
    p_dot = (tau_x + (Iyy_-Izz_)*q_*r_)/Ixx_;
    q_dot = (tau_y + (Izz_-Ixx_)*p_*r_)/Iyy_;
    r_dot = (tau_z + (Ixx_-Iyy_)*p_*q_)/Izz_;

    %===================== MOTOR DYNAMICS ===============

    T1_dot = (-T1_ + T1d_) / tau_ ;
    T2_dot = (-T2_ + T2d_) / tau_ ;
    T3_dot = (-T3_ + T3d_) / tau_ ;
    T4_dot = (-T4_ + T4d_) / tau_ ;
    
    % ================= STATE DERIVATIVE =================
    
    Xdot = [
    phi_dot
    theta_dot
    psi_dot
    x_dot
    y_dot
    z_dot
    u_dot
    v_dot
    w_dot
    p_dot
    q_dot
    r_dot
    T1_dot
    T2_dot
    T3_dot
    T4_dot
    ];
    
end
