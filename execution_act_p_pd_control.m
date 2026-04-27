%pixhawk
clc % clear command window
clear variables % clear workspace
close all % close any open windows(figures/plots)

parameters_p_pd_control

global T1d_ T2d_ T3d_ T4d_

%% define additional variables
t_final = 5 ;
t_interval = 0.01 ;
init_val = [0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0];
t_m =[] ;
phi_m = [] ;
theta_m = [];
psi_m = [] ;
z_im = [] ;
phi_d = 10 * (pi / 180) ;
e_phi_prev = 0 ;
theta_d = 10 * (pi / 180) ;
e_theta_prev = 0 ;
psi_d = 10 * (pi / 180) ;
e_psi_prev = 0 ;
e_p_prev = 0 ;
e_q_prev = 0 ;
e_r_prev = 0 ;

%% loop
for i = 0 : t_interval : t_final
    %sensor data
    phi_ = init_val(1,1) ;
    theta_ = init_val(1,2) ;
    psi_ = init_val(1,3) ;
    x_i = init_val(1,4) ;
    y_i = init_val(1,5) ;
    z_i = init_val(1,6) ;
    u_ = init_val(1,7) ;
    v_ = init_val(1,8) ;
    w_ = init_val(1,9) ;
    p_ = init_val(1,10) ;
    q_ = init_val(1,11) ;
    r_ = init_val(1,12) ;
    T1_ = init_val(1,13) ;
    T2_ = init_val(1,14) ;
    T3_ = init_val(1,15) ;
    T4_ = init_val(1,16) ;

    e_phi = phi_d - phi_ ;
    p_d = kp_phi*e_phi ;
    e_phi_prev = e_phi ;
    e_p = p_d - p_ ; 
    der_e_p = (e_p - e_p_prev)/t_interval ;
    u_phi_d = kpp_phi*e_p + kdp_phi*der_e_p ;
    e_p_prev = e_p ;

    e_theta = theta_d - theta_ ;
    q_d = kp_theta*e_theta ;
    e_theta_prev = e_theta ;
    e_q = q_d - q_ ; 
    der_e_q = (e_q - e_q_prev)/t_interval ;
    u_theta_d = kpp_theta*e_q + kdp_theta*der_e_q ;
    e_q_prev = e_q ;

    e_psi = psi_d - psi_ ;
    r_d = kp_psi*e_psi ;
    e_psi_prev = e_psi ;
    e_r = r_d - r_ ; 
    der_e_r = (e_r - e_r_prev)/t_interval ;
    u_psi_d = kpp_psi*e_r + kdp_psi*der_e_r ;
    e_r_prev = e_r ;

    % data logging
    phi_m = [phi_m phi_] ;
    theta_m = [theta_m theta_] ;
    psi_m = [psi_m psi_] ;
    z_im = [z_im z_i] ;

    %control loop inputs

    A = [0 -l_ 0 l_ ; l_ 0 -l_ 0 ; -d_/b_ d_/b_ -d_/b_ d_/b_ ; -1 -1 -1 -1] ;
    C = [u_phi_d ; u_theta_d ; u_psi_d ; -m_ * g_*cos(theta_)*cos(phi_)] ;
    B = inv(A)*C ;
    T1d_ = B(1);
    T2d_ = B(2);
    T3d_ = B(3);
    T4d_ = B(4);

    %propagation using ode45
    [t,Y_] = ode45(@Quad_plus_model_6DoF_Act,[i , i+t_interval , i + 2*t_interval],init_val);
    t_m = [t_m t(2,:)] ;
    init_val = Y_(2,:) ;
end

%% plots
figure;

subplot(2,2,1) % row, col, index of plot
plot(t_m , phi_m * (180/pi))
xlabel('t,s')
ylabel('phi,deg')

subplot(2,2,2)
plot(t_m , theta_m * (180/pi))
xlabel('t,s')
ylabel('theta , deg')

subplot(2,2,3)
plot(t_m , psi_m * (180/pi))
xlabel('t,s')
ylabel('psi,deg')

subplot(2,2,4)
plot(t_m , z_im)
xlabel('t,s')
ylabel('altitude,m')

