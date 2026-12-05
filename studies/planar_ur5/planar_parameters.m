function p = planar_parameters()
%PLANAR_PARAMETERS Declared 3R educational reduction, not a hardware model.
% SI units. Angles are relative planar rotations, not UR pendant angles.
% UR data: Universal Robots DH table, UR5 (not UR5e), retrieved 2026-12-04.
p.length_m = [0.425; 0.39225; 0.174];
p.shoulder_height_m = 0.089159;
% The wrist group and the ROS gripper are lumped into the third planar rod.
p.mass_kg = [8.393; 2.33; 1.219 + 1.219 + 0.1879 + 0.45];
% Uniform rods: these COM positions and inertias are assumptions, not UR data.
p.com_m = p.length_m/2;
p.inertia_kg_m2 = p.mass_kg .* p.length_m.^2/12;
p.gravity_m_s2 = 9.81;
p.viscous_Nm_s_rad = [0.30; 0.20; 0.05]; % assumed viscous friction
p.torque_limit_Nm = [150; 150; 28]; % UR description 3.6.1 simulation bounds
p.joint_limit_rad = [2*pi; pi; 2*pi];
p.velocity_limit_rad_s = pi*ones(3,1);
p.Kp_Nm_rad = [450; 300; 100];
p.Ki_Nm_rad_s = [120; 80; 25];
p.Kd_Nm_s_rad = [55; 35; 12];
p.antiwindup_time_s = 0.10;
p.controller_dt_s = 0.002;
p.integrator_dt_s = 0.001;
p.process_peak_speed_m_s = 0.035;
p.transfer_peak_speed_m_s = 0.070;
p.minimum_segment_time_s = 0.026;
p.hold_s = 2.5;
p.origin_xz_m = [0.46; 0.35];
p.lift_m = 0.035;
p.tool_angle_rad = -pi/2;
p.initial_error_rad = pi/180*[1; -1; 0.5];
end
