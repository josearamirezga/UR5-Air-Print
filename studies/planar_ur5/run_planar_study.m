function summary = run_planar_study(output_dir)
%RUN_PLANAR_STUDY Reproduce the planar UR5 study using base MATLAB only.
% Run from this directory: run_planar_study
root=fileparts(mfilename('fullpath'));
if nargin<1, output_dir=fullfile(root,'results'); end
if ~isfolder(output_dir), mkdir(output_dir); end
p=planar_parameters(); fprintf('Generating planar reference from ROS layer...\n');
r=planar_reference(fullfile(root,'input','ros_layer.csv'),p);
summary.matlab_version=version; summary.parameters=p;
summary.source=jsondecode(fileread(fullfile(root,'input','source.json')));
summary.reference=rmfield(r,{'t','q','dq','xz','phase','kind','stroke'});
summary.reference.max_speed_rad_s=max(abs(r.dq),[],1);
summary.reference.max_step_rad=max(abs(diff(r.q)),[],1);
summary.validation=validate_model(p,r);
fprintf('Nominal PID + gravity, %.3f s, %d samples...\n',r.t(end),numel(r.t));
[T,summary.nominal]=planar_simulate(r,p,p,true,p.integrator_dt_s);
writetable(T,fullfile(output_dir,'nominal.csv'));
fprintf('Halving the plant integration step with the same controller clock...\n');
[refined,summary.refined]=planar_simulate(r,p,p,true,p.integrator_dt_s/2);
summary.validation.refinement_max_joint_difference_rad=max(abs(T{:,13:15}-refined{:,13:15}),[],'all');
summary.validation.refinement_tcp_rms_difference_m=abs(summary.nominal.tcp_timed_rms_m-summary.refined.tcp_timed_rms_m);
assert(summary.validation.refinement_max_joint_difference_rad<1e-5,'RK4 refinement failed.');
clear refined
fprintf('Same PID without gravity compensation...\n');
[plain,summary.pid_only]=planar_simulate(r,p,p,false,p.integrator_dt_s);
writetable(plain,fullfile(output_dir,'pid_only.csv')); clear plain
fprintf('Same controller with 20 percent heavier distal body...\n');
plant=p; plant.mass_kg(3)=1.2*p.mass_kg(3); plant.inertia_kg_m2(3)=1.2*p.inertia_kg_m2(3);
[heavy,summary.heavier_distal]=planar_simulate(r,p,plant,true,p.integrator_dt_s);
writetable(heavy,fullfile(output_dir,'heavier_distal.csv')); clear heavy
summary.passed=summary.nominal.visited_strokes==r.strokes && summary.nominal.tcp_timed_peak_m<0.01;
summary.note='A separate educational 3R plant. Timed errors, not the ROS geometric path metric. No physical robot commands.';
fid=fopen(fullfile(output_dir,'summary.json'),'w'); fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true)); fclose(fid);
save(fullfile(output_dir,'study.mat'),'summary','r','-v7');
fprintf('Completed. Nominal process TCP RMS %.6f mm, peak %.6f mm.\n',1000*summary.nominal.tcp_timed_rms_m,1000*summary.nominal.tcp_timed_peak_m);
end

function checks=validate_model(p,r)
% Finite differences provide independent checks of the analytical derivatives.
indices=round(linspace(1,numel(r.t),21)); h=1e-6;
checks.min_mass_eigenvalue_kg_m2=inf; checks.max_mass_asymmetry=0;
checks.max_gravity_gradient_error_Nm=0; checks.max_tcp_jacobian_error=0;
checks.max_skew_identity_residual=0;
for k=indices
    q=r.q(k,:)'; dq=[.1;-.2;.3]; [M,~,g,a]=planar_model(q,dq,p);
    checks.min_mass_eigenvalue_kg_m2=min(checks.min_mass_eigenvalue_kg_m2,min(eig(M)));
    checks.max_mass_asymmetry=max(checks.max_mass_asymmetry,norm(M-M','fro'));
    for j=1:3
        step=zeros(3,1); step(j)=h;
        [~,~,~,plus]=planar_model(q+step,dq,p); [~,~,~,minus]=planar_model(q-step,dq,p);
        checks.max_gravity_gradient_error_Nm=max(checks.max_gravity_gradient_error_Nm,abs((plus.potential_J-minus.potential_J)/(2*h)-g(j)));
        checks.max_tcp_jacobian_error=max(checks.max_tcp_jacobian_error,norm((plus.tcp_xz-minus.tcp_xz)/(2*h)-a.J(1:2,j)));
    end
    [Mp,~,~]=planar_model(q+h*dq,dq,p); [Mm,~,~]=planar_model(q-h*dq,dq,p);
    K=(Mp-Mm)/(2*h)-2*a.C;
    checks.max_skew_identity_residual=max(checks.max_skew_identity_residual,norm(K+K','fro'));
end
assert(checks.min_mass_eigenvalue_kg_m2>0);
assert(checks.max_mass_asymmetry<1e-12);
assert(checks.max_gravity_gradient_error_Nm<1e-5);
assert(checks.max_tcp_jacobian_error<1e-7);
assert(checks.max_skew_identity_residual<1e-6);
assert(r.max_ik_residual_m<1e-10);
end
