function [T,metrics] = planar_simulate(r,nominal,plant,use_gravity,inner_dt)
%PLANAR_SIMULATE Digital PID; zero-order-held torque; RK4 plant integration.
n=numel(r.t); q=r.q(1,:)'+nominal.initial_error_rad; dq=zeros(3,1); eta=zeros(3,1);
Q=zeros(n,3); DQ=Q; U=Q; Raw=Q; E=Q; X=zeros(n,2); phi=zeros(n,1);
substeps=round(nominal.controller_dt_s/inner_dt);
assert(abs(substeps*inner_dt-nominal.controller_dt_s)<1e-12);
for k=1:n
    [~,~,g,a]=planar_model(q,dq,nominal);
    e=r.q(k,:)'-q; de=r.dq(k,:)'-dq;
    raw=nominal.Kp_Nm_rad.*e+nominal.Kd_Nm_s_rad.*de+eta+double(use_gravity)*g;
    tau=max(-nominal.torque_limit_Nm,min(nominal.torque_limit_Nm,raw));
    Q(k,:)=q'; DQ(k,:)=dq'; U(k,:)=tau'; Raw(k,:)=raw'; E(k,:)=eta';
    X(k,:)=a.tcp_xz'; phi(k)=sum(q);
    if k==n, break; end
    eta=eta+nominal.controller_dt_s*(nominal.Ki_Nm_rad_s.*e+(tau-raw)/nominal.antiwindup_time_s);
    y=[q;dq];
    for j=1:substeps
        k1=rhs(y); k2=rhs(y+inner_dt*k1/2);
        k3=rhs(y+inner_dt*k2/2); k4=rhs(y+inner_dt*k3);
        y=y+inner_dt*(k1+2*k2+2*k3+k4)/6;
    end
    q=y(1:3); dq=y(4:6);
    assert(all(isfinite(y)) && all(abs(q)<plant.joint_limit_rad),'Simulation escaped its joint limits.');
end
data=[r.t,r.phase,r.kind,r.stroke,r.xz,r.q,r.dq,Q,DQ,U,Raw,E,X,phi];
names={'time_s','phase','kind','stroke','ref_x_m','ref_z_m',...
    'ref_q1_rad','ref_q2_rad','ref_q3_rad','ref_dq1_rad_s','ref_dq2_rad_s','ref_dq3_rad_s',...
    'q1_rad','q2_rad','q3_rad','dq1_rad_s','dq2_rad_s','dq3_rad_s',...
    'tau1_Nm','tau2_Nm','tau3_Nm','raw_tau1_Nm','raw_tau2_Nm','raw_tau3_Nm',...
    'integral1_Nm','integral2_Nm','integral3_Nm','x_m','z_m','phi_rad'};
T=array2table(data,'VariableNames',names);
mask=r.phase==1; err=r.q-Q; tcp=vecnorm(r.xz-X,2,2);
metrics.duration_s=r.t(end); metrics.process_samples=nnz(mask);
metrics.joint_rms_rad=sqrt(mean(err(mask,:).^2,1)); metrics.joint_peak_rad=max(abs(err(mask,:)),[],1);
metrics.full_run_joint_rms_rad=sqrt(mean(err.^2,1));
metrics.tcp_timed_rms_m=sqrt(mean(tcp(mask).^2)); metrics.tcp_timed_peak_m=max(tcp(mask));
metrics.orientation_rms_rad=sqrt(mean((phi(mask)-nominal.tool_angle_rad).^2));
metrics.orientation_peak_rad=max(abs(phi(mask)-nominal.tool_angle_rad));
metrics.peak_torque_Nm=max(abs(U),[],1); metrics.peak_speed_rad_s=max(abs(DQ),[],1);
metrics.saturated_samples_per_joint=sum(abs(Raw-U)>1e-10,1);
metrics.peak_integral_Nm=max(abs(E),[],1);
metrics.final_joint_error_rad=err(end,:);
metrics.visited_strokes=numel(unique(r.stroke(mask)));
assert(all(metrics.peak_speed_rad_s'<plant.velocity_limit_rad_s));
    function dy=rhs(y)
        [mass,coriolis,gravity]=planar_model(y(1:3),y(4:6),plant);
        ddq=mass\(tau-coriolis-gravity-plant.viscous_Nm_s_rad.*y(4:6));
        dy=[y(4:6);ddq];
    end
end
