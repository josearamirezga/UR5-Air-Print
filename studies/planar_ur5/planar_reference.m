function r = planar_reference(input_file,p)
%PLANAR_REFERENCE Preserve ROS process vertices; rebuild planar transfers.
% Each segment uses a rest-to-rest quintic; not the ROS retiming/blending.
A=readmatrix(input_file); ids=unique(A(:,1),'stable');
clear_z=p.origin_xz_m(2)+max(A(:,4))+p.lift_m;
pos=p.origin_xz_m'+A(1,3:4); pos(2)=clear_z;
points=pos; phases=0; kinds=0; strokes=0; durations=p.hold_s;
for id=ids'
    rows=A(A(:,1)==id,:); xy=rows(:,3:4)+p.origin_xz_m';
    next=[xy(1,1),clear_z];
    add(next,2,0,id,p.transfer_peak_speed_m_s);
    add(xy(1,:),2,0,id,p.transfer_peak_speed_m_s);
    for j=2:size(xy,1), add(xy(j,:),1,rows(j,2),id,p.process_peak_speed_m_s); end
    add([xy(end,1),clear_z],2,0,id,p.transfer_peak_speed_m_s);
end
points(end+1,:)=points(end,:); phases(end+1)=0; kinds(end+1)=0;
strokes(end+1)=0; durations(end+1)=p.hold_s;
N=round(sum(durations)/p.controller_dt_s)+1;
r.t=(0:N-1)'*p.controller_dt_s;
r.q=zeros(N,3); r.dq=zeros(N,3); r.xz=zeros(N,2);
r.phase=zeros(N,1); r.kind=zeros(N,1); r.stroke=zeros(N,1);
r.min_abs_sin_elbow=1; r.max_ik_residual_m=0;
idx=1; from=points(1,:);
for segment=1:size(points,1)
    T=durations(segment); n=round(T/p.controller_dt_s);
    for k=0:n-1
        u=k/n; s=10*u^3-15*u^4+6*u^5;
        sd=(30*u^2-60*u^3+30*u^4)/T;
        xy=from+s*(points(segment,:)-from);
        vel=sd*(points(segment,:)-from);
        q=planar_ik(xy,p);
        [~,~,~,aux]=planar_model(q,zeros(3,1),p);
        dq=aux.J\[vel';0];
        r.q(idx,:)=q'; r.dq(idx,:)=dq'; r.xz(idx,:)=xy;
        r.phase(idx)=phases(segment); r.kind(idx)=kinds(segment); r.stroke(idx)=strokes(segment);
        r.min_abs_sin_elbow=min(r.min_abs_sin_elbow,abs(sin(q(2))));
        r.max_ik_residual_m=max(r.max_ik_residual_m,norm(aux.tcp_xz-xy'));
        idx=idx+1;
    end
    from=points(segment,:);
end
r.q(end,:)=planar_ik(from,p)'; r.xz(end,:)=from;
assert(idx==N,'Reference sample count mismatch.');
assert(all(max(abs(r.dq),[],1)'<p.velocity_limit_rad_s));
r.strokes=numel(ids); r.process_length_m=0;
for id=ids'
    v=A(A(:,1)==id,3:4); r.process_length_m=r.process_length_m+sum(vecnorm(diff(v),2,2));
end
    function add(to,phase,kind,stroke,vmax)
        distance=norm(to-points(end,:));
        if distance<1e-12, return; end
        T=ceil(max(p.minimum_segment_time_s,1.875*distance/vmax)/p.controller_dt_s)*p.controller_dt_s;
        points(end+1,:)=to; phases(end+1)=phase; kinds(end+1)=kind;
        strokes(end+1)=stroke; durations(end+1)=T;
    end
end
