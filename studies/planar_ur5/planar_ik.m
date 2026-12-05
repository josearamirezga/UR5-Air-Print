function q = planar_ik(xz,p)
%PLANAR_IK Fixed elbow-up branch in the local X-Z plane.
w=xz(:)-p.length_m(3)*[cos(p.tool_angle_rad);sin(p.tool_angle_rad)];
w(2)=w(2)-p.shoulder_height_m;
D=(w'*w-p.length_m(1)^2-p.length_m(2)^2)/(2*prod(p.length_m(1:2)));
assert(abs(D)<1-1e-8,'Target unreachable or at the extended/folded singularity.');
q2=-acos(D);
q1=atan2(w(2),w(1))-atan2(p.length_m(2)*sin(q2),p.length_m(1)+p.length_m(2)*cos(q2));
q=[q1;q2;p.tool_angle_rad-q1-q2];
assert(all(abs(q)<p.joint_limit_rad),'Planar angle limit exceeded.');
end
