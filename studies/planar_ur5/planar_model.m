function [M,c,g,a] = planar_model(q,dq,p)
%PLANAR_MODEL Coupled rigid 3R dynamics from COM Jacobians and energy.
% M(q) ddq + c(q,dq) + g(q) + B*dq = applied torque.
q=q(:); dq=dq(:); phi=cumsum(q);
dir=[cos(phi)';sin(phi)']; normal=[-sin(phi)';cos(phi)'];
M=zeros(3); dM=zeros(3,3,3); g=zeros(3,1); U=0;
for i=1:3
    lengths=p.length_m; lengths(i)=p.com_m(i); lengths(i+1:end)=0;
    J=zeros(2,3); H=zeros(2,3,3);
    for j=1:i
        J(:,j)=normal(:,j:i)*lengths(j:i);
        for k=1:i
            first=max(j,k);
            H(:,j,k)=-dir(:,first:i)*lengths(first:i);
        end
    end
    w=zeros(3,1); w(1:i)=1;
    M=M+p.mass_kg(i)*(J'*J)+p.inertia_kg_m2(i)*(w*w');
    for k=1:3
        dM(:,:,k)=dM(:,:,k)+p.mass_kg(i)*(H(:,:,k)'*J+J'*H(:,:,k));
    end
    g=g+p.mass_kg(i)*p.gravity_m_s2*J(2,:)';
    pc=[0;p.shoulder_height_m]+dir*lengths;
    U=U+p.mass_kg(i)*p.gravity_m_s2*pc(2);
end
C=zeros(3);
for i=1:3
    for j=1:3
        for k=1:3
            C(i,j)=C(i,j)+0.5*(dM(i,j,k)+dM(i,k,j)-dM(j,k,i))*dq(k);
        end
    end
end
c=C*dq;
if nargout>3
    a.C=C; a.dM=dM; a.potential_J=U;
    a.points_xz=[0;p.shoulder_height_m]+[zeros(2,1),cumsum(dir.*p.length_m',2)];
    a.tcp_xz=a.points_xz(:,end);
    a.J=zeros(3); a.J(3,:)=1;
    for j=1:3, a.J(1:2,j)=normal(:,j:3)*p.length_m(j:3); end
end
end
