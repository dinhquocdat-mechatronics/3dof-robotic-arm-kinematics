function C = C_func(in1,in2,in3)
%C_FUNC  Coriolis/centrifugal matrix C(theta, dtheta) (Christoffel symbols).
%   C = C_func(theta, dtheta, par),  par = arm_params().vec
%   Generated with the MATLAB Symbolic Math Toolbox; dM/dt - 2C is skew-symmetric.
L1 = in3(:,7);
L2 = in3(:,8);
dtheta1 = in2(1,:);
dtheta2 = in2(2,:);
dtheta3 = in2(3,:);
lc1 = in3(:,5);
lc2 = in3(:,6);
m1 = in3(:,1);
m2 = in3(:,2);
m_cam = in3(:,3);
theta2 = in1(2,:);
theta3 = in1(3,:);
t2 = sin(theta3);
t3 = L2.*m_cam;
t4 = lc2.*m2;
t5 = L1.^2;
t7 = lc1.^2;
t9 = theta2.*2.0;
t10 = theta3.*2.0;
t11 = sin(t9);
t12 = t9+theta3;
t14 = t9+t10;
t15 = t3+t4;
t17 = (L1.*t2.*t3)./2.0;
t18 = (L1.*t2.*t4)./2.0;
t13 = sin(t12);
t16 = sin(t14);
t21 = (m2.*t5.*t11)./2.0;
t22 = (m_cam.*t5.*t11)./2.0;
t23 = (m1.*t7.*t11)./2.0;
t19 = L1.*t3.*t13;
t20 = L1.*t4.*t13;
t26 = (lc2.*t4.*t16)./2.0;
t27 = (L2.*t3.*t16)./2.0;
t24 = t19./2.0;
t25 = t20./2.0;
t30 = t19+t20+t21+t22+t23+t26+t27;
t28 = t17+t18+t24+t25+t26+t27;
t31 = dtheta1.*t30;
t29 = dtheta1.*t28;
C = reshape([-dtheta3.*t28-dtheta2.*t30,t31,t29,-t31,-L1.*dtheta3.*t2.*t15,L1.*dtheta2.*t2.*t15,-t29,-L1.*t2.*t15.*(dtheta2+dtheta3),0.0],[3,3]);
end
