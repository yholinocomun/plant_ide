function dz = derivada(z,pwm,ganancia)
% Modelo de Euler-Lagrange del avance. z=[x;v;theta;omega], unidades SI.
M=.710; mw=.095; r=.037; l=.10; Ip=.01172; P=M+3*mw;
a=M*l; Ktau=.00054*ganancia;
% Un PWM físico negativo equivale al par positivo del modelo del avance.
tau=-Ktau*pwm; th=z(3); om=z(4); ac=a*cos(th);
F=tau/r+a*sin(th)*om^2; N=-tau+9.81*a*sin(th);
det=P*Ip-ac^2;
dz=[z(2);(Ip*F-ac*N)/det;om;(P*N-ac*F)/det];
end
