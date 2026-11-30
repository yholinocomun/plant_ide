function pwm = actuador(mando)
% El firmware trunca hacia cero ANTES de compensar 30 PWM.
cmd=fix(min(255,max(-255,mando)));
pwm=sign(cmd).*min(255,abs(cmd)+30).*(abs(cmd)>=3);
end
