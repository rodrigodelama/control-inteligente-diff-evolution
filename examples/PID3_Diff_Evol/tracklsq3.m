function F = tracklsq3(pid,y)

Kp = pid(1);
Ki = pid(2);
Kd = pid(3);
%Ki=0;
 if (Kp<0 ||Kp>2||Ki<0||Ki>.1),  F=10e6;
else
 %opt = simset('solver','ode8','SrcWorkspace','Current');
 
 set_param('optsim3b/Controller','P',num2str(Kp));
 set_param('optsim3b/Controller','I',num2str(Ki));
 set_param('optsim3b/Controller','D',num2str(Kd));

 [tout,xout,yout] = sim('optsim3b',[0 20]);

drawnow;
 
F=sum(abs(yout(:,2)-yout(:,1)));
end