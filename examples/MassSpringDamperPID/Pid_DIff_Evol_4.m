		VTR = 1.e-6; 
		D = 3; 
		XVmin = [600,3000,10]; 
		XVmax = [800,8000,20];
		y=[0,0,0]; 

		NP = 30; 
		itermax = 15; 

		F = 0.8; 
		CR = 0.8; 

		strategy = 7;

		refresh = 5;        


[x,f,nf] = devec3('tracklsq4',VTR,D,XVmin,XVmax,y,NP,itermax,F,CR,strategy,refresh)
P = pid(1)
I = pid(2)
D = pid(3)
    out = sim('sscMassSpringDamper',[0 20]);
    yout=out.simout;
    drawnow;
    F=sum(abs(yout(:,1)-yout(:,2)))