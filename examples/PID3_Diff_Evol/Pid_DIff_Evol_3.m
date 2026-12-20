
		VTR = 1.e-6; 


		D = 3; 


		XVmin = [0,0,0]; 
		XVmax = [2,.5,1];

		y=[0,0,0]; 


		NP = 50; 


		itermax = 15; 

		F = 0.8; 

		CR = 0.8; 

		strategy = 7

		refresh = 5; 
        
optsim3b                   
%pid0 = [0.63 0.0504 1.9688];
%Kp=0.63; Ki=0.0504; Kd=1.9688;

[x,f,nf] = devec3('tracklsq3',VTR,D,XVmin,XVmax,y,NP,itermax,F,CR,strategy,refresh)


Kp = x(1)
Ki = x(2)
Kd = x(3)

 set_param('optsim3b/Controller','P',num2str(Kp));
 set_param('optsim3b/Controller','I',num2str(Ki));
 set_param('optsim3b/Controller','D',num2str(Kd));
[tout,xout,yout] = sim('optsim3b',[0 20]);
% Gc = tf([Kd, Kp, Ki],[1,0]);      
% %Gp = tf(27,[0.063, 1, 0]);   
% Gp = tf(1,[1,5,6]); 
% Gba = Gc*Gp;   
% Gbc = feedback(Gba,1);
% figure(1)
% step(Gbc,20); 
