function F = tracklsq4_(pid,y)

P = pid(1);
I = pid(2);
D = pid(3);
set_param('sscMassSpringDamper2/Controller','P',num2str(P));
set_param('sscMassSpringDamper2/Controller','I',num2str(I));
set_param('sscMassSpringDamper2/Controller','D',num2str(D));
out = sim('sscMassSpringDamper2',[0 20]);
yout=out.simout;
drawnow;
F=sum(abs(yout(:,1)-yout(:,2)));
end