function verificarBloqueoDeslizamiento(p)
base=fileparts(mfilename('fullpath'));addpath(fullfile(base,'..','..','Current State'),'-begin');
if nargin<1,d=load(fullfile(base,'..','..','Results','Dynamics','Locked_Contact_2026_12_07','Locked_Contact_Update__Results.mat'),'p');p=d.p;end
dt=p.dt;
z=[0;0;0;20;-3;.3;0;0;ones(8,1);zeros(4,1);20/p.pacejka.radio*ones(4,1)];
[zn,a]=modeloDinamico(z,[-5000;.08],p,dt);
[zm,b]=modeloDinamico(z,[-5000;-.08],p,dt);
assert(all(a.bloqueo_w));
vx=z(4)-z(6)*p.yw;vy=z(5)+z(6)*p.xw;
potencia=a.Fxw_chasis.*vx+a.Fyw_chasis.*vy;
assert(all(potencia<=1e-10),'El bloqueo añade energía');
assert(all(hypot(a.Fxw_chasis,a.Fyw_chasis)<=a.Fmax_w+1e-9));
assert(max(abs(a.Fxw_chasis-b.Fxw_chasis))<1e-10&&max(abs(a.Fyw_chasis-b.Fyw_chasis))<1e-10,'El volante dirige una rueda bloqueada');
assert(max(abs(zn(4:8)-zm(4:8)))<1e-10);
assert(all(a.Fyw_chasis>0),'No se opone a vy negativa');
% Comprobar la rama mixta de ESC con un solo subpaso.
[~,m]=modeloDinamico(z,[0;-1500;200;0;.04],p,p.pacejka.pasoMaximo);
d=m.delta_w;fx=m.Fxw.*cos(d)-m.Fyw.*sin(d);fy=m.Fxw.*sin(d)+m.Fyw.*cos(d);
assert(m.bloqueo_w(2)&&fx(2)*vx(2)+fy(2)*vy(2)<=1e-10);
fprintf('Verificado: rozamiento disipativo, límite, independencia del volante y rama mixta.\n');
end
