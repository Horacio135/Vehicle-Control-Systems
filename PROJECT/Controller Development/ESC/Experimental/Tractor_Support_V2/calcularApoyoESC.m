function [apoyo,momento]=calcularApoyoESC(correccion,residual,fuerzas,capacidad,p,anterior,dt,ganancia)
% Fuerza equivalente de freno que RESTA tracción; no es frenada neta.
% Ruedas DI, DD, TI, TD. x hacia delante, y hacia la izquierda.
% Momento añadido por restar B en una trasera sin dirección: dMz=y*B.
% momento estima fuerza transmitida con saturación, no garantiza la real.
c=p.esc.apoyo;fuerzas=fuerzas(:).';capacidad=capacidad(:).';
anterior=anterior(:).';objetivo=zeros(1,4);
limites=zeros(1,4);
limites(3:4)=min(c.fuerzaMaxima,min(c.fraccionMaxima,1-c.margenTraccion)*max(fuerzas(3:4),0));
if c.habilitado && all(fuerzas(3:4)>0) && abs(residual)>c.momentoMinimo ...
        && abs(correccion)>1e-4 && ganancia>0
    candidatas=3:4;
    % Si la petición ya supera la capacidad, una pequeña resta podría no
    % cambiar la fuerza transmitida. No atribuirle un momento inexistente.
    validas=candidatas(p.yw(candidatas)*residual>0 & ...
        fuerzas(candidatas)<=capacidad(candidatas)+1e-9);
    if ~isempty(validas)
        [~,j]=max(abs(p.yw(validas)));rueda=validas(j);
        proporcion=min(abs(correccion)/p.esc.direccionMaxima,1);
        objetivo(rueda)=min(ganancia*proporcion*limites(rueda),abs(residual/p.yw(rueda)));
    end
end
% No aplicar apoyo en la nueva rueda hasta descargar el lado contrario.
% El predictor también representa esta descarga: no se promete cambio instantáneo.
if any(anterior(objetivo==0)>.1),objetivo(:)=0;end
tau=c.tauAplicacion*ones(1,4);tau(objetivo<anterior)=c.tauDescarga;
incremento=(1-exp(-dt./tau)).*(objetivo-anterior);
incremento=max(-c.rapidezMaxima*dt,min(c.rapidezMaxima*dt,incremento));
apoyo=max(0,min(limites,anterior+incremento));apoyo(apoyo<.1)=0;
if ~c.habilitado,apoyo(:)=0;end
% Límites instantáneos evitan convertir una caída de demanda en frenada.
base=min(max(fuerzas,0),capacidad);
efectiva=min(max(fuerzas-apoyo,0),capacidad);
momento=sum(p.yw.*(base-efectiva));
end
