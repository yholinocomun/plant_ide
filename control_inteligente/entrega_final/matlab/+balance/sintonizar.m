function [K,costo] = sintonizar()
% Lab 4: enjambre sobre las ganancias de un PD. El modelo lineal se
% discretiza con retención de orden cero para evaluar rápido cada candidato.
d=balance.derivada([0;0;1e-6;0],0,1)/1e-6;
b=balance.derivada(zeros(4,1),1,1);
M=expm(.01*[0 1 0; d(4) 0 b(4);0 0 0]);
opt=optimoptions('particleswarm','SwarmSize',16,'MaxIterations',18, ...
    'Display','off','UseVectorized',true);
[K,costo]=particleswarm(@objetivo,2,[15 .4],[85 6],opt);
    function J=objetivo(Ks)
        % Dos inclinaciones y dos eficacias de motor, en paralelo.
        J=zeros(size(Ks,1),1);
        for caso=1:2
            ang=[2 -4]; eficacia=[1 .85];
            teta=repmat(ang(caso),size(J)); omega=zeros(size(J));
            for k=1:250
                u=balance.actuador(-Ks(:,1).*teta-Ks(:,2).*omega);
                J=J+.01*(abs(teta)+.002*abs(u));
                siguiente=M(1,1)*teta+M(1,2)*omega+rad2deg(M(1,3))*eficacia(caso)*u;
                omega=M(2,1)*teta+M(2,2)*omega+rad2deg(M(2,3))*eficacia(caso)*u;
                teta=siguiente;
            end
        end
    end
end
