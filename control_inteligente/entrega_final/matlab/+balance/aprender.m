function A = aprender(S)
% Tres bloques temporales de una única corrida. No son réplicas.
n=numel(S.t); n1=floor(.6*n); n2=floor(.8*n);
X=[S.e S.de]; Y=S.u_controlador;
i=1:n1; v=n1+1:n2; q=n2+1:n;
A.red=balance.red(X(i,:),Y(i),X(v,:),Y(v));
A.lim=max(abs(X(i,:)),[],1);
A.minimo=min(X(i,:),[],1); A.maximo=max(X(i,:),[],1);
% Lab6: error y derivada -> acción del regulador antes de zona muerta.
op=genfisOptions('GridPartition'); op.NumMembershipFunctions=[3 3];
op.InputMembershipFunctionType='gaussmf'; op.OutputMembershipFunctionType='linear';
A.fis0=genfis(X(i,:)./A.lim,Y(i),op);
opt=anfisOptions('InitialFIS',A.fis0,'EpochNumber',15);
opt.ValidationData=[X(v,:)./A.lim Y(v)];
opt.DisplayANFISInformation=false; opt.DisplayErrorValues=false;
opt.DisplayStepSize=false; opt.DisplayFinalResults=false;
[~,A.errorTrain,~,A.fis,A.errorVal]=anfis([X(i,:)./A.lim Y(i)],opt);
% Predictor NARX local. El mando aplicado en k antecede al ángulo en k+1.
% Se modela el incremento para comparar con la persistencia y(k).
k=(2:n-1)'; Z=[S.y(k) S.y(k-1) S.u(k) S.u(k-1)];
dY=S.y(k+1)-S.y(k);
itr=k+1<=n1; iv=k-1>n1 & k+1<=n2; it=k-1>n2;
A.narx=balance.red(Z(itr,:),dY(itr),Z(iv,:),dY(iv));
A.rmseNarx=rms(balance.predecir(A.narx,Z(it,:))-dY(it));
A.rmsePersist=rms(dY(it));
% Predicción libre diez pasos: sólo los dos primeros ángulos son medidos.
inicio=(n2+2:10:n-10)'; anterior=S.y(inicio-1); actual=S.y(inicio);
for j=0:9
    p=inicio+j;
    prox=actual+balance.predecir(A.narx,[actual anterior S.u(p) S.u(p-1)]);
    anterior=actual; actual=prox;
end
A.rmse10=rms(actual-S.y(inicio+10));
A.persist10=rms(S.y(inicio)-S.y(inicio+10));
% Validación del modelo físico con los PWM aplicados de la reserva.
% Cada ventana reinicia desde ángulo, giroscopio y encoders medidos.
yp=zeros(size(inicio));
for ventana=1:numel(inicio)
    k0=inicio(ventana);
    estado=[S.x(k0);S.dx(k0);deg2rad(S.y(k0));deg2rad(-S.de(k0))];
    for k=k0:k0+9
        dt=S.t(k+1)-S.t(k); f=@(z)balance.derivada(z,S.u(k),1);
        a=f(estado); b=f(estado+dt*a/2); c=f(estado+dt*b/2); d=f(estado+dt*c);
        estado=estado+dt*(a+2*b+2*c+d)/6;
    end
    yp(ventana)=rad2deg(estado(3));
end
A.fisico10=rms(yp-S.y(inicio+10));
A.bloques=[n1 n2-n1 n-n2]; A.indicePrueba=q;
end
