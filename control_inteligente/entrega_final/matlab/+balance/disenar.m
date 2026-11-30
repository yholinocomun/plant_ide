function C = disenar(A)
% Superficies en las unidades del firmware: e en grados, de en grados/s.
% Reglas de L3. La polaridad pasa a ser la del PWM físico del registro.
C.nombres=["Mamdani","PD-PSO","Neuronal","ANFIS","Sugeno"];
C.carpetas=["mamdani","pso","neuronal","anfis","sugeno"];
C.e=linspace(-6,6,81); C.de=linspace(-80,80,81);
[E,V]=ndgrid(C.e,C.de); X=[E(:) V(:)];
centros=-2:2; niveles=linspace(-180,180,5); z=-225:3:225;
mE=max(0,1-abs(max(-2,min(2,X(:,1)/2))-centros));
mV=max(0,1-abs(max(-2,min(2,X(:,2)/35))-centros));
agregado=zeros(size(X,1),numel(z)); num=zeros(size(E(:))); den=num;
for i=1:5
    for j=1:5
        idx=max(1,min(5,i+j-3)); % saturar la suma de etiquetas en [-2,2]
        salida=max(0,1-abs(z-niveles(idx))/90);
        agregado=max(agregado,min(min(mE(:,i),mV(:,j)),salida));
        w=mE(:,i).*mV(:,j); num=num+w*niveles(idx); den=den+w;
    end
end
mamdani=(agregado*z')./sum(agregado,2);
[C.K,C.costo]=balance.sintonizar();
% Los modelos supervisados saturan su entrada en el dominio de diseño.
Xlocal=max(A.minimo,min(A.maximo,X));
neural=balance.predecir(A.red,Xlocal)-balance.predecir(A.red,[0 0]);
anfis=evalfis(A.fis,Xlocal./A.lim)-evalfis(A.fis,[0 0]);
leyes=[mamdani X*C.K' neural anfis num./den];
% Tabla Q4 común a la simulación y al firmware (resolución 1/16 PWM).
for j=1:5
    C.tablas(:,:,j)=int16(round(16*reshape(max(-255,min(255,leyes(:,j))),size(E))));
end
end
