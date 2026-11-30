function red = red(X,Y,Xv,Yv)
% Perceptrón multicapa del ejemplo de retropropagación de semana 12.
% Cada fila es un instante. Escalas ajustadas sólo con entrenamiento.
red.media=mean(X); red.escala=max(std(X),1e-6);
red.centro=mean(Y); red.amplitud=max(std(Y),1e-6);
X=(X-red.media)./red.escala; Y=(Y-red.centro)/red.amplitud;
Xv=(Xv-red.media)./red.escala; Yv=(Yv-red.centro)/red.amplitud;
H=8; red.W=randn(size(X,2),H)*0.25; red.b=zeros(1,H);
red.V=randn(H,1)/sqrt(H); red.c=0;
mejor=red; menor=inf;
% Descenso por minilotes con momento. Selección por error de validación.
vW=0; vb=0; vV=0; vc=0;
for epoca=1:100
    orden=randperm(size(X,1));
    for i=1:128:numel(orden)
        filas=orden(i:min(i+127,end)); B=X(filas,:);
        h=tanh(B*red.W+red.b);
        delta=(h*red.V+red.c-Y(filas))/numel(filas);
        oculta=(delta*red.V').*(1-h.^2);
        vW=0.85*vW-0.008*(B'*oculta); vb=0.85*vb-0.008*sum(oculta);
        vV=0.85*vV-0.008*(h'*delta); vc=0.85*vc-0.008*sum(delta);
        red.W=red.W+vW; red.b=red.b+vb; red.V=red.V+vV; red.c=red.c+vc;
    end
    err=rms(tanh(Xv*red.W+red.b)*red.V+red.c-Yv);
    if err<menor, mejor=red; menor=err; end
end
red=mejor;
end
