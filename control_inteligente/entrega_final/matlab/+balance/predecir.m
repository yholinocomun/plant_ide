function y = predecir(red,X)
h=tanh(((X-red.media)./red.escala)*red.W+red.b);
y=red.centro+red.amplitud*(h*red.V+red.c);
end
