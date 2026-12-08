% Etapa 3. Ejecutar este archivo en MATLAB. Solo usa funciones de MATLAB base.
% Regenera figuras, datos de diseño, tonos externos y la cabecera de Arduino.
clearvars
base = fileparts(mfilename('fullpath'));
salida = fullfile(base,'resultados_diseno');
if ~isfolder(salida), mkdir(salida); end
Fs = 16000; fp = 2000; fr = 3200; Rp = 1; As = 40;
f = linspace(0,Fs/2,32769).';
paso = f <= fp; rechazo = f >= fr;

% FIR de tipo I. La sinc fija el corte nominal y Kaiser suaviza el truncado.
N = 64; beta = 5.65; fcFIR = (fp+fr)/2;
n = -N/2:N/2;
ventana = besseli(0,beta*sqrt(1-(2*n/N).^2))/besseli(0,beta);
h = zeros(size(n)); h(n==0) = 2*fcFIR/Fs;
h(n~=0) = sin(2*pi*fcFIR/Fs*n(n~=0))./(pi*n(n~=0));
b = h.*ventana; b = double(single(b/sum(b)));
q = exp(-2i*pi*f/Fs);  % q=z^-1 sobre el círculo unitario
HF = polyval(fliplr(b),q);

% IIR: bordes en rad/s analógicos, prototipo Butterworth, luego s -> z.
Op = 2*Fs*tan(pi*fp/Fs); Or = 2*Fs*tan(pi*fr/Fs);
ep2 = 10^(0.8/10)-1; es2 = 10^(43/10)-1; % Margen frente a 1 y 40 dB.
M = ceil(log(es2/ep2)/(2*log(Or/Op))); Oc = Op/ep2^(1/(2*M));
k = (1:M).'; pa = Oc*exp(1i*pi*(2*k+M-1)/(2*M));
pd = (2*Fs+pa)./(2*Fs-pa); % Transformación bilineal de cada polo.
pares = flipud(pd(imag(pa)>1e-9*Oc)); % Menor radio primero.
sos = zeros(ceil(M/2),6); fila = 1;
if mod(M,2)
    pr = real(pd((M+1)/2)); den = [1 -pr 0];
    sos(1,:) = [(1-pr)/2*[1 1 0] den]; fila = 2;
end
for s = 1:numel(pares)
    p = pares(s); den = [1 -2*real(p) abs(p)^2];
    sos(fila,:) = [sum(den)/4*[1 2 1] den]; fila = fila+1;
end
sos = double(single(sos));
HI = ones(size(f)); polos = []; ceros = [];
for s = 1:size(sos,1)
    num = sos(s,1:3); den = sos(s,4:6);
    HI = HI.*polyval(fliplr(num),q)./polyval(fliplr(den),q);
    if num(3)==0 && den(3)==0, num=num(1:2); den=den(1:2); end
    polos = [polos; roots(den)]; ceros = [ceros; roots(num)]; %#ok<AGROW>
end
fcIIR = Fs/pi*atan(Oc/(2*Fs));
dB = @(x) 20*log10(max(abs(x),1e-12));
mag = [dB(HF) dB(HI)];
rizado = max(mag(paso,:))-min(mag(paso,:));
Amin = -max(mag(rechazo,:));
assert(all(rizado <= Rp & min(mag(paso,:)) >= -Rp-1e-6 & Amin >= As))
assert(max(abs(polos)) < 1 && max(abs(b-fliplr(b))) < 1e-7)

% Retardo de grupo = -d(fase)/d(omega); evaluar únicamente en banda de paso.
omega = 2*pi*f(paso)/Fs;
fase = unwrap(angle([HF(paso) HI(paso)]),[],1);
retardo = [-gradient(fase(:,1),omega) -gradient(fase(:,2),omega)];
assert(max(abs(retardo(:,1)-N/2)) < 1e-5)
tabla = table(["FIR";"IIR"],[N;M],[fcFIR;fcIIR],rizado.',Amin.', ...
    min(retardo).',max(retardo).','VariableNames', ...
    {'Filtro','Orden','CorteNominal_Hz','Rizado_dB','RechazoMin_dB','RetardoMin_muestras','RetardoMax_muestras'});
disp(tabla); fprintf('Radio máximo de polos IIR = %.8f\n',max(abs(polos)));
writetable(tabla,fullfile(salida,'comparacion_diseno.csv'));
writematrix(b(:),fullfile(salida,'coef_FIR.csv'));
writematrix(sos,fullfile(salida,'coef_IIR_b0_b1_b2_a0_a1_a2.csv'));

fig = figure('Color','w','Visible','off','Position',[30 30 950 830]);
tiledlayout(3,1); nexttile
plot(f,mag,'LineWidth',1.3); ylim([-95 5]); grid on; xline(fp); xline(fr);
yline(-As,'--'); ylabel('Magnitud (dB)'); xlabel('Frecuencia (Hz)'); legend('FIR','IIR');
title('Diseño con los coeficientes de precisión simple del ESP32');
nexttile; plot(f(paso),fase,'LineWidth',1.3); grid on; ylabel('Fase (rad)');
xlabel('Frecuencia (Hz)'); legend('FIR','IIR');
nexttile; plot(f(paso),retardo,'LineWidth',1.3); grid on;
ylabel('Retardo de grupo (muestras)'); xlabel('Frecuencia (Hz)'); legend('FIR','IIR');
exportgraphics(fig,fullfile(salida,'respuesta_y_fase.png'),'Resolution',160); close(fig);
fig = figure('Color','w','Visible','off'); t=linspace(0,2*pi,500);
plot(cos(t),sin(t),'k--',real(ceros),imag(ceros),'bo',real(polos),imag(polos),'rx','LineWidth',1.5);
axis equal; grid on; xlabel('Parte real'); ylabel('Parte imaginaria');
legend('Círculo unitario','Ceros','Polos'); title(sprintf('Butterworth digital | radio máximo %.5f',max(abs(polos))));
exportgraphics(fig,fullfile(salida,'polos_y_ceros.png'),'Resolution',160); close(fig);

archivo = fullfile(base,'esp32_etapa3','Coeficientes.h');
fid = fopen(archivo,'wt'); assert(fid>=0,'No se pudo crear Coeficientes.h');
fprintf(fid,'#pragma once\nconstexpr unsigned FS = %d;\n',Fs);
fprintf(fid,'constexpr float FIR[] = {\n'); fprintf(fid,'  %.9ef,\n',b); fprintf(fid,'};\n');
fprintf(fid,'// b0,b1,b2,a1,a2 (a0=1)\nconstexpr float SOS[][5] = {\n');
fprintf(fid,'  {%.9ef, %.9ef, %.9ef, %.9ef, %.9ef},\n',sos(:,[1 2 3 5 6]).');
fprintf(fid,'};\n'); fclose(fid);

% Fuente para el altavoz del PC o celular. Reproducir un WAV por ensayo.
fa = 48000; tiempo = (0:fa*6-1)'/fa;
frecuencias = [1000 3250 4000 5000];
for frecuencia = frecuencias
    audiowrite(fullfile(salida,sprintf('tono_%dHz.wav',frecuencia)), ...
        0.18*sin(2*pi*frecuencia*tiempo),fa);
end
pred = table(frecuencias.',-interp1(f,mag(:,1),frecuencias.'), ...
    -interp1(f,mag(:,2),frecuencias.'),'VariableNames',{'Hz','A_FIR_dB','A_IIR_dB'});
disp(pred); writetable(pred,fullfile(salida,'prediccion_tonos.csv'));
