
Fs = 16000; fp = 2000; fr = 3200;
f = unique([linspace(0,Fs/2,32769), fp, fr]).';
q = exp(-2i*pi*f/Fs);

Op = 2*Fs*tan(pi*fp/Fs); Or = 2*Fs*tan(pi*fr/Fs);
ep2 = 10^(0.8/10)-1; es2 = 10^(43/10)-1; 
M = ceil(log(es2/ep2)/(2*log(Or/Op))); Oc = Op/ep2^(1/(2*M));
k = (1:M).'; pa = Oc*exp(1i*pi*(2*k+M-1)/(2*M));
pd = (2*Fs+pa)./(2*Fs-pa);
pares = flipud(pd(imag(pa)>1e-9*Oc));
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
    polos = [polos; roots(den)]; ceros = [ceros; roots(num)]; 
end
fcIIR = Fs/pi*atan(Oc/(2*Fs));

magDB = 20*log10(max(abs(HI),1e-12));
paso = f <= fp; rechazo = f >= fr;
atenuacion = -max(magDB(rechazo));
radio = max(abs(polos));
assert(radio < 1, 'Hay polos fuera del interior del círculo unitario.');
assert(min(magDB(paso)) >= -1 && max(magDB(paso))-min(magDB(paso)) <= 1 ...
    && atenuacion >= 40, 'Revisar el cumplimiento de las bandas.');
coeficientes = array2table(sos,'VariableNames',{'b0','b1','b2','a0','a1','a2'});
disp(coeficientes);
fprintf('Orden %d | Corte %.1f Hz | Atenuación mínima de diseño %.2f dB | Radio máximo %.5f\n', ...
    M, fcIIR, atenuacion, radio);
carpeta = fileparts(mfilename('fullpath'));
writetable(coeficientes,fullfile(carpeta,'tarea3_coeficientes_IIR.csv'));


fig = figure('Name','Tarea 3 - IIR Butterworth','Color','w','Position',[80 100 1050 450]);
tiledlayout(1,2,'TileSpacing','compact');
nexttile; plot(f,magDB,'LineWidth',1.6); grid on; ylim([-100 5]);
xlabel('Frecuencia (Hz)'); ylabel('Ganancia (dB)'); title('Magnitud del Butterworth digital');
xline(fp,'--','2 kHz'); xline(fr,'--','3,2 kHz'); yline(-40,'--','Objetivo: -40 dB');
nexttile; ang = linspace(0,2*pi,500);
plot(cos(ang),sin(ang),'k--', real(ceros),imag(ceros),'bo', ...
    real(polos),imag(polos),'rx','LineWidth',1.5);
axis equal; xlim([-1.2 1.2]); ylim([-1.2 1.2]); grid on;
xlabel('Parte real'); ylabel('Parte imaginaria');
title(sprintf('Polos y ceros | radio máximo %.5f',radio));
legend('Círculo unitario','Ceros','Polos','Location','southoutside','Orientation','horizontal');
exportgraphics(fig,fullfile(carpeta,'tarea3_respuesta_IIR.png'),'Resolution',160);
