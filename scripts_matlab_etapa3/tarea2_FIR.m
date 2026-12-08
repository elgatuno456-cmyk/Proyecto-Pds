
Fs = 16000;                 
fp = 2000; fr = 3200;       
fc = (fp + fr)/2;           
N = 64;                     
beta = 5.65;               


n = -N/2:N/2;               
h = zeros(size(n));
h(n == 0) = 2*fc/Fs;        
h(n ~= 0) = sin(2*pi*fc/Fs*n(n ~= 0))./(pi*n(n ~= 0));
ventana = besseli(0, beta*sqrt(1-(2*n/N).^2))/besseli(0,beta);
b = h .* ventana;
b = double(single(b/sum(b))); 



L = 65536;
H = fft(b,L); H = H(1:L/2+1);
f = (0:L/2)*Fs/L;
magDB = 20*log10(max(abs(H),1e-12));
paso = f <= fp; rechazo = f >= fr;
rizado = max(magDB(paso)) - min(magDB(paso));
atenuacion = -max(magDB(rechazo));     
fase = unwrap(angle(H(paso)));
omega = 2*pi*f(paso)/Fs;
retardo = -gradient(fase,omega);       
assert(rizado <= 1 && min(magDB(paso)) >= -1 && atenuacion >= 40, ...
    'Revisa el diseño: no cumple las especificaciones de magnitud.');
assert(max(abs(b-fliplr(b))) < 1e-7 && max(abs(retardo-N/2)) < 1e-5, ...
    'Revisa la simetría de los coeficientes y el retardo en banda de paso.');

fprintf('Orden %d | %d coeficientes | Corte nominal %.0f Hz\n',N,numel(b),fc);
fprintf('Rizado %.4f dB | Atenuación mínima en rechazo %.2f dB\n',rizado,atenuacion);
fprintf('Retardo de grupo %.2f muestras = %.2f ms\n',mean(retardo),1000*mean(retardo)/Fs);


carpeta = fileparts(mfilename('fullpath'));
coeficientes = table((0:N)',b(:),'VariableNames',{'k','b_k'});
writetable(coeficientes,fullfile(carpeta,'tarea2_coeficientes_FIR.csv'));
fig = figure('Name','Tarea 2 - FIR','Color','w','Position',[80 80 980 640]);
tiledlayout(2,2,'TileSpacing','compact');
nexttile; stem(0:N,b,'.'); grid on; title('Los 65 coeficientes del FIR');
xlabel('Índice k'); ylabel('b[k]');
nexttile; plot(f,magDB,'LineWidth',1.3); grid on; ylim([-100 5]);
xline(fp,'--'); xline(fr,'--'); yline(-40,'--','Objetivo: -40 dB');
title('Magnitud'); xlabel('Frecuencia (Hz)'); ylabel('Ganancia (dB)');
nexttile; plot(f(paso),fase,'LineWidth',1.5); grid on;
title('Fase en la banda de paso'); xlabel('Frecuencia (Hz)'); ylabel('Fase (rad)');
nexttile; plot(f(paso),retardo,'LineWidth',1.5); grid on; ylim([0 N/2+8]);
title('Retardo de grupo en la banda de paso'); xlabel('Frecuencia (Hz)'); ylabel('Muestras');
exportgraphics(fig,fullfile(carpeta,'tarea2_respuesta_FIR.png'),'Resolution',160);
