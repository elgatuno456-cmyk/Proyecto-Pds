% Tarea 6: Espectrograma STFT de senal real no estacionaria (Microfono INMP441)
puerto = 'COM6';
s = serialport(puerto, 115200);
configureTerminator(s, "LF");
pause(2); flush(s);

writeline(s, "v off");
writeline(s, "n 1024");
writeline(s, "hop 256");
writeline(s, "src mic");
pause(0.2); flush(s);

disp('>>> ¡HAZ EL SONIDO AHORA! (2.2 segundos) <<<');
writeline(s, "rec 2.2");

tiempos = zeros(140, 1);
espectro_db = [];
count = 0;
df = 16000 / 1024;

while true
    linea = strtrim(readline(s));
    if startsWith(linea, "SPEC_END"), break; end
    if startsWith(linea, "F,")
        partes = strsplit(linea, ',');
        vals = str2double(partes(6:end)) / 10;
        if all(isfinite(vals))
            count = count + 1;
            tiempos(count) = str2double(partes{3}) / 1000;
            if isempty(espectro_db)
                espectro_db = zeros(140, numel(vals));
            end
            espectro_db(count, :) = vals;
        end
    end
end
clear s;

tiempos = tiempos(1:count);
espectro_db = espectro_db(1:count, :);
freqs = (0:(size(espectro_db, 2) - 1)) * df;

figure('Color', 'w');
imagesc(tiempos, freqs, espectro_db');
axis xy; colormap jet;
c = colorbar; c.Label.String = 'Magnitud (dB)';
clim([-85 -20]); ylim([0 4000]);
xlabel('Tiempo (s)'); ylabel('Frecuencia (Hz)');
title('Tarea 6: Espectrograma de Señal Real No Estacionaria (Micrófono)');
