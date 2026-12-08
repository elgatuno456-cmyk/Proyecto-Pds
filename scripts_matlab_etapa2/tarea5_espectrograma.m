% Tarea 5: Espectrograma STFT de un barrido lineal Chirp (200 a 3500 Hz)
puerto = 'COM6';
s = serialport(puerto, 115200);
configureTerminator(s, "LF");
pause(2); flush(s);

writeline(s, "v off");
writeline(s, "n 1024");
writeline(s, "hop 256");                 % 75% de solapamiento (16 ms por cuadro)
writeline(s, "src chirp 200 3500 2.2");  % Barrido lineal de 200 a 3500 Hz
pause(0.2); flush(s);
writeline(s, "rec 2.2");                 % Graba 2.24 s en RAM y exporta CSV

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
clim([-90 -10]); ylim([0 4500]);
xlabel('Tiempo (s)'); ylabel('Frecuencia (Hz)');
title('Tarea 5: Espectrograma STFT de un Barrido Chirp (ESP32-S3)');
