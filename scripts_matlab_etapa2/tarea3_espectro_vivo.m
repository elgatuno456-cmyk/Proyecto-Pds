% Tarea 3: Captura estatica del espectro desde microfono INMP441 (v csv)
% Verifica que el error de frecuencia del pico sea <= df (15.625 Hz)

f_esperada = 440.0; % Ajustar segun el tono reproducido (ej. 440 o 1000 Hz)
puerto = 'COM6';
s = serialport(puerto, 115200);
configureTerminator(s, "LF");
pause(2); flush(s);

writeline(s, "v off");
writeline(s, "n 1024");
writeline(s, "src mic");
pause(0.3); flush(s);
writeline(s, "v csv");

freqs = zeros(513, 1);
mags_db = zeros(513, 1);
count = 0;

while count < 513
    linea = strtrim(readline(s));
    datos = sscanf(linea, '%f,%f,%f,%f');
    if numel(datos) >= 3
        if datos(1) == 0 && count > 0
            break;
        end
        count = count + 1;
        freqs(count)   = datos(2);
        mags_db(count) = datos(end);
    end
end
writeline(s, "v off");
clear s;

freqs   = freqs(1:count);
mags_db = mags_db(1:count);

[pico_db, idx] = max(mags_db(2:end));
f_bin = freqs(idx + 1);
error_hz = abs(f_bin - f_esperada);
fprintf('Frecuencia esperada: %.2f Hz | Bin detectado: %.3f Hz | Error: %.3f Hz (df = 15.625 Hz)\n', ...
    f_esperada, f_bin, error_hz);

figure('Color', 'w');
plot(freqs, mags_db, 'b-', 'LineWidth', 1.4);
grid on; xlim([0 4000]); ylim([-90 0]);
xlabel('Frecuencia (Hz)'); ylabel('Magnitud (dB)');
title(sprintf('Tarea 3: Espectro en Tiempo Real (Microfono INMP441) - Pico: %.1f Hz', f_bin));
