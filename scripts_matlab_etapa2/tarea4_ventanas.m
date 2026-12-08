% Tarea 4: Comparacion de Ventanas (Rectangular, Hann y Hamming) y Fuga Espectral
puerto = 'COM6';
s = serialport(puerto, 115200);
configureTerminator(s, "LF");
pause(2); flush(s);

writeline(s, "v off");
writeline(s, "n 1024");
writeline(s, "src sin 1007.8125"); % Tono fuera de centro de bin (bin 64.5)
pause(0.3); flush(s);
writeline(s, "cmpwin");

freqs   = zeros(513, 1);
db_rect = zeros(513, 1);
db_hann = zeros(513, 1);
db_hamm = zeros(513, 1);
count = 0;

while true
    linea = strtrim(readline(s));
    if startsWith(linea, "CMPWIN_END"), break; end
    datos = sscanf(linea, '%f,%f,%f,%f,%f,%f,%f,%f');
    if numel(datos) == 8
        count = count + 1;
        freqs(count)   = datos(2);
        db_rect(count) = datos(4);
        db_hann(count) = datos(6);
        db_hamm(count) = datos(8);
    end
end
clear s;

freqs   = freqs(1:count);
db_rect = db_rect(1:count);
db_hann = db_hann(1:count);
db_hamm = db_hamm(1:count);

figure('Color', 'w');
plot(freqs, db_rect, 'r-',  'LineWidth', 1.1); hold on;
plot(freqs, db_hann, 'g-',  'LineWidth', 1.5);
plot(freqs, db_hamm, 'b--', 'LineWidth', 1.3);
grid on; xlim([0 3500]); ylim([-105 0]);
legend('Rectangular', 'Hann', 'Hamming', 'Location', 'northeast');
xlabel('Frecuencia (Hz)'); ylabel('Magnitud (dB)');
title('Tarea 4: Comparación de Ventanas y Fuga Espectral (ESP32-S3)');
