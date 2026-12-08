% Tarea 1 y 2: Validacion de FFT en ESP32-S3 (esp-dsp) vs Referencia MATLAB
% Parametros: Fs = 16000 Hz, N = 1024 (df = 15.625 Hz), ventana Hann

puerto = 'COM6';
s = serialport(puerto, 115200);
configureTerminator(s, "LF");
pause(2); flush(s);

writeline(s, "v off");
writeline(s, "n 1024");
pause(0.2); flush(s);
writeline(s, "val");

freqs_esp = zeros(513, 1);
db_esp    = zeros(513, 1);
count     = 0;

while true
    linea = strtrim(readline(s));
    if startsWith(linea, "VAL_END") || startsWith(linea, "END"), break; end
    datos = sscanf(linea, '%f,%f,%f,%f');
    if numel(datos) >= 3
        count = count + 1;
        freqs_esp(count) = datos(2);
        db_esp(count)    = datos(end);
    end
end
clear s;

freqs_esp = freqs_esp(1:count);
db_esp    = db_esp(1:count);

% Referencia teorica en MATLAB (3 tonos: 440 Hz, 1000 Hz, 2500 Hz)
Fs = 16000;
N  = 1024;
n  = (0:N-1)';
x  = 0.10 * sin(2*pi*440*n/Fs) + ...
     0.50 * sin(2*pi*1000*n/Fs) + ...
     0.25 * sin(2*pi*2500*n/Fs);

w  = hann(N, 'periodic');
cg = mean(w); % Ganancia coherente de ventana Hann (0.5)
X  = fft(x .* w) / (N * cg);
mag = abs(X(1:N/2+1));
mag(2:end-1) = 2 * mag(2:end-1);
db_ref = 20 * log10(max(mag, 1e-6));
freqs_ref = (0:N/2)' * (Fs / N);

figure('Color', 'w');
plot(freqs_ref, db_ref, 'b-',  'LineWidth', 1.6); hold on;
plot(freqs_esp, db_esp, 'r--', 'LineWidth', 1.3);
grid on; xlim([0 4000]); ylim([-105 0]);
legend('Referencia MATLAB (float64)', 'ESP32-S3 esp-dsp (float32)', 'Location', 'northeast');
xlabel('Frecuencia (Hz)'); ylabel('Magnitud (dB)');
title('Tareas 1 y 2: Validacion FFT ESP32-S3 vs MATLAB (Fs = 16 kHz, N = 1024)');
