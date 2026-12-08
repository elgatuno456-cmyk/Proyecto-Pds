# Procesamiento de Audio en Tiempo Real sobre ESP32-S3
**543 728 / 549350 – Procesamiento Digital de Señales**  
Departamento de Ingeniería Eléctrica · Universidad de Concepción

- **Grupo N.º:** XX
- **Integrantes:** Álvaro Medel, Felipe San Martin, Rodrigo Orrego

## Descripción
Sistema embebido de adquisición, análisis espectral (FFT/STFT) y filtrado digital (FIR/IIR) de audio en tiempo real a **Fs = 16 000 Hz** sobre **ESP32-S3**, con micrófono digital I2S **INMP441**, amplificador clase D **MAX98357A** (parlante 4 Ω / 3 W) y control analógico I2C **ADS1115**.

## Conexiones de hardware (3,3 V común)

| Señal / Función | Pin ESP32-S3 | Periférico | Detalle |
|---|---|---|---|
| Reloj de bits I2S (`BCLK`) | `GPIO4` | INMP441 (`SCK`) + MAX98357A (`BCLK`) | Compartido |
| Selección canal (`WS/LRC`) | `GPIO5` | INMP441 (`WS`) + MAX98357A (`LRC`) | Compartido |
| Entrada datos mic (`DIN`) | `GPIO10` | INMP441 (`SD`) | `L/R` a `GND` (slot izq.) |
| Salida datos audio (`DOUT`) | `GPIO7` | MAX98357A (`DIN`) | `SD` a `3,3 V`; parlante entre `SPK+` y `SPK-` |
| Control I2C (`SDA` / `SCL`) | `GPIO8` / `GPIO9` | ADS1115 (`0x48`, `ADDR=GND`) | Potenciómetro 10 kΩ en `AIN0` |

## Estructura del repositorio
- `esp32_etapa1/`: Firmware de loopback I2S, eco lineal feedforward (`y[n] = g(x[n] + αx[n-D])`) y control de retardo en vivo con ADS1115 (`EchoDSP.h`).
- `esp32_etapa2/`: Firmware del analizador espectral y STFT en tiempo real con `esp-dsp`, comparación de ventanas y detector cromático de notas (`SpectrumDSP.h`).
- `esp32_etapa3/`: Firmware integrado con filtros digitales FIR (Kaiser, orden 64) e IIR (Butterworth bilineal SOS, orden 11) conmutables en vivo y medición de atenuación (`Procesamiento.h`, `Coeficientes.h`).
- `scripts_matlab_etapa2/`: Scripts en MATLAB para validación FFT, comparación de ventanas, espectrogramas STFT y captura acústica en vivo.
- `scripts_matlab_etapa3/`: Scripts en MATLAB y gráficas de diseño y respuesta en frecuencia de los filtros FIR e IIR.

## Requisitos y ejecución
1. **Arduino IDE 2.x** con paquete `esp32 by Espressif Systems v3.3.5` (placa `ESP32S3 Dev Module`, Monitor Serie a `115200` baudios). Para la Etapa 2 instalar/incluir `esp-dsp`.
2. **MATLAB R2026a** (base, sin toolboxes adicionales) para ejecutar los scripts de diseño y validación.
3. Abrir directamente el archivo `.ino` de la etapa deseada desde su carpeta homónima, verificar y cargar a la placa.
