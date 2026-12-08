// Arduino-ESP32 3.x, placa ESP32-S3. Monitor serie a 115200.
#include <Arduino.h>
#include "driver/i2s_std.h"
#include "Procesamiento.h"
#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error Seleccionar ESP32-S3
#endif

// Comandos de un carácter: b/f/i y 1/2/3/4. La ganancia de escucha es común.
constexpr float GANANCIA_SALIDA = 0.02f;
constexpr int TONOS[] = {1000, 3250, 4000, 5000};
static_assert(FS == 16000, "La FFT, los tonos y el presupuesto usan 16 kHz");
struct Seleccion { char modo; int hz; };
struct Informe {
  Seleccion sel;
  float entradaDB, atenuacion, filtroUs, totalUs;
  unsigned picoHz, maxFiltroUs, maxTotalUs, errores, saturadas;
};
QueueHandle_t ordenes, informes;
i2s_chan_handle_t rx, tx;
Filtros filtros;
Analizador fft;
int32_t recibido[BLOQUE*2], enviado[BLOQUE*2];
float x[BLOQUE], y[BLOQUE], espectro[BLOQUE/2];

void audio(void *) {
  Seleccion sel = {'b',1000};
  unsigned bloques=0, sumaUs=0, totalUs=0, maxUs=0, maxTotal=0, errores=0, clips=0;
  double px=0, py=0;
  for (;;) {
    Seleccion nueva;
    if (xQueueReceive(ordenes,&nueva,0) == pdTRUE) {
      if (nueva.modo != sel.modo) filtros = Filtros{};
      sel = nueva; bloques = 0;
    }
    if (!bloques) {
      px=0; py=0; sumaUs=0; totalUs=0; maxUs=0; maxTotal=0; clips=0;
      memset(espectro,0,sizeof(espectro));
    }
    size_t bytes = 0;
    if (i2s_channel_read(rx,recibido,sizeof(recibido),&bytes,100) != ESP_OK ||
        bytes != sizeof(recibido)) { ++errores; bloques=0; vTaskDelay(1); continue; }
    unsigned inicio = micros();
    for (unsigned n=0; n<BLOQUE; ++n) x[n] = (recibido[2*n] >> 8)*(1.f/8388608.f);
    fft.transformar(x);
    const int bin = sel.hz*BLOQUE/FS;
    px += fft.potencia(bin);
    for (unsigned k=1; k<BLOQUE/2; ++k) espectro[k] += fft.potencia(k);
    unsigned antesFiltro = micros();
    if (sel.modo=='f') for (unsigned n=0; n<BLOQUE; ++n) y[n]=filtros.fir(x[n]);
    else if (sel.modo=='i') for (unsigned n=0; n<BLOQUE; ++n) y[n]=filtros.iir(x[n]);
    else memcpy(y,x,sizeof(y));
    unsigned duracion = micros()-antesFiltro;
    sumaUs += duracion; maxUs = max(maxUs,duracion);
    fft.transformar(y); py += fft.potencia(bin); // Misma ventana, antes de ganancia de escucha.
    for (unsigned n=0; n<BLOQUE; ++n) {
      float muestra=y[n]*GANANCIA_SALIDA;
      if (muestra < -1.f || muestra >= 1.f) ++clips;
      muestra=fminf(0.99999988f,fmaxf(-1.f,muestra));
      enviado[2*n]=enviado[2*n+1]=(int32_t)(muestra*2147483648.f);
    }
    duracion = micros()-inicio; totalUs += duracion; maxTotal=max(maxTotal,duracion);
    if (i2s_channel_write(tx,enviado,sizeof(enviado),&bytes,100) != ESP_OK ||
        bytes != sizeof(enviado)) { ++errores; bloques=0; continue; }
    if (++bloques == FS/BLOQUE) {
      unsigned pico=1;
      for (unsigned k=2; k<BLOQUE/2; ++k) if (espectro[k]>espectro[pico]) pico=k;
      // Hann: un seno de amplitud 1 en su bin tiene magnitud BLOQUE/4.
      Informe r = {};
      r.sel=sel; r.picoHz=pico*FS/BLOQUE;
      r.entradaDB=px>0 ? 10*log10(px/bloques/(BLOQUE*BLOQUE/16.0)) : -INFINITY;
      r.atenuacion=px>0 && py>0 ? 10*log10(px/py) : NAN;
      r.filtroUs=float(sumaUs)/bloques; r.totalUs=float(totalUs)/bloques;
      r.maxFiltroUs=maxUs; r.maxTotalUs=maxTotal; r.errores=errores; r.saturadas=clips;
      xQueueOverwrite(informes,&r); bloques=0;
    }
  }
}

void setup() {
  Serial.begin(115200);
  fft.preparar();
  ordenes=xQueueCreate(1,sizeof(Seleccion)); informes=xQueueCreate(1,sizeof(Informe));
  ESP_ERROR_CHECK(ordenes && informes ? ESP_OK : ESP_ERR_NO_MEM);
  i2s_chan_config_t ch=I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0,I2S_ROLE_MASTER);
  ch.dma_desc_num=6; ch.dma_frame_num=BLOQUE; ch.auto_clear=true;
  ESP_ERROR_CHECK(i2s_new_channel(&ch,&tx,&rx));
  i2s_std_config_t cfg={};
  cfg.clk_cfg=I2S_STD_CLK_DEFAULT_CONFIG(FS);
  cfg.slot_cfg=I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT,I2S_SLOT_MODE_STEREO);
  cfg.gpio_cfg.mclk=I2S_GPIO_UNUSED; cfg.gpio_cfg.bclk=GPIO_NUM_4;
  cfg.gpio_cfg.ws=GPIO_NUM_5; cfg.gpio_cfg.din=GPIO_NUM_10; cfg.gpio_cfg.dout=GPIO_NUM_7;
  ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx,&cfg)); ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx,&cfg));
  size_t cargados=0;
  ESP_ERROR_CHECK(i2s_channel_preload_data(tx,enviado,sizeof(enviado),&cargados));
  ESP_ERROR_CHECK(i2s_channel_enable(tx)); ESP_ERROR_CHECK(i2s_channel_enable(rx));
  ESP_ERROR_CHECK(xTaskCreatePinnedToCore(audio,"audio",6144,nullptr,5,nullptr,0)==pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
  Serial.println("b directo | f FIR | i IIR | 1 1000 Hz | 2 3250 Hz | 3 4000 Hz | 4 5000 Hz");
}

void loop() {
  static Seleccion objetivo={'b',1000};
  while (Serial.available()) {
    int c=Serial.read();
    if (c=='b' || c=='f' || c=='i') objetivo.modo=c;
    else if (c>='1' && c<='4') objetivo.hz=TONOS[c-'1'];
    else continue;
    xQueueOverwrite(ordenes,&objetivo);
  }
  Informe r;
  if (xQueueReceive(informes,&r,0)==pdTRUE)
    Serial.printf("modo=%c tono=%d picoHz=%u entrada_dBFS=%.1f A_dB=%.2f filtro_us=%.1f filtro_max_us=%u total_us=%.1f total_max_us=%u errores=%u clips=%u\n",
      r.sel.modo,r.sel.hz,r.picoHz,r.entradaDB,r.atenuacion,r.filtroUs,r.maxFiltroUs,r.totalUs,r.maxTotalUs,r.errores,r.saturadas);
  delay(5);
}
