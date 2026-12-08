#pragma once
#include <cmath>
#include <cstring>
#include "Coeficientes.h"

constexpr unsigned BLOQUE = 128;
constexpr unsigned NTAPS = sizeof(FIR) / sizeof(FIR[0]);
constexpr unsigned NSECC = sizeof(SOS) / sizeof(SOS[0]);

struct Filtros {
  float memoria[NTAPS] = {};
  unsigned posicion = 0;
  float estado[NSECC][2] = {};

  float fir(float x) {
    memoria[posicion] = x;
    unsigned indice = posicion;
    float y = 0;
    for (float b : FIR) {
      y += b * memoria[indice];
      indice = indice == 0 ? NTAPS - 1 : indice - 1;
    }
    if (++posicion == NTAPS) posicion = 0;
    return y;
  }

  float iir(float x) {
    for (unsigned i = 0; i < NSECC; ++i) {
      const float *c = SOS[i];  // Forma directa II transpuesta.
      const float y = c[0]*x + estado[i][0];
      estado[i][0] = c[1]*x - c[3]*y + estado[i][1];
      estado[i][1] = c[2]*x - c[4]*y;
      x = y;
    }
    return x;
  }
};

// FFT radix-2 con ventana Hann periódica, Fs/128 = 125 Hz por bin.
struct Analizador {
  float ventana[BLOQUE], real[BLOQUE], imag[BLOQUE];
  float coseno[BLOQUE/2], seno[BLOQUE/2];
  unsigned destino[BLOQUE];

  void preparar() {
    for (unsigned n = 0; n < BLOQUE; ++n) {
      const float ang = 6.28318530718f*n/BLOQUE;
      ventana[n] = 0.5f*(1.0f-cosf(ang));
      if (n < BLOQUE/2) { coseno[n] = cosf(ang); seno[n] = -sinf(ang); }
      unsigned j = 0, v = n;
      for (unsigned etapa = 1; etapa < BLOQUE; etapa <<= 1) {
        j = (j << 1) | (v & 1); v >>= 1;
      }
      destino[n] = j;
    }
  }

  void transformar(const float *entrada) {
    for (unsigned n = 0; n < BLOQUE; ++n) {
      real[destino[n]] = entrada[n]*ventana[n]; imag[destino[n]] = 0;
    }
    for (unsigned largo = 2; largo <= BLOQUE; largo <<= 1) {
      for (unsigned inicio = 0; inicio < BLOQUE; inicio += largo) {
        for (unsigned j = 0; j < largo/2; ++j) {
          unsigned a = inicio+j, b = a+largo/2, k = j*(BLOQUE/largo);
          float re = real[b]*coseno[k]-imag[b]*seno[k];
          float im = real[b]*seno[k]+imag[b]*coseno[k];
          real[b] = real[a]-re; imag[b] = imag[a]-im;
          real[a] += re; imag[a] += im;
        }
      }
    }
  }

  float potencia(unsigned k) const { return real[k]*real[k] + imag[k]*imag[k]; }
};
