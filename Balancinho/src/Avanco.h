#pragma once
#include <math.h>

struct Sintonia {
  double polo;
  double ganho;
  double zero;
};

// y e referência em metros. Memória u em radianos de viga.
class Avanco {
 public:
  explicit Avanco(Sintonia s) : s_(s) {}

  void reiniciar(double posicaoM) {
    anteriorY_ = posicaoM;
    anteriorU_ = 0.0;
  }

  double calcular(double referenciaM, double posicaoM) {
    // Forma equivalente a p*u_ant - K*(1-c)*r + K*y - K*c*y_ant.
    const double livre = s_.polo * anteriorU_ +
        s_.ganho * ((posicaoM - anteriorY_) +
                    (1.0 - s_.zero) * (anteriorY_ - referenciaM));
    anteriorY_ = posicaoM;
    return livre;
  }

  void registrarAplicado(double rad) { anteriorU_ = rad; }

 private:
  Sintonia s_;
  double anteriorY_ = 0.0;
  double anteriorU_ = 0.0;
};
