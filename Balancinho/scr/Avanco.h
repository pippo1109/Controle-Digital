#pragma once
#include <math.h>

struct Sintonia {
  double polo, ganho, zero, kiT2, beta;
};

class Avanco {
 public:
  explicit Avanco(Sintonia s) : s_(s) {}
  void reiniciar(double y, double r) {
    yAnt_ = y;
    rAnt_ = r;
    erroAnt_ = y-r;
    avanco_ = integral_ = 0;
  }

  // Unidades internas: metro, radiano e segundo. lim é o curso virtual disponível.
  double calcular(double r, double y, double lim, bool valida) {
    const double mediaR = (r+rAnt_)*0.5;
    avanco_ = s_.polo*avanco_ + s_.ganho*
              (y-s_.zero*yAnt_-s_.beta*(1-s_.zero)*mediaR);
    const double erro = y-r;
    const double di = valida ? s_.kiT2*(erro+erroAnt_) : 0;
    const double candidato = fmax(-lim, fmin(lim, integral_+di));
    const double soma = avanco_+candidato;
    if (fabs(soma)<=lim || soma*di<=0) integral_=candidato;
    erroAnt_=erro;
    rAnt_=r;
    yAnt_=y;
    return fmax(-lim,fmin(lim,avanco_+integral_));
  }
 private:
  Sintonia s_;
  double yAnt_=0, rAnt_=0, erroAnt_=0, avanco_=0, integral_=0;
};
