#include "Aplicacao.h"

constexpr Sintonia A = {
  0.7233950883239982,   // polo discreto do avanço
  15.84246641470499,    // ganho discreto do avanço
  0.9664308376402035,   // zero discreto do avanço
  0.006806061638793334, // Ki*T/2
  0.7645915846274867    // peso da referência
};

constexpr Sintonia B = {
  0.7174753112924001,   // polo discreto do avanço
  17.68618802056331,    // ganho discreto do avanço
  0.9747686205470866,   // zero discreto do avanço
  0.004219221366136997, // Ki*T/2
  0.7469738762125357    // peso da referência
};

void setup() { iniciarBolaViga(B); }
void loop() { atualizarBolaViga(); }