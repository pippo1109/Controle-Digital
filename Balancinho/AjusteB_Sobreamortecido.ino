// Nano ESP32 • Bola e viga • Ajuste B sobreamortecido
// Polos e ganhos do lugar das raízes no plano z, T = 20 ms.
#include "src/Aplicacao.h"

constexpr Sintonia SINTONIA = {
  0.6941909706750055,  // p: polo do compensador
  14.009682481894725,  // K: ganho (rad/m)
  0.9840905924313317   // c: zero do compensador
};

void setup() { iniciarBolaViga(SINTONIA); }
void loop() { atualizarBolaViga(); }
