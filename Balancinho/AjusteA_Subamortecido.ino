// Nano ESP32 • Bola e viga • Ajuste A subamortecido
// Polos e ganhos do lugar das raízes no plano z, T = 20 ms.
#include "src/Aplicacao.h"

constexpr Sintonia SINTONIA = {
  0.813464772441136,  // p: polo do compensador
  6.5102926224257605,  // K: ganho (rad/m)
  0.9767452464450059   // c: zero do compensador
};

void setup() { iniciarBolaViga(SINTONIA); }
void loop() { atualizarBolaViga(); }
