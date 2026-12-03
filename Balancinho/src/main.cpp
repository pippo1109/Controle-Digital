#include <Arduino.h>
#include <BalancinhoAux.h>

// =====================================================================
// BOLA E VIGA - Compensador de AVANÇO por ALOCAÇÃO DE POLOS em Z (T = 20 ms)
//
// Uso: digite na serial só a posição desejada em mm (ex.: 0, 50, -30).
// Saída: t_ms, posição (mm), referência (mm), ângulo (graus), velocidade (mm/s)
//
// SERVO_PIN, CENTER_PULSE, US_PER_DEGREE e MAX_VALID_POSITION vêm do
// BalancinhoAux.h (calibração da bancada fica em um lugar só).
// =====================================================================

namespace
{
    // centerPosition, timeout (ms), ROI largura, ROI altura, ROI centro,
    // timing budget (us), período contínuo (ms): 20000 us / 20 ms = 50 Hz.
    DistanceSensor sensor({210, 500, 4, 4, 60, 20000, 20});
}

// ---------------------------------------------------------------------
// Escolha do controlador
//   true : avanço + pequeno integrador (atraso de fase com polo em z = 1)
//          -> leva a bola até a zona morta mesmo com atrito e desnível
//   false: avanço puro (controle clássico) -> a bola para onde o atrito
//          segurar (erro em regime, como na bancada da Quanser)
// ---------------------------------------------------------------------
constexpr bool USAR_INTEGRADOR = true;

// ---------------------------------------------------------------------
// Projeto (alocação de polos em Z)
//   planta: G(z) = b0 (z+1)/(z-1)^2,  b0 = -3,6308*T^2/2  (x'' = -Kb*alfa, ZOH)
//   especificação: wn = 1,9 rad/s, zeta = 0,8
//                  -> z = 0,96981 ± j0,02212 ;  terceiro polo z = 0,85
//   (wn maior deixa a resposta mais rápida; o terceiro polo mais perto de 1
//    mantém o ganho em alta frequência baixo, ~0,5 grau de servo por mm de
//    ruído, para o servo não ficar agressivo)
//
//   AVANÇO PURO:  C(z) = K (z - zc)/(z - pc)          3 polos alocados
//     K = -7,1294  zc = 0,979707  pc = 0,794788
//     MF = 42,3° (média de 3 + 1 amostra de atraso + servo); 0,45 grau/mm
//
//   AVANÇO + INTEGRADOR:  C(z) = K (z - zc)/(z - pc) * (z - zi)/(z - 1)
//     4º polo (integrador) em s = -0,2 rad/s -> z = 0,99601
//     (integrador FRACO de propósito: com -0,35 rad/s a bola ficava caçando
//      a referência por causa da folga e do atrito)
//     K = -7,6935  zc = 0,981568  pc = 0,791205  zi = 0,995927
//     MF = 39,7° (média de 3 + 1 amostra de atraso + servo); 0,49 grau/mm
//     resposta linear a degrau: 90 % em ~1,6 s, sem sobressinal
//
//   Nos dois: condição de ângulo = 180° e módulo = 1 no polo dominante.
//
// Equações a diferenças (e em m, v e u em rad):
//   avanço:      v[k] = -CTRL_A1*v[k-1] + CTRL_B0*e[k] + CTRL_B1*e[k-1]
//   integrador:  u[k] = u[k-1] + v[k] - CTRL_ZI*v[k-1]      (só se USAR_INTEGRADOR)
// ---------------------------------------------------------------------
constexpr float CTRL_B0 = USAR_INTEGRADOR ? -7.693461f : -7.129391f; // K
constexpr float CTRL_B1 = USAR_INTEGRADOR ? 7.551655f : 6.984711f;   // -K*zc
constexpr float CTRL_A1 = USAR_INTEGRADOR ? -0.791205f : -0.794788f; // -pc
constexpr float CTRL_ZI = 0.995927f;                                 // zero do integrador

// ---------------------------------------------------------------------
// Ajustes da bancada
// ---------------------------------------------------------------------
constexpr float MAX_ANGLE = 15.0f;            // graus (limite do servo; ±15° = ±165 us)
constexpr float MIN_ANGLE = -15.0f;
constexpr float POSITION_DIVISOR = 1.043f;    // escala da posição medida
constexpr uint8_t LIMITE_CICLOS_SEM_MEDIDA = 5;

// Folga do servo (compensação pelo sentido do comando, a que funcionou melhor)
constexpr float COMP_FOLGA_GRAUS = 0.5f;      // metade da folga total; 0 desliga
constexpr float HIST_GRAUS = 0.6f;

// Zona morta: com a bola perto da referência e quase parada, o controle
// "estaciona" (servo parado, integrador congelado). Volta se sair da faixa.
constexpr float ZONA_ENTRA_MM = 15.0f;
constexpr float ZONA_SAI_MM = 15.0f;
constexpr float VEL_ENTRA_MM_S = 10.0f;
constexpr float VEL_SAI_MM_S = 30.0f;
constexpr size_t AMOSTRAS_VELOCIDADE = 10;    // velocidade = inclinação em 200 ms

// RAMPA DA REFERÊNCIA PROPORCIONAL AO DEGRAU: a referência anda até o novo
// alvo com velocidade
//     v = |novo alvo - referência atual| / TEMPO_RAMPA_S
// limitada entre VEL_REF_MIN_MM_S e VEL_REF_MAX_MM_S. Degrau maior -> rampa
// mais rápida; todo degrau dentro dos limites leva ~TEMPO_RAMPA_S.
//   ex. (2 s, 20-80 mm/s): 30 mm -> 20 mm/s (1,5 s); 100 mm -> 50 mm/s (2 s);
//       200 mm -> 80 mm/s (2,5 s)
// O máximo limita o sobressinal: no ensaio a bola passava ~0,31 s x a
// velocidade de chegada (80 mm/s -> ~25 mm).
constexpr bool USAR_RAMPA = true;             // false = degrau puro
constexpr float TEMPO_RAMPA_S = 2.0f;
constexpr float VEL_REF_MIN_MM_S = 20.0f;
constexpr float VEL_REF_MAX_MM_S = 80.0f;

// Teste automático (comando "t"): degraus aleatórios de referência
constexpr int TESTE_NUM_DEGRAUS = 10;
constexpr int TESTE_MIN_MM = -140;
constexpr int TESTE_MAX_MM = 140;
constexpr int TESTE_PASSO_MIN_MM = 30;        // diferença mínima entre degraus seguidos
constexpr uint32_t TESTE_DURACAO_MS = 60000;   // tempo em cada referência

// ---------------------------------------------------------------------
constexpr uint32_t CONTROL_PERIOD_MS = 20;
constexpr float MM_TO_M = 0.001f;

// Estado
float alvo = 0.0f;          // mm: referência pedida (serial ou teste)
float reference = 0.0f;     // mm: referência em uso pelo controle (anda em rampa até o alvo)
float velRampa = VEL_REF_MIN_MM_S;  // mm/s: velocidade da rampa do degrau atual
float lastPosition = 0.0f;  // mm
float e_old = 0.0f;         // m
float v_old = 0.0f;         // rad (saída do avanço em k-1)
float u_old = 0.0f;         // rad (saída total aplicada em k-1, já saturada)
bool controllerStarted = false;

int sentido = 0;            // compensação de folga: -1, 0, +1
float extremoComando = 0.0f;

bool naZona = false;
float servoParado = 0.0f;   // ângulo enviado ao servo na zona (graus)
float anguloParado = 0.0f;  // ângulo do controlador na zona (graus)

bool testeAtivo = false;
int testeIndice = 0;
uint32_t testeInicioDegrau = 0;
int testeSequencia[TESTE_NUM_DEGRAUS];

void resetController()
{
    v_old = 0.0f;
    u_old = 0.0f;
    sentido = 0;
    extremoComando = 0.0f;
    naZona = false;
    servoParado = 0.0f;
    anguloParado = 0.0f;
    controllerStarted = false;
}

float compensarFolga(float anguloGraus)
{
    if (COMP_FOLGA_GRAUS <= 0.0f) return anguloGraus;
    if (sentido >= 0)
    {
        if (sentido == 0) sentido = 1;
        if (anguloGraus > extremoComando) extremoComando = anguloGraus;
        else if (anguloGraus < extremoComando - HIST_GRAUS) { sentido = -1; extremoComando = anguloGraus; }
    }
    else
    {
        if (anguloGraus < extremoComando) extremoComando = anguloGraus;
        else if (anguloGraus > extremoComando + HIST_GRAUS) { sentido = 1; extremoComando = anguloGraus; }
    }
    return anguloGraus + sentido * COMP_FOLGA_GRAUS;
}

float filterPosition(float input)
{
    constexpr size_t taps = 3;
    static float history[taps] = {};
    static bool initialized = false;

    if (!initialized)
    {
        for (size_t i = 0; i < taps; ++i) history[i] = input;
        initialized = true;
    }
    for (size_t i = taps - 1; i > 0; --i) history[i] = history[i - 1];
    history[0] = input;

    float output = 0.0f;
    for (size_t i = 0; i < taps; ++i) output += history[i];
    return output / taps;
}

// Velocidade (mm/s) pela inclinação da posição filtrada nos últimos 200 ms.
float estimarVelocidade(float posicaoMm, bool reiniciar)
{
    static float hist[AMOSTRAS_VELOCIDADE] = {};
    static size_t indice = 0;
    static bool cheio = false;

    if (reiniciar || !cheio)
    {
        for (size_t i = 0; i < AMOSTRAS_VELOCIDADE; ++i) hist[i] = posicaoMm;
        indice = 0;
        cheio = true;
        return 0.0f;
    }
    const float antiga = hist[indice];          // amostra de 200 ms atrás
    hist[indice] = posicaoMm;
    indice = (indice + 1) % AMOSTRAS_VELOCIDADE;
    return (posicaoMm - antiga) / (AMOSTRAS_VELOCIDADE * CONTROL_PERIOD_MS * 0.001f);
}

void writeAngle(float deg)
{
    const int pulse = CENTER_PULSE + static_cast<int>(lroundf(deg * US_PER_DEGREE));
    const uint32_t duty = ((uint64_t)pulse * ((1 << 14) - 1)) / 20000;
    ledcWrite(SERVO_PIN, duty);
}

// ---------------------------------------------------------------------
// Referência
// ---------------------------------------------------------------------
// Atualiza o erro anterior quando a referência em uso muda. Para degraus isso
// é equivalente a um pré-filtro que cancela o zero do avanço (controle com
// 2 graus de liberdade): evita o pico e o sobressinal causados pelo zero.
// Com rampa, é aplicado a cada passo da rampa.
void referenciaMudou()
{
    e_old = (reference - lastPosition) * MM_TO_M;
}

void definirReferencia(float mm)
{
    alvo = saturar(mm, -MAX_VALID_POSITION, MAX_VALID_POSITION);
    naZona = false;                      // novo alvo: sai da zona morta e volta a controlar

    if (!USAR_RAMPA)                     // sem rampa: degrau
    {
        reference = alvo;
        referenciaMudou();
        return;
    }
    // velocidade da rampa proporcional ao tamanho do degrau (com limites)
    velRampa = saturar(fabsf(alvo - reference) / TEMPO_RAMPA_S, VEL_REF_MIN_MM_S, VEL_REF_MAX_MM_S);
}

// Avança a referência em uso na direção do alvo (rampa), uma vez por período.
void atualizarRampa()
{
    if (!USAR_RAMPA || reference == alvo) return;
    const float passo = velRampa * CONTROL_PERIOD_MS * 0.001f;
    if (fabsf(alvo - reference) <= passo) reference = alvo;   // chega exatamente no alvo
    else reference += (alvo > reference) ? passo : -passo;
    referenciaMudou();
}

// Teste automático: sorteia TESTE_NUM_DEGRAUS referências entre TESTE_MIN_MM
// e TESTE_MAX_MM (múltiplos de 10 mm), cada uma diferente da anterior em pelo
// menos TESTE_PASSO_MIN_MM, e troca a cada TESTE_DURACAO_MS.
void iniciarTeste()
{
    randomSeed(esp_random());
    int anterior = static_cast<int>(lroundf(alvo));
    for (int i = 0; i < TESTE_NUM_DEGRAUS; ++i)
    {
        int r;
        do
        {
            r = 10 * random(TESTE_MIN_MM / 10, TESTE_MAX_MM / 10 + 1);
        } while (abs(r - anterior) < TESTE_PASSO_MIN_MM);
        testeSequencia[i] = r;
        anterior = r;
    }

    Serial.print("# INICIO DO TESTE: ");
    Serial.print(TESTE_NUM_DEGRAUS);
    Serial.print(" degraus de ");
    Serial.print(TESTE_DURACAO_MS / 1000.0f, 1);
    Serial.print(" s: ");
    for (int i = 0; i < TESTE_NUM_DEGRAUS; ++i)
    {
        Serial.print(testeSequencia[i]);
        Serial.print(i < TESTE_NUM_DEGRAUS - 1 ? " " : "\n");
    }

    testeAtivo = true;
    testeIndice = -1;          // o primeiro degrau é aplicado no próximo ciclo
    testeInicioDegrau = 0;
}

void atualizarTeste(uint32_t agora)
{
    if (!testeAtivo) return;
    if (testeIndice >= 0 && agora - testeInicioDegrau < TESTE_DURACAO_MS) return;

    ++testeIndice;
    if (testeIndice >= TESTE_NUM_DEGRAUS)
    {
        testeAtivo = false;
        Serial.println("# FIM DO TESTE");
        return;
    }
    testeInicioDegrau = agora;
    definirReferencia(testeSequencia[testeIndice]);
    Serial.print("# DEGRAU ");
    Serial.print(testeIndice + 1);
    Serial.print("/");
    Serial.print(TESTE_NUM_DEGRAUS);
    Serial.print(": referencia = ");
    Serial.print(alvo);
    Serial.print(" (rampa ");
    Serial.print(velRampa, 1);
    Serial.println(" mm/s)");
}

// ---------------------------------------------------------------------
// Serial: referência em mm ("50", "-30", "12,5" ou "r 50") ou "t" para o teste
// ---------------------------------------------------------------------
void applyReferenceCommand(String command)
{
    command.trim();
    command.replace(',', '.');

    if (command == "t" || command == "T")
    {
        iniciarTeste();
        return;
    }

    if (command.length() > 0 && (command[0] == 'r' || command[0] == 'R'))
    {
        command = command.substring(1);
        command.trim();
    }

    const char first = command.length() > 0 ? command[0] : '\0';
    const bool numeric = (first >= '0' && first <= '9') ||
                         first == '-' || first == '+' || first == '.';
    if (!numeric)
    {
        Serial.println("# Digite a referencia em mm (ex.: 0, 50, -30) ou t para o teste");
        return;
    }

    if (testeAtivo)
    {
        testeAtivo = false;
        Serial.println("# TESTE CANCELADO");
    }

    definirReferencia(command.toFloat());
    Serial.print("# Nova referencia (mm): ");
    Serial.print(alvo);
    Serial.print(" (rampa ");
    Serial.print(velRampa, 1);
    Serial.println(" mm/s)");
}

void readReferenceCommand()
{
    static String line;
    static uint32_t lastCharTime = 0;

    while (Serial.available())
    {
        const char c = static_cast<char>(Serial.read());
        lastCharTime = millis();
        if (c == '\n' || c == '\r')
        {
            if (line.length() > 0) { applyReferenceCommand(line); line = ""; }
        }
        else if (line.length() < 24)
        {
            line += c;
        }
    }
    if (line.length() > 0 && millis() - lastCharTime > 1000)
    {
        applyReferenceCommand(line);
        line = "";
    }
}

void setup()
{
    Serial.begin(115200);
    ledcAttach(SERVO_PIN, 50, 14);
    writeAngle(0.0f);

    if (!sensor.begin())
    {
        Serial.println("Sensor nao encontrado!");
        while (true) {}
    }

    Serial.println();
    Serial.println(USAR_INTEGRADOR
                       ? "# Avanco + integrador (alocacao de polos em Z) - 50 Hz"
                       : "# Avanco puro (alocacao de polos em Z) - 50 Hz");
    Serial.println("# Digite a referencia em mm (ex.: 0, 50, -30) ou t para o teste automatico");
    Serial.println("# Saida: t_ms, posicao_mm, referencia_mm (em rampa), angulo_graus, velocidade_mm_s");
}

void loop()
{
    readReferenceCommand();

    // Período fixo de 20 ms, sem deriva.
    static uint32_t lastControl = 0;
    const uint32_t currentTime = millis();
    if (currentTime - lastControl < CONTROL_PERIOD_MS) return;
    lastControl += CONTROL_PERIOD_MS;
    if (currentTime - lastControl >= CONTROL_PERIOD_MS) lastControl = currentTime;

    // Teste automático: troca a referência quando dá o tempo do degrau.
    atualizarTeste(currentTime);

    // Leitura do sensor: só medidas dentro da faixa entram no filtro.
    static float rawPosition = 0.0f;
    static bool haveMeasurement = false;
    static uint8_t staleCycles = 0;
    static uint32_t ciclosAviso = 0;

    DistanceMeasurement measurement{};
    if (sensor.update(measurement) &&
        fabsf(measurement.position / POSITION_DIVISOR) <= MAX_VALID_POSITION)
    {
        rawPosition = measurement.position;
        haveMeasurement = true;
        staleCycles = 0;
    }
    else if (staleCycles < 255)
    {
        ++staleCycles;
    }

    if (!haveMeasurement || staleCycles > LIMITE_CICLOS_SEM_MEDIDA)
    {
        // Sem medida válida: viga nivelada e controlador reiniciado.
        writeAngle(0.0f);
        resetController();
        if (++ciclosAviso % 50 == 0) Serial.println("# Sem medida valida do sensor");
        return;
    }

    const float position = filterPosition(rawPosition) / POSITION_DIVISOR; // mm
    const float velocidade = estimarVelocidade(position, !controllerStarted);

    // Rampa: usa a posição da amostra anterior (lastPosition) no truque do e_old.
    atualizarRampa();
    lastPosition = position;

    // Erro em metros (o projeto foi feito em m e rad).
    const float e = (reference - position) * MM_TO_M;

    if (!controllerStarted)
    {
        e_old = e;               // primeira amostra: sem pico
        controllerStarted = true;
    }

    // Zona morta com histerese.
    const float erroMm = reference - position;
    if (naZona)
    {
        if (fabsf(erroMm) > ZONA_SAI_MM || fabsf(velocidade) > VEL_SAI_MM_S) naZona = false;
    }
    else
    {
        if (reference == alvo &&                           // só estaciona com a rampa terminada
            fabsf(erroMm) < ZONA_ENTRA_MM && fabsf(velocidade) < VEL_ENTRA_MM_S) naZona = true;
    }

    float angle;
    if (naZona)
    {
        // Estacionado: servo parado, avanço e integrador congelados.
        angle = anguloParado;
        writeAngle(servoParado);
        e_old = e;               // ao sair da zona, sem pico
    }
    else
    {
        // Avanço: v[k] = -CTRL_A1*v[k-1] + CTRL_B0*e[k] + CTRL_B1*e[k-1]
        const float v = -CTRL_A1 * v_old + CTRL_B0 * e + CTRL_B1 * e_old;

        // Integrador (se usado): u[k] = u[k-1] + v[k] - CTRL_ZI*v[k-1].
        // u_old é o valor JÁ saturado -> não acumula no limite (anti-windup).
        float u = USAR_INTEGRADOR ? (u_old + v - CTRL_ZI * v_old) : v;

        angle = u * 180.0f / PI;
        if (angle > MAX_ANGLE) angle = MAX_ANGLE;
        if (angle < MIN_ANGLE) angle = MIN_ANGLE;

        u_old = angle * PI / 180.0f;
        v_old = v;
        e_old = e;

        anguloParado = angle;
        servoParado = compensarFolga(angle);
        writeAngle(servoParado);
    }

    // t_ms, posição (mm), referência em uso (mm), ângulo (graus), velocidade (mm/s)
    Serial.print(currentTime);
    Serial.print(",");
    Serial.print(position);
    Serial.print(",");
    Serial.print(reference);
    Serial.print(",");
    Serial.print(angle);
    Serial.print(",");
    Serial.println(velocidade);
}
