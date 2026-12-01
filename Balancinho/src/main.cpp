#include <Arduino.h>
#include <BalancinhoAux.h>

namespace
{
    // Últimos dois parâmetros: se forem timing budget (us) e período (ms)
    // da medição, 20000/20 dão 50 Hz. Confira na struct do BalancinhoAux.
    DistanceSensor sensor({216, 500, 4, 4, 60, 20000, 20});
}

#define SERVO_PIN D2

constexpr int CENTER_PULSE = 1467;
constexpr int US_PER_DEGREE = 11;

// Referência da posição da bola (mm, mesma unidade de measurement.position).
float reference = 0.0f;

// Limites mecânicos do servo (graus).
constexpr float MAX_ANGLE = 10.0f;
constexpr float MIN_ANGLE = -10.0f;

// Limite de medição (mm).
constexpr float MAX_VALID_POSITION = 180.0f;

// O projeto foi feito em metros e radianos: converte mm -> m no erro.
constexpr float MM_TO_M = 0.001f;

// Frequência de amostragem: 50 Hz.
constexpr uint32_t CONTROL_PERIOD_MS = 20;

// Ciclos seguidos sem medição nova antes de levar o servo ao centro.
constexpr uint8_t MAX_STALE_CYCLES = 5;

// ---------------------------------------------------------------------
// Compensador projetado por alocação de polos direto em Z (T = 20 ms)
//
//   C(z) = (CTRL_B0 + CTRL_B1 z^-1) / (1 + CTRL_A1 z^-1)
//
// Planta: G(s) = -3,6308 / s^2 [m/rad], com ZOH.
// Polos de malha fechada desejados:
//   par dominante: wn = 2 rad/s, zeta = 0,7  (z = 0,972 ∠ ±0,029)
//   terceiro polo: z = 0,7
//
// Equação a diferenças (e em m, u em rad):
//   u[k] = -CTRL_A1*u[k-1] + CTRL_B0*e[k] + CTRL_B1*e[k-1]
// ---------------------------------------------------------------------
constexpr float CTRL_B0 = -12.4817f;
constexpr float CTRL_B1 = 12.1603f;
constexpr float CTRL_A1 = -0.65305f;

// Memórias do controlador.
float e_old = 0.0f; // m
float u_old = 0.0f; // rad
bool controllerStarted = false;

float lastPosition = 0.0f; // mm

float filterPosition(float input)
{
    constexpr size_t taps = 3;
    constexpr float coefficient = 1.0f / taps;

    static float history[taps] = {};
    static bool initialized = false;

    if (!initialized)
    {
        for (size_t i = 0; i < taps; ++i)
        {
            history[i] = input;
        }

        initialized = true;
    }

    for (size_t i = taps - 1; i > 0; --i)
    {
        history[i] = history[i - 1];
    }

    history[0] = input;

    float output = 0.0f;

    for (size_t i = 0; i < taps; ++i)
    {
        output += coefficient * history[i];
    }

    return output;
}

void writeAngle(float deg)
{
    int pulse =
        CENTER_PULSE +
        static_cast<int>(deg * US_PER_DEGREE);

    uint32_t duty =
        ((uint64_t)pulse * ((1 << 14) - 1)) / 20000;

    ledcWrite(SERVO_PIN, duty);
}

void applyReferenceCommand(String command)
{
    command.trim();
    command.replace(',', '.'); // aceita "12,5"

    // Basta digitar o número. Um "r" na frente ainda é tolerado.
    if (command.length() > 0 &&
        (command[0] == 'r' || command[0] == 'R'))
    {
        command = command.substring(1);
        command.trim();
    }

    char first = command.length() > 0 ? command[0] : '\0';

    bool numeric =
        (first >= '0' && first <= '9') ||
        first == '-' || first == '+' || first == '.';

    if (!numeric)
    {
        Serial.println("Valor invalido. Digite a referencia em mm (ex.: 50)");
        return;
    }

    float newReference = command.toFloat();

    if (newReference > MAX_VALID_POSITION)
    {
        newReference = MAX_VALID_POSITION;
    }

    if (newReference < -MAX_VALID_POSITION)
    {
        newReference = -MAX_VALID_POSITION;
    }

    reference = newReference;

    // Atualiza o erro anterior para evitar
    // um pico decorrente da mudança do setpoint.
    e_old = (reference - lastPosition) * MM_TO_M;

    Serial.print("Nova referencia (mm): ");
    Serial.println(reference);
}

// Leitura da serial sem bloquear o controle: monta a linha caractere a
// caractere e aceita \n, \r, \r\n ou nenhum terminador (envia após 1 s
// sem novos caracteres). Funciona com monitores que mandam cada tecla
// na hora, como o do PlatformIO.
void readReferenceCommand()
{
    static String line;
    static uint32_t lastCharTime = 0;

    while (Serial.available())
    {
        char c = static_cast<char>(Serial.read());
        lastCharTime = millis();

        if (c == '\n' || c == '\r')
        {
            if (line.length() > 0)
            {
                applyReferenceCommand(line);
                line = "";
            }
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

        while (true)
        {
        }
    }

    Serial.println();
    Serial.println("Sistema iniciado.");
    Serial.println("Compensador digital por alocacao de polos - 50 Hz");
    Serial.println("Digite a referencia em mm e tecle Enter.");
    Serial.println("Exemplos: 0, 50, -30");
}

void loop()
{
    readReferenceCommand();

    static uint32_t lastControl = 0;

    uint32_t currentTime = millis();

    if (currentTime - lastControl < CONTROL_PERIOD_MS)
    {
        return;
    }

    // Avança exatamente um período (sem acumular deriva).
    // Se atrasou mais de um período, ressincroniza.
    lastControl += CONTROL_PERIOD_MS;

    if (currentTime - lastControl >= CONTROL_PERIOD_MS)
    {
        lastControl = currentTime;
    }

    // Mantém T fixo em 20 ms: se não chegou medição nova,
    // reutiliza a última em vez de pular o ciclo.
    static float rawPosition = 0.0f;
    static bool haveMeasurement = false;
    static uint8_t staleCycles = 0;

    DistanceMeasurement measurement{};

    if (sensor.update(measurement))
    {
        rawPosition = measurement.position;
        haveMeasurement = true;
        staleCycles = 0;
    }
    else if (staleCycles < 255)
    {
        ++staleCycles;
    }

    if (!haveMeasurement)
    {
        return;
    }

    if (staleCycles > MAX_STALE_CYCLES)
    {
        // Sensor sem responder: servo ao centro.
        writeAngle(0.0f);
        return;
    }

    float position =
        filterPosition(rawPosition) / 1.043f;

    if (position > MAX_VALID_POSITION)
    {
        Serial.print("Medicao ignorada: ");
        Serial.println(position);

        return;
    }

    lastPosition = position;

    // Erro em metros (os ganhos foram projetados em m e rad).
    float e = (reference - position) * MM_TO_M;

    // Primeira amostra: evita o pico causado por e_old = 0.
    if (!controllerStarted)
    {
        e_old = e;
        controllerStarted = true;
    }

    // u[k] = -CTRL_A1*u[k-1] + CTRL_B0*e[k] + CTRL_B1*e[k-1]
    float angleRad =
        -CTRL_A1 * u_old
        + CTRL_B0 * e
        + CTRL_B1 * e_old;

    // Converte radianos para graus.
    float angle =
        angleRad * 180.0f / PI;

    // Saturação mecânica.
    if (angle > MAX_ANGLE)
    {
        angle = MAX_ANGLE;
    }

    if (angle < MIN_ANGLE)
    {
        angle = MIN_ANGLE;
    }

    // Armazena a saída efetivamente aplicada (anti-windup),
    // convertida novamente para radianos.
    u_old = angle * PI / 180.0f;

    // Atualiza o erro anterior.
    e_old = e;

    writeAngle(angle);

    // Saída serial:
    // posição (mm), referência (mm), ângulo (graus)
    Serial.print(position);
    Serial.print(",");
    Serial.print(reference);
    Serial.print(",");
    Serial.println(angle);
}