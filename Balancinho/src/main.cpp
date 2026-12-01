#include <Arduino.h>
#include <BalancinhoAux.h>

// ---------------------------------------------------------------------
// Período de amostragem: T = 20 ms (50 Hz)
// ---------------------------------------------------------------------
constexpr uint32_t CONTROL_PERIOD_MS = 20;

// O projeto foi feito em metros e radianos: converte mm -> m no erro.
constexpr float MM_TO_M = 0.001f;

// Limites mecânicos do servo (graus).
constexpr float MAX_ANGLE = 10.0f;
constexpr float MIN_ANGLE = -10.0f;

// ---------------------------------------------------------------------
// Compensador projetado por alocação de polos direto em Z (T = 20 ms)
//
//   C(z) = (CTRL_B0 + CTRL_B1 z^-1) / (1 + CTRL_A1 z^-1)
//
// Planta: G(s) = -3,6308 / s^2 [m/rad], com ZOH.
// Projeto lento para tolerar o atraso da média móvel de 20 taps (~190 ms):
//   polos de MF (sem filtro): s = -0,6 e s = -2  -> z = 0,9881 e 0,9608
//   terceiro polo: z = 0,8
//
// Equação a diferenças (e em m, v em rad):
//   v[k] = -CTRL_A1*v[k-1] + CTRL_B0*e[k] + CTRL_B1*e[k-1]
// ---------------------------------------------------------------------
constexpr float CTRL_B0 = -21.4655f;
constexpr float CTRL_B1 = 20.9938f;
constexpr float CTRL_A1 = -0.61814f;

// ---------------------------------------------------------------------
// Ação integral em série (tipo PI lento):
//
//   D_I(z) = (z - z_i) / (z - 1),   z_i = e^(-0,2*0,02) ≈ 0,996
//
// Zero em 0,2 rad/s (10x abaixo de wn = 2 rad/s): perde ~6° de fase no
// cruzamento e elimina o erro de regime causado por desnível do servo.
// Forma equivalente: u = v + I,  I[k] = I[k-1] + KI_LAG*v[k-1]
// ---------------------------------------------------------------------
constexpr float KI_LAG = 0.008f;            // 1 - z_i
constexpr float I_MAX = 3.0f * PI / 180.0f; // limite do integrador (rad)
constexpr float ZONA_MORTA_I = 0.003f;      // m (3 mm): abaixo disso não integra

// ---------------------------------------------------------------------
// Estado do controlador
// ---------------------------------------------------------------------
float reference = 0.0f;    // mm
float lastPosition = 0.0f; // mm

float e_old = 0.0f; // m
float v_old = 0.0f; // rad (saída do avanço em k-1)
float integ = 0.0f; // rad (termo integral)
bool controllerStarted = false;

void reiniciarControlador()
{
    integ = 0.0f;
    v_old = 0.0f;
    controllerStarted = false;
}

void setup()
{
    iniciarHardware();
}

void loop()
{
    // Nova referência: atualiza o erro anterior para evitar
    // um pico decorrente da mudança do setpoint.
    if (lerReferencia(reference))
    {
        e_old = (reference - lastPosition) * MM_TO_M;
    }

    if (!periodoControle(CONTROL_PERIOD_MS))
    {
        return;
    }

    float position = 0.0f;
    EstadoSensor estado = lerPosicao(position);

    if (estado == EstadoSensor::SensorParado)
    {
        // Sensor sem responder: servo ao centro e controlador zerado.
        escreverAngulo(0.0f);
        reiniciarControlador();
        return;
    }

    if (estado != EstadoSensor::Ok)
    {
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

    // Integrador: I[k] = I[k-1] + KI_LAG*v[k-1]
    const float integAntes = integ;
    if (fabsf(e) > ZONA_MORTA_I)
    {
        integ = saturar(integ + KI_LAG * v_old, -I_MAX, I_MAX);
    }

    // Avanço: v[k] = -CTRL_A1*v[k-1] + CTRL_B0*e[k] + CTRL_B1*e[k-1]
    float v =
        -CTRL_A1 * v_old
        + CTRL_B0 * e
        + CTRL_B1 * e_old;

    // Saída total em graus.
    float angleBruto = (v + integ) * 180.0f / PI;
    float angle = saturar(angleBruto, MIN_ANGLE, MAX_ANGLE);

    // Anti-windup: se saturou, desfaz a integração deste ciclo.
    if (angle != angleBruto)
    {
        integ = integAntes;
    }

    // Atualiza memórias.
    v_old = v;
    e_old = e;

    escreverAngulo(angle);

    // posição (mm), referência (mm), ângulo (graus), integral (graus)
    imprimirValores({position, reference, angle, integ * 180.0f / PI});
}
