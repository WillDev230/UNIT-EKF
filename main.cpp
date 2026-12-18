//-------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------
// Sensores y actuadores 2026-2
//! Faltantes
//? Notas
//* justificaciones
// TODO Secciones
//-------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_timer.h"
extern "C"
{
#include "i2cdev.h"
}
#include "sensores.hpp"
#include "ExtendedKalmanFilter.hpp"
#include "filtro_actitud.hpp"
#include "filtro_altura.hpp"
//-------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------
static const char *TAG_MAIN = "main";
static const char *TAG_ADQ = "adquisicion"; // tarea de sensores
static const char *TAG_ACT = "actitud";     // filtro de actitud
static const char *TAG_ALT = "altura";      // filtro de altura
//-------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------
// TODO Configuracion de sensores
using namespace sensores;
namespace param
{

    constexpr gpio_num_t I2C_SDA = GPIO_NUM_8;
    constexpr gpio_num_t I2C_SCL = GPIO_NUM_9;
    constexpr i2c_port_t I2C_PORT = I2C_NUM_0;
    constexpr uint32_t I2C_FREQ_HZ = 400000; //? Maxima frecuecnia del i2c para no tener problemas de lectura

    constexpr uint32_t Fs_BMI160_Hz = 200;
    constexpr uint32_t Fs_GY273_Hz = 100;
    constexpr uint32_t Fs_BMP280_Hz = 25;
    constexpr uint32_t Fs_LM75_Hz = 2;

    //? Se toma como base el sensor mas rapido que es el BMI160, y se calcula el periodo en microsegundos
    constexpr int64_t Periodo_us = 1000000 / Fs_BMI160_Hz;

    //? Cada cuantos ciclos se lee cada sensor
    constexpr uint32_t Div_GY273 = Fs_BMI160_Hz / Fs_GY273_Hz;
    constexpr uint32_t Div_BMP280 = Fs_BMI160_Hz / Fs_BMP280_Hz;
    constexpr uint32_t Div_LM75 = Fs_BMI160_Hz / Fs_LM75_Hz;

    //? Validaciones por si se pone mal la frecuencia de muestreo de algun sensor
    static_assert(1000000 % Fs_BMI160_Hz == 0, "Periodo no entero en us");
    static_assert(Fs_BMI160_Hz % Fs_GY273_Hz == 0, "Fs_GY273_Hz debe dividir a Fs_BMI160_Hz");
    static_assert(Fs_BMI160_Hz % Fs_BMP280_Hz == 0, "Fs_BMP280_Hz debe dividir a Fs_BMI160_Hz");
    static_assert(Fs_BMI160_Hz % Fs_LM75_Hz == 0, "Fs_LM75_Hz debe dividir a Fs_BMI160_Hz");

    constexpr int PROF_COLA = 40; // 200 ms de muestras a 200 Hz

    //-------------------------------------------------------------------------------------------------------------
    // TODO Bandera de envio por serie (se cambia aqui y se vuelve a compilar)
    //  false = solo lo importante:  E (angulos)  y  A (altura, velocidad, aceleracion, temperatura,
    //          innovacion del barometro, innovacion de la temperatura, altura solo con barometro)
    //  true  = todo lo anterior + C (yaw del magnetometro) + FA / FH (matrices completas de los dos EKF:
    //          estados, z, h(x), innovacion, P, Q, H, K, parametros y R real)
    //? Con false el CSV del puente queda vacio (el CSV se llena con FA / FH) y monitor_ekf.py no recibe datos
    //-------------------------------------------------------------------------------------------------------------
    constexpr bool ENVIAR_TODO = true;

    constexpr uint32_t Fs_SERIAL_Hz = 50; // envios por segundo
    constexpr uint32_t Div_SERIAL = Fs_BMI160_Hz / Fs_SERIAL_Hz;

    constexpr uint32_t Fs_DIAG_Hz = 10; // diagnostico completo de los EKF (FA / FH) por segundo
    constexpr uint32_t Div_DIAG = Fs_BMI160_Hz / Fs_DIAG_Hz;
    static_assert(Fs_BMI160_Hz % Fs_DIAG_Hz == 0, "Fs_DIAG_Hz debe dividir a Fs_BMI160_Hz");
    static_assert(Div_DIAG % Div_SERIAL == 0, "Fs_DIAG_Hz debe ser multiplo de Fs_SERIAL_Hz (mismo t que las lineas E)");
}
//-------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------
// Para verificar que se cumple la frecuencia de muestreo
struct Estadisticas
{ // acumuladas desde el arranque
    uint32_t perdidos;
    uint32_t descartadas;
    uint32_t excedidos;
    uint32_t errores;
    int64_t jitter_max_us;
    int64_t dur_max_us;
};

struct Muestra
{
    int64_t t_ciclo_us; // instante en que desperto la tarea
    uint32_t ciclo;     // contador de ciclos

    LecturaIMU imu;
    LecturaMag mag;
    LecturaBaro baro;
    LecturaTemp temp;

    bool imu_nueva; //? true si el dato se leyo en ESTE ciclo
    bool mag_nueva;
    bool baro_nueva;

    Estadisticas est;
};
//-------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------
static QueueHandle_t cola_muestras = nullptr;

//* El callback solo despierta a la tarea
static void callbackTimer(void *arg)
{
    xTaskNotifyGive(static_cast<TaskHandle_t>(arg));
}

static esp_err_t iniciarTimer(TaskHandle_t tarea)
{
    esp_timer_create_args_t args = {};
    args.callback = &callbackTimer;
    args.arg = tarea;
    args.dispatch_method = ESP_TIMER_TASK;
    args.name = "adq";

    esp_timer_handle_t timer = nullptr;
    esp_err_t err = esp_timer_create(&args, &timer);
    if (err != ESP_OK)
        return err;

    return esp_timer_start_periodic(timer, param::Periodo_us);
}
//-------------------------------------------------------------------------------------------------------------
// TODO Sensores
//-------------------------------------------------------------------------------------------------------------
static SensorIMU sensor_imu;
static SensorMag sensor_mag;
static SensorBaro sensor_baro;
static SensorTemp sensor_temp;

static PinesI2C crearPinesI2C()
{
    PinesI2C p;
    p.sda = param::I2C_SDA;
    p.scl = param::I2C_SCL;
    p.port = param::I2C_PORT;
    p.freq = param::I2C_FREQ_HZ;
    return p;
}

static void iniciarSensores()
{
    const PinesI2C pines = crearPinesI2C();

    while (!sensor_imu.begin(pines))
    { //? BMI160 es el sensor mas importante, se reintenta hasta que responda
        ESP_LOGE(TAG_ADQ, "BMI160 no responde, reintentando");
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    if (!sensor_mag.begin(pines))
        ESP_LOGW(TAG_ADQ, "QMC5883L no responde");
    if (!sensor_baro.begin(pines))
        ESP_LOGW(TAG_ADQ, "BMP280 no responde");
    if (!sensor_temp.begin(pines))
        ESP_LOGW(TAG_ADQ, "LM75A no responde");
}

//-------------------------------------------------------------------------------------------------------------
// TODO Tarea de adquisicion
//-------------------------------------------------------------------------------------------------------------
static void tareaAdquisicion(void *arg)
{
    ESP_LOGI(TAG_ADQ, "tarea iniciada");
    iniciarSensores();

    esp_err_t err = iniciarTimer(xTaskGetCurrentTaskHandle());
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG_ADQ, "fallo el timer: %s", esp_err_to_name(err));
        vTaskDelete(nullptr);
    }

    Muestra m = {};
    uint32_t ciclo = 0;
    int64_t t_ant = 0;

    while (true)
    {
        uint32_t n = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        m.t_ciclo_us = esp_timer_get_time();
        m.ciclo = ++ciclo;
        m.est.perdidos += n - 1;

        if (ciclo > 1)
        { // el primer ciclo no tiene anterior
            int64_t jitter = llabs(m.t_ciclo_us - t_ant - param::Periodo_us);
            if (jitter > m.est.jitter_max_us)
                m.est.jitter_max_us = jitter;
        }
        t_ant = m.t_ciclo_us;

        m.imu_nueva = sensor_imu.leer(m.imu);
        m.mag_nueva = sensor_mag.iniciado() && ciclo % param::Div_GY273 == 0 && sensor_mag.leer(m.mag);
        m.baro_nueva = sensor_baro.iniciado() && ciclo % param::Div_BMP280 == 1 && sensor_baro.leer(m.baro);
        if (sensor_temp.iniciado() && ciclo % param::Div_LM75 == 3)
            sensor_temp.leer(m.temp);

        m.est.errores = sensor_imu.errores() + sensor_mag.errores() + sensor_baro.errores() + sensor_temp.errores();

        if (xQueueSend(cola_muestras, &m, 0) != pdTRUE)
            m.est.descartadas++;

        int64_t dur = esp_timer_get_time() - m.t_ciclo_us;
        if (dur > m.est.dur_max_us)
            m.est.dur_max_us = dur;
        if (dur > param::Periodo_us)
            m.est.excedidos++;
    }
}

//-------------------------------------------------------------------------------------------------------------
// TODO Diagnostico completo de un EKF   (solo se envia si param::ENVIAR_TODO = true)
//  <tag>,t,x[n],z[m],hx[m],inn[m],P[n*n],Q[n*n],H[m*n],K[n*m]      (matrices completas, por filas)
//  FA: actitud  n = 6 (roll, pitch, yaw, sesgo_x, sesgo_y, sesgo_z)   m = 3 (roll, pitch, yaw)    -> 2 + 123 valores
//  FH: altura   n = 3 (v, h, T)                                       m = 2 (presion, temperatura) -> 2 + 39 valores,
//      y al final de la linea FH: gammaQ,gammaR,kappaR,betaR,alphaR (5) y la diagonal de R real (2) -> 2 + 46 en total
//  hx  = h(x) del estado predicho;  inn = z - h(x) (0 si esa medicion no corrigio en este paso)
//  H: fila = medicion, columna = estado.   K: fila = estado, columna = medicion (en cero si no hubo correccion)
//  No imprime el salto de linea: el que llama puede agregar mas valores al final.
//-------------------------------------------------------------------------------------------------------------
static void imprimirValores(const float *v, int cuantos)
{
    for (int i = 0; i < cuantos; ++i)
        printf(",%.9g", v[i]);
}

static void imprimirDiagnostico(const char *tag, long long t_ms, ExtendedKalmanFilter &f)
{
    const int n = f.numEstados();
    const int m = f.numObservaciones();
    printf("%s,%lld", tag, t_ms);
    imprimirValores(f.X(), n);
    imprimirValores(f.Z(), m);
    imprimirValores(f.Zpred(), m);
    imprimirValores(f.innovacion(), m);
    imprimirValores(f.P(), n * n);
    imprimirValores(f.Q(), n * n);
    imprimirValores(f.H(), m * n);
    imprimirValores(f.K(), n * m);
}

// Diagonal de una matriz cuadrada (dim x dim) guardada por filas. Se usa para R real: R[i*m + i]
static void imprimirDiagonal(const float *M, int dim)
{
    for (int i = 0; i < dim; ++i)
        printf(",%.9g", M[i * dim + i]);
}

//-------------------------------------------------------------------------------------------------------------
// TODO Tarea de filtro
//-------------------------------------------------------------------------------------------------------------
static void tareaFiltro(void *arg)
{
    Muestra m;
    bool listo = false;
    bool listo_alt = false; // filtro de altura iniciado
    bool alt_fallo = false; // no pudo iniciar (no se reintenta)
    int64_t t_ant = 0;
    uint32_t cuenta = 0;

    while (true)
    {
        xQueueReceive(cola_muestras, &m, portMAX_DELAY);
        if (!m.imu_nueva)
            continue;

        if (!listo)
        { //? espera hasta 0.5 s la primera lectura del magnetometro
            if (actitud::USAR_MAG && !m.mag_nueva && m.ciclo < 100)
                continue;
            esp_err_t err = actitud::iniciar(m.imu.acc, m.mag.mag, m.mag_nueva);
            if (err != ESP_OK)
            {
                ESP_LOGE(TAG_ACT, "fallo al iniciar: %s", esp_err_to_name(err));
                vTaskDelete(nullptr);
            }
            listo = true;
            t_ant = m.t_ciclo_us;
            continue;
        }

        float dt = (m.t_ciclo_us - t_ant) * 1e-6f; // dt real en segundos
        t_ant = m.t_ciclo_us;

        actitud::paso(m.imu.gyro, m.imu.acc, m.mag.mag, m.mag_nueva, dt);
        cuenta++;

        // Filtro de altura: usa roll y pitch del filtro de actitud
        if (!listo_alt && !alt_fallo)
        { //? promedia ~1 s de presion para P_ref (la placa debe estar quieta); espera hasta 0.5 s la primera del LM75A
            float p_media = 0;
            if (m.baro.t_us != 0 &&
                altura::prepararReferencia(m.imu.acc, actitud::roll(), actitud::pitch(),
                                           m.baro.presion_pa, m.baro_nueva, p_media) &&
                (m.temp.t_us != 0 || m.ciclo >= 100))
            {
                esp_err_t err_alt = altura::iniciar(p_media, m.baro.temp_c,
                                                    m.temp.temp_c, m.temp.t_us != 0);
                if (err_alt != ESP_OK)
                {
                    ESP_LOGE(TAG_ALT, "fallo al iniciar: %s", esp_err_to_name(err_alt));
                    alt_fallo = true;
                }
                else
                {
                    listo_alt = true;
                    ESP_LOGI(TAG_ALT, "P_ref = %.1f Pa  ref_g = %.4f g  desfase T = %.2f C",
                             p_media, altura::referenciaG(), altura::desfaseTemp());
                }
            }
        }
        else if (listo_alt)
        {
            altura::paso(m.imu.acc, actitud::roll(), actitud::pitch(),
                         m.baro.presion_pa, m.baro.temp_c, m.temp.temp_c, m.temp.t_us != 0,
                         m.baro_nueva, dt);
        }

        if (cuenta % param::Div_SERIAL == 0)
        {
            long long t_ms = m.t_ciclo_us / 1000;
            // E,t,phi,theta,psi   (siempre)
            printf("E,%lld,%.2f,%.2f,%.2f\n", t_ms, actitud::roll(), actitud::pitch(), actitud::yaw());

            // C,t,psi_mag   (solo ENVIAR_TODO: yaw del magnetometro, nan si no hay magnetometro)
            if (param::ENVIAR_TODO)
                printf("C,%lld,%.2f\n", t_ms, actitud::yawMag());

            // A,t,h,v,T_K,inn_P,inn_T,u_z,h_baro   (siempre; T en Kelvin, como espera el puente)
            //   h = altura, v = velocidad, T_K = temperatura, inn_P = innovacion del barometro,
            //   inn_T = innovacion de la temperatura, u_z = aceleracion vertical sin gravedad, h_baro = altura solo con barometro
            if (listo_alt)
                printf("A,%lld,%.3f,%.3f,%.2f,%.2f,%.2f,%.3f,%.3f\n", t_ms,
                       altura::altitud(), altura::velocidad(),
                       altura::temperatura() + altura::K_CELSIUS,
                       altura::innovacionPresion(), altura::innovacionTemp(),
                       altura::aceleracionU(),
                       altura::altitudBaro(m.baro.presion_pa, altura::temperatura()));

            // FA / FH: diagnostico completo de los EKF (solo ENVIAR_TODO; mismo t que las lineas E, C y A de arriba)
            if (param::ENVIAR_TODO && cuenta % param::Div_DIAG == 0)
            {
                imprimirDiagnostico("FA", t_ms, actitud::ekf);
                printf("\n");
                if (listo_alt)
                {
                    imprimirDiagnostico("FH", t_ms, altura::ekf); // EKF de altura: n = 3 (v, h, T), m = 2 (P, T)
                    // parametros del filtro de altura: gammaQ,gammaR,kappaR,betaR,alphaR
                    printf(",%.9g,%.9g,%.9g,%.9g,%.9g", altura::GammaQ, altura::GammaR,
                           altura::kappaR, altura::betaR, altura::alphaR);
                    // R REAL usada en este paso (diagonal: presion, temperatura)
                    imprimirDiagonal(altura::ekf.R(), altura::ekf.numObservaciones());
                    printf("\n");
                }
            }
        }
        if (cuenta % param::Fs_BMI160_Hz == 0)
        { //? las lineas con # el puente las muestra como informacion
            // Magnetometro: campo y componente vertical deben mantenerse casi constantes al inclinar
            const float *b = m.mag.mag;
            const float *g = m.imu.acc;
            const float campo = sqrtf(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
            const float vertical = (b[0] * g[0] + b[1] * g[1] + b[2] * g[2]) /
                                   sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
            printf("# campo=%.1f uT  vertical=%.1f uT\n", campo, vertical);
            printf("# presion=%.1f Pa  P_ref=%.1f Pa  T_bmp=%.2f C  T_lm=%.2f C  ref_g=%.4f g  desfase_T=%.2f C\n",
                   m.baro.presion_pa, altura::p_ref, m.baro.temp_c, m.temp.temp_c,
                   altura::referenciaG(), altura::desfaseTemp());
            printf("# modo_envio=%s\n", param::ENVIAR_TODO ? "TODO (E,C,A,FA,FH)" : "IMPORTANTES (E,A)");
            printf("# dur_max=%lld us jitter_max=%lld us excedidos=%lu perdidos=%lu descartadas=%lu errores=%lu\n",
                   (long long)m.est.dur_max_us, (long long)m.est.jitter_max_us, (unsigned long)m.est.excedidos,
                   (unsigned long)m.est.perdidos, (unsigned long)m.est.descartadas, (unsigned long)m.est.errores);
            printf("PAR,%.9g,%.9g,%.9g,%.9g,%.9g\n", altura::GammaQ, altura::GammaR,
                   altura::kappaR, altura::betaR, altura::alphaR);
        }
    }
}
extern "C" void app_main()
{
    ESP_LOGI(TAG_MAIN, "arrancando (envio por serie: %s)",
             param::ENVIAR_TODO ? "TODO: E, C, A, FA, FH" : "IMPORTANTES: E, A");
    ESP_ERROR_CHECK(i2cdev_init()); // antes de cualquier begin()

    cola_muestras = xQueueCreate(param::PROF_COLA, sizeof(Muestra));
    if (!cola_muestras)
    {
        ESP_LOGE(TAG_MAIN, "no se pudo crear la cola");
        return;
    }
    if (xTaskCreate(tareaFiltro, "filtro", 8192, nullptr, 5, nullptr) != pdPASS)
    {
        ESP_LOGE(TAG_MAIN, "no se pudo crear la tarea de filtro");
        return;
    }
    if (xTaskCreate(tareaAdquisicion, "adquisicion", 4096, nullptr, 10, nullptr) != pdPASS)
    {
        ESP_LOGE(TAG_MAIN, "no se pudo crear la tarea de adquisicion");
    }
}