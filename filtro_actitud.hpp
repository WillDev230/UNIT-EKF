#pragma once
//-------------------------------------------------------------------------------------------------------------
// Filtro de actitud (EKF)
//   Estado   x = [roll, pitch, yaw, sesgo_x, sesgo_y, sesgo_z]   (grados y grados/s)
//   Entrada  u = giroscopio                                      (grados/s, ejes de la placa)
//   Medicion z = [roll, pitch] del acelerometro y [yaw] del magnetometro
//-------------------------------------------------------------------------------------------------------------
#include <math.h>
#include "ExtendedKalmanFilter.hpp"

namespace actitud
{

    // TODO Parametros: aqui se ajusta el filtro
    constexpr int N = 6; //? estados
    constexpr int M = 3; //? mediciones: roll, pitch, yaw

    constexpr bool USAR_MAG = true; //? false = el yaw queda solo con el giroscopio

    constexpr float Q_ANGULO = 0.07f;     //? ruido del giroscopio: q = (Q_ANGULO * dt)^2
    constexpr float Q_SESGO = 1e-4f;      //? cuanto puede cambiar el sesgo: q = Q_SESGO * dt
    constexpr float R_ROLL = 5.737e-02f;  //? varianza del roll del acelerometro  (grados^2)
    constexpr float R_PITCH = 2.457e-02f; //? varianza del pitch del acelerometro (grados^2)
    constexpr float R_YAW = 0.4349f;      //? varianza del yaw del magnetometro  (grados^2)
    constexpr float DECLINACION = 8.83f;  //? para que el cero sea respecto al norte geografico
    constexpr float OFFSET_YAW = -90.0f;  //? mismo cero que en Python (0 = eje X de la placa)
    constexpr float P0_ANGULO = 1.0f;
    constexpr float P0_SESGO = 9.0f;
    constexpr float LIMITE_PITCH = 85.0f; //? el pitch nunca llega a 90
    constexpr float TOLERANCIA_G = 0.15f; //? si |acc| se aleja mas de esto de 1 g, no se corrige

    constexpr float D2R = 3.14159265f / 180.0f;
    constexpr float R2D = 180.0f / 3.14159265f;

    struct Entrada
    {
        float gyro[3];
        float dt; //? se quiso pasar el dt a laclase en caso de que variara mucho (por el momento es estable)
    };

    static ExtendedKalmanFilter ekf;
    static Entrada entrada;
    static float ultimo_psi_mag = NAN; //? ultimo yaw calculado con el magnetometro
    static float ultima_inn_psi = NAN; //? su innovacion

    // TODO Funciones de apoyo
    static float wrap180(float a)
    { //? deja el angulo en [-180, 180)
        a = fmodf(a + 180.0f, 360.0f);
        if (a < 0.0f)
            a += 360.0f;
        return a - 180.0f;
    }

    static void limitarAngulos(float *x)
    {
        x[0] = wrap180(x[0]);
        x[1] = fminf(fmaxf(x[1], -LIMITE_PITCH), LIMITE_PITCH);
        x[2] = wrap180(x[2]);
    }

    // Matriz T:  [roll', pitch', yaw'] = T * w
    static void matrizT(const float *x, float T[3][3])
    {
        const float sp = sinf(x[0] * D2R), cp = cosf(x[0] * D2R);
        const float st = sinf(x[1] * D2R), ct = cosf(x[1] * D2R);
        const float tt = st / ct;

        T[0][0] = 1;
        T[0][1] = sp * tt;
        T[0][2] = cp * tt;
        T[1][0] = 0;
        T[1][1] = cp;
        T[1][2] = -sp;
        T[2][0] = 0;
        T[2][1] = sp / ct;
        T[2][2] = cp / ct;
    }

    static void angulosAcc(const float acc[3], float &roll, float &pitch)
    {
        roll = atan2f(acc[1], acc[2]) * R2D;
        pitch = atan2f(-acc[0], sqrtf(acc[1] * acc[1] + acc[2] * acc[2])) * R2D;
    }

    // Yaw del magnetometro compensando la inclinacion (angulos en grados)
    //  mag: ya calibrado por sensores.hpp y en ejes de la placa
    static float yawMagnetometro(const float mag[3], float roll, float pitch)
    {
        const float sp = sinf(roll * D2R), cp = cosf(roll * D2R);
        const float st = sinf(pitch * D2R), ct = cosf(pitch * D2R);

        const float xh = mag[0] * ct + (mag[1] * sp + mag[2] * cp) * st;
        const float yh = mag[1] * cp - mag[2] * sp;

        return wrap180(atan2f(-yh, xh) * R2D + DECLINACION + OFFSET_YAW);
    }

    // TODO Funciones que usa la clase ExtendedKalmanFilter
    //  Modelo: angulos += dt * T * (gyro - sesgo);  el sesgo no cambia
    static void f(const float *x, float *x_next, void *ctx)
    {
        const Entrada *e = static_cast<const Entrada *>(ctx);
        float T[3][3];
        matrizT(x, T);

        const float wx = e->gyro[0] - x[3]; // velocidad sin sesgo
        const float wy = e->gyro[1] - x[4];
        const float wz = e->gyro[2] - x[5];

        x_next[0] = x[0] + e->dt * (T[0][0] * wx + T[0][1] * wy + T[0][2] * wz); // roll
        x_next[1] = x[1] + e->dt * (T[1][0] * wx + T[1][1] * wy + T[1][2] * wz); // pitch
        x_next[2] = x[2] + e->dt * (T[2][0] * wx + T[2][1] * wy + T[2][2] * wz); // yaw
        x_next[3] = x[3];                                                        // los sesgos siguen igual
        x_next[4] = x[4];
        x_next[5] = x[5];
        limitarAngulos(x_next);
    }

    // Se miden directamente roll, pitch y yaw
    static void h(const float *x, float *z_pred, void *ctx)
    {
        z_pred[0] = x[0];
        z_pred[1] = x[1];
        z_pred[2] = x[2];
    }

    // El error de roll o yaw entre 179 y -179 es de 2 grados, no de 358
    static void ajusteInnovacion(float *innov, int m, void *ctx)
    {
        innov[0] = wrap180(innov[0]);
        innov[2] = wrap180(innov[2]);
    }

    //? Jacobiano F = df/dx (se carga en cada paso, ANTES de predecir)
    static void cargarF()
    {
        const float *x = ekf.X();
        const float dt = entrada.dt;
        float *F = ekf.F();

        const float q = entrada.gyro[1] - x[4]; // velocidad sin sesgo
        const float r = entrada.gyro[2] - x[5];

        const float sp = sinf(x[0] * D2R), cp = cosf(x[0] * D2R);
        const float ct = cosf(x[1] * D2R);
        const float tt = sinf(x[1] * D2R) / ct;
        const float sec = 1.0f / ct;
        const float k = dt * D2R;

        // Bloque angulos-angulos
        //?debido a que F no se guarda como una tabla sino como una lista, se accede con F[i * N + j] en lugar de F[i][j]
        //// IA me dice que expresarlo asi para no confundir
        F[0 * N + 0] = 1.0f + k * (cp * q - sp * r) * tt; // roll  respecto a roll
        F[0 * N + 1] = k * (sp * q + cp * r) * sec * sec; // roll  respecto a pitch
        F[1 * N + 0] = k * (-sp * q - cp * r);            // pitch respecto a roll
        F[1 * N + 1] = 1.0f;                              // pitch respecto a pitch
        F[2 * N + 0] = k * (cp * q - sp * r) * sec;       // yaw   respecto a roll
        F[2 * N + 1] = k * (sp * q + cp * r) * sec * tt;  // yaw   respecto a pitch

        // Bloque angulos-sesgos: -dt * T
        float T[3][3];
        matrizT(x, T);

        F[0 * N + 3] = -dt * T[0][0];
        F[0 * N + 4] = -dt * T[0][1];
        F[0 * N + 5] = -dt * T[0][2];

        F[1 * N + 3] = -dt * T[1][0];
        F[1 * N + 4] = -dt * T[1][1];
        F[1 * N + 5] = -dt * T[1][2];

        F[2 * N + 3] = -dt * T[2][0];
        F[2 * N + 4] = -dt * T[2][1];
        F[2 * N + 5] = -dt * T[2][2];
    }

    // Ruido del proceso: solo la diagonal
    static void cargarQ()
    {
        const float dt = entrada.dt;
        float *Q = ekf.Q();

        const float q_ang = (Q_ANGULO * dt) * (Q_ANGULO * dt);
        const float q_sesgo = Q_SESGO * dt;

        Q[0 * N + 0] = q_ang;   // roll
        Q[1 * N + 1] = q_ang;   // pitch
        Q[2 * N + 2] = q_ang;   // yaw
        Q[3 * N + 3] = q_sesgo; // sesgo x
        Q[4 * N + 4] = q_sesgo; // sesgo y
        Q[5 * N + 5] = q_sesgo; // sesgo z
    }
    // H: que estados se miden. Es constante, solo se carga al iniciar
    static void cargarH()
    {
        float *H = ekf.H();

        H[0 * N + 0] = 1.0f; // la medicion 0 es el roll
        H[1 * N + 1] = 1.0f; // la medicion 1 es el pitch
        H[2 * N + 2] = 1.0f; // la medicion 2 es el yaw
    }

    // R: ruido de las mediciones. Es constante, solo se carga al iniciar
    static void cargarR()
    {
        float *R = ekf.R();

        R[0 * M + 0] = R_ROLL;
        R[1 * M + 1] = R_PITCH;
        R[2 * M + 2] = R_YAW;
    }

    // TODO Lo que se llama desde la tarea del filtro
    //  Una sola vez, con la primera lectura
    inline esp_err_t iniciar(const float acc[3], const float mag[3], bool hay_mag)
    {
        esp_err_t err = ekf.init(N, M); // deja todas las matrices en cero
        if (err != ESP_OK)
            return err;

        ekf.setFunciones(f, h, &entrada);
        ekf.setAjusteInnovacion(ajusteInnovacion);

        angulosAcc(acc, ekf.X()[0], ekf.X()[1]); // arranca en los angulos medidos
        if (USAR_MAG && hay_mag) // el yaw arranca donde dice el magnetometro
        {
            ultimo_psi_mag = yawMagnetometro(mag, ekf.X()[0], ekf.X()[1]);
            ekf.X()[2] = ultimo_psi_mag;
        }
        limitarAngulos(ekf.X());

        // P: confianza inicial (diagonal)
        float *P = ekf.P();
        P[0 * N + 0] = P0_ANGULO; // roll
        P[1 * N + 1] = P0_ANGULO; // pitch
        P[2 * N + 2] = P0_ANGULO; // yaw
        P[3 * N + 3] = P0_SESGO;  // sesgo x
        P[4 * N + 4] = P0_SESGO;  // sesgo y
        P[5 * N + 5] = P0_SESGO;  // sesgo z

        //? estas son los valores de la matriz que no cambian, por eso se cargan una sola vez,
        //? las que si cambian estan en la funcion cargarF()
        float *F = ekf.F();
        F[0 * N + 0] = 1.0f;
        F[1 * N + 1] = 1.0f;
        F[2 * N + 2] = 1.0f;
        F[3 * N + 3] = 1.0f;
        F[4 * N + 4] = 1.0f;
        F[5 * N + 5] = 1.0f;

        cargarR();
        cargarH();
        return ESP_OK;
    }

    // En cada muestra del IMU.  mag_nueva = el magnetometro se leyo en esta muestra
    inline esp_err_t paso(const float gyro[3], const float acc[3],
                          const float mag[3], bool mag_nueva, float dt)
    {
        for (int i = 0; i < 3; ++i)
            entrada.gyro[i] = gyro[i];
        entrada.dt = dt;

        cargarF();
        cargarQ();
        esp_err_t err = ekf.predecir();
        if (err != ESP_OK)
            return err;

        angulosAcc(acc, ekf.Z()[0], ekf.Z()[1]);

        // Si la placa esta acelerando, el acelerometro no indica bien la gravedad
        const float g = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
        const bool confiable = fabsf(g - 1.0f) < TOLERANCIA_G;
        ekf.setMedicionActiva(0, confiable);
        ekf.setMedicionActiva(1, confiable);

        // El yaw solo corrige con dato nuevo (y con una inclinacion confiable para compensar)
        const bool mag_ok = USAR_MAG && mag_nueva && confiable;
        if (mag_ok)
        {
            ultimo_psi_mag = yawMagnetometro(mag, ekf.Z()[0], ekf.Z()[1]);
            ekf.Z()[2] = ultimo_psi_mag;
        }
        ekf.setMedicionActiva(2, mag_ok);

        err = ekf.actualizar();
        if (mag_ok)
            ultima_inn_psi = ekf.innovacion()[2];
        limitarAngulos(ekf.X());
        return err;
    }

    inline float roll() { return ekf.X()[0]; }
    inline float pitch() { return ekf.X()[1]; }
    inline float yaw() { return ekf.X()[2]; }
    inline float sesgo(int i) { return ekf.X()[3 + i]; }
    inline float yawMag() { return ultimo_psi_mag; }
    inline float innovacionYaw() { return ultima_inn_psi; }

} // namespace actitud