#pragma once
//-------------------------------------------------------------------------------------------------------------
// Filtro de altura (EKF)
//   Estado   x = [velocidad, altura, sesgo_presion, temperatura]   (m/s, m, Pa, grados C)
//   Entrada  u = aceleracion vertical sin gravedad               (m/s^2, con roll y pitch del filtro de actitud)
//   Medicion z = [presion del barometro, temperatura promedio]  (Pa, grados C)
//   La altura es relativa: h = 0 donde se midio la presion de referencia (la del arranque)
//   El sesgo de presion absorbe la deriva lenta del barometro (clima, calentamiento)
//-------------------------------------------------------------------------------------------------------------
#include <math.h>
#include "ExtendedKalmanFilter.hpp"

namespace altura
{

    // TODO Parametros: aqui se ajusta el filtro
    constexpr int N = 4; //? estados: velocidad, altura, sesgo de presion, temperatura
    constexpr int M = 2; //? mediciones: presion, temperatura promedio

    constexpr float Q_ACEL = 0.03f;          //? ruido de la aceleracion (m/s^2): v += u*dt -> q_v = (Q_ACEL*dt)^2. Incluye el error por inclinacion
    constexpr float Q_P_SESGO = 1e-9;       //? Pa^2/s: cuanto puede cambiar el sesgo de presion: q = Q_P_SESGO * dt. Mas alto = absorbe mas deriva
    constexpr float Q_TEMP = 1e-2f;          //? cuanto puede cambiar la temperatura: q = Q_TEMP * dt
    constexpr float R_PRESION = 2.3f;        //? varianza de la presion del BMP280 (Pa^2)  (medirla en reposo como las demas)
   
    
    constexpr float R_TEMP_MIN = 0.04f;      //? piso de la varianza de la temperatura (grados^2), evita R = 0
    constexpr float OFFSET_TEMP = 0.0f;      //? valor inicial de la diferencia BMP280 - LM75A (autocalentamiento); en iniciar() se mide y luego se sigue lento
    constexpr float TAU_OFFSET_TEMP = 60.0f; //? s: constante de tiempo con la que se sigue esa diferencia (el BMP280 se calienta con los minutos)
    constexpr float P0_VEL = 0.001f;
    constexpr float P0_ALT = 0.001f;
    constexpr float P0_SESGO_PRES = 0.0f;    //? Pa^2: incertidumbre inicial del sesgo de presion (std 2 Pa ~ 0.2 m)
    constexpr float P0_TEMP = 1.0f;
    constexpr float REF_G = 1.0f;            //? lo que marca el acelerometro vertical en reposo (en g); valor por defecto, en el arranque se mide
    constexpr float TOL_REF_G = 0.1f;        //? si lo medido al arrancar se aleja mas de esto de 1 g, se descarta (placa en movimiento)
   
   
   static float GammaQ = 0.001f; //? se usa en Q del sesgo de presion, Q de la temperatura y R de la temperatura
static float GammaR = 0.0138865f;  // R(0) = 1e-3
static float kappaR = 1.0e-10f;    // piso en movimiento: (1e-10)^2 = 1e-20
static float betaR  = 6.0f;
static float alphaR = 2.0f;

    constexpr int MUESTRAS_DESCARTE = 25;    //? primeras lecturas del barometro que se ignoran (aun no se estabiliza)
    constexpr int MUESTRAS_REF = 25;         //? lecturas que se promedian para P_ref (1 s a 25 Hz)
    constexpr float P_MIN = 30000.0f;        //? presiones fuera de este rango (Pa) se consideran lecturas malas
    constexpr float P_MAX = 110000.0f;

    constexpr float G0 = 9.80665f;         //? m/s^2
    constexpr float L_GRAD = 0.0065f;      //? gradiente termico (K/m)
    constexpr float M_AIRE = 0.0289644f;   //? masa molar del aire (kg/mol)
    constexpr float R_GAS = 8.31447f;      //? constante de los gases (J/(mol K))
    constexpr float N_BARO = G0 * M_AIRE / (R_GAS * L_GRAD); //? 5.2559
    constexpr float K_CELSIUS = 273.15f;
    constexpr float D2R = 3.14159265f / 180.0f;

    struct Entrada
    {
        float u;  //? aceleracion vertical sin gravedad (m/s^2)
        float dt; //? tiempo real entre muestras
    };

    static ExtendedKalmanFilter ekf;
    static Entrada entrada;
    static float p_ref = 101325.0f;  //? presion en h = 0 (se fija en iniciar)
    static float ultima_inn_P = NAN; //? ultima innovacion de presion (solo cambia cuando llega dato nuevo del barometro)
    static float ultima_inn_T = NAN; //? ultima innovacion de temperatura
    static float ref_g = REF_G;             //? referencia de 1 g medida en el arranque
    static float offset_temp = OFFSET_TEMP; //? diferencia BMP280 - LM75A (corrige el desfase fijo entre termometros)

    // TODO Funciones de apoyo
    // Componente vertical de la aceleracion medida (en g). En reposo vale ~1 g
    static float verticalG(const float acc[3], float roll, float pitch)
    {
        const float sp = sinf(roll * D2R), cp = cosf(roll * D2R);
        const float st = sinf(pitch * D2R), ct = cosf(pitch * D2R);

        return -st * acc[0] + sp * ct * acc[1] + cp * ct * acc[2];
    }

    // Aceleracion vertical sin gravedad (m/s^2). acc en g (ejes de la placa), roll y pitch en grados
    static float aceleracionVertical(const float acc[3], float roll, float pitch)
    {
        return G0 * (verticalG(acc, roll, pitch) - ref_g);
    }

    // Presion a la altura h con temperatura T (grados C): P = p_ref * (TK / (TK + L*h))^n
    //* se calcula con log1p para no perder precision en float cuando L*h/D es muy pequeno
    static float presionModelo(float h, float T)
    {
        const float TK = T + K_CELSIUS;
        const float D = TK + L_GRAD * h;
        return p_ref * expf(N_BARO * log1pf(-L_GRAD * h / D));
    }

    // Altura calculada solo con la presion (sin filtro), para comparar
    inline float altitudBaro(float presion, float T)
    {
        const float TK = T + K_CELSIUS;
        return TK * (powf(p_ref / presion, 1.0f / N_BARO) - 1.0f) / L_GRAD;
    }


    // TODO Funciones que usa la clase ExtendedKalmanFilter
    //  Modelo: v += u*dt;  h += v*dt + 1/2*u*dt^2;  sesgo de presion y T no cambian
    static void f(const float *x, float *x_next, void *ctx)
    {
        const Entrada *e = static_cast<const Entrada *>(ctx);

        x_next[0] = x[0] + e->u * e->dt;                                 // velocidad
        x_next[1] = x[1] + x[0] * e->dt + 0.5f * e->u * e->dt * e->dt;   // altura
        x_next[2] = x[2];                                                // el sesgo de presion sigue igual
        x_next[3] = x[3];                                                // la temperatura sigue igual
    }

    // Se mide la presion (formula barometrica + sesgo), 
    static void h(const float *x, float *z_pred, void *ctx)
    {
        z_pred[0] = presionModelo(x[1], x[3]) + x[2];
        z_pred[1] = x[3];
    }

    //? Jacobiano F = df/dx (solo cambia con dt, se carga en cada paso ANTES de predecir)
    static void cargarF()
    {
        const float dt = entrada.dt;
        float *F = ekf.F();

        F[1 * N + 0] = dt; // altura respecto a la velocidad
    }

    // Ruido del proceso: solo la diagonal
    static void cargarQ(const float *u)
    {
        float *Q = ekf.Q();
                //? Todo valor ya es varianza sigma^2
        const float fu = 1.0f + fabsf(u[0]);
        Q[0 * N + 0] = Q_ACEL*Q_ACEL*GammaQ*GammaQ;
        Q[1 * N + 1] = Q_ACEL*GammaQ*Q_ACEL*GammaQ*10;
        Q[2 * N + 2] = Q_P_SESGO;
        Q[3 * N + 3] = Q_TEMP*GammaQ*Q_TEMP*GammaQ;                                     
    }
    //? Jacobiano H = dh/dx. Depende del estado: se carga DESPUES de predecir()
    static void cargarH()
    {
        const float *x = ekf.X();
        float *H = ekf.H();

        const float TK = x[3] + K_CELSIUS;
        const float D = TK + L_GRAD * x[1];
        const float P = presionModelo(x[1], x[3]);

        H[0 * N + 1] = -N_BARO * L_GRAD * P / D;              // presion respecto a la altura
        H[0 * N + 2] = 1.0f;                                  // presion respecto al sesgo de presion
        H[0 * N + 3] = N_BARO * L_GRAD * x[1] * P / (TK * D); // presion respecto a la temperatura
        H[1 * N + 3] = 1.0f;                                  // la medicion 1 es la temperatura
    }

    // R: ruido de las mediciones. La temperatura cambia en cada paso: si los dos termometros
    // no coinciden, se confia menos en el promedio (varianza = |dT|^2)
    static void cargarR(float t_bmp, float t_lm,const float *u)
    {
        float *R = ekf.R();
        const float dT = (t_bmp - offset_temp) - t_lm; // el desfase fijo no cuenta como desacuerdo
        float termR = (R_PRESION * GammaR) / (1.0f + exp10f(betaR * fabsf(u[0]) - alphaR)) + kappaR;
        R[0 * M + 0] = termR * termR;
        R[1 * M + 1] = fmaxf(R_TEMP_MIN, dT * dT)*GammaQ*fmaxf(R_TEMP_MIN, dT * dT)*GammaQ; //? piso de la varianza de la temperatura (grados^2), evita R = 0
    }

    // TODO Lo que se llama desde la tarea del filtro
    //  Referencias del arranque (la placa debe estar quieta ~1 s): descarta las primeras lecturas del
    //  barometro y promedia las siguientes. En la misma ventana mide cuanto marca el acelerometro vertical
    //  en reposo (ref_g).
    //  Se llama en CADA muestra; devuelve true cuando p_media ya es valida.
    //* promediar ~1 s evita que una sola lectura mala fije el cero de altura
    static int ref_desc = 0;
    static int ref_n = 0;
    static double ref_suma = 0.0;
    static double ref_suma_g = 0.0;
    static int ref_n_g = 0;
    static bool ref_g_listo = false;
    inline bool prepararReferencia(const float acc[3], float roll, float pitch,
                                   float presion, bool baro_nueva, float &p_media)
    {
        if (ref_n < MUESTRAS_REF)
        {
            if (ref_desc >= MUESTRAS_DESCARTE)
            { //? ventana de promedio: solo despues de descartar las primeras lecturas del barometro
                ref_suma_g += verticalG(acc, roll, pitch);
                ref_n_g++;
            }
            if (baro_nueva && presion > P_MIN && presion < P_MAX)
            {
                if (ref_desc < MUESTRAS_DESCARTE)
                    ref_desc++;
                else
                {
                    ref_suma += presion;
                    ref_n++;
                }
            }
        }
        if (ref_n < MUESTRAS_REF)
            return false;

        if (!ref_g_listo)
        {
            ref_g_listo = true;
            const float g_media = static_cast<float>(ref_suma_g / ref_n_g);
            if (fabsf(g_media - REF_G) < TOL_REF_G) // si la placa se movia, se queda con el valor por defecto
                ref_g = g_media;
        }
        p_media = static_cast<float>(ref_suma / ref_n);
        return true;
    }

    //  Una sola vez, con la presion de referencia (de prepararReferencia)
    //  hay_lm = false: no hay LM75A, se usa solo la temperatura del BMP280
    inline esp_err_t iniciar(float presion, float t_bmp, float t_lm, bool hay_lm)
    {
        esp_err_t err = ekf.init(N, M); // deja todas las matrices en cero
        if (err != ESP_OK)
            return err;

        ekf.setFunciones(f, h, &entrada);

        if (!hay_lm)
            t_lm = t_bmp;
        offset_temp = hay_lm ? (t_bmp - t_lm) : 0.0f; // desfase inicial entre termometros

        p_ref = presion; // la altura cero es donde arranca el filtro
        ekf.X()[0] = 0.0f;                  // velocidad
        ekf.X()[1] = 0.0f;                  // altura
        ekf.X()[2] = 0.0f;                  // sesgo de presion
        ekf.X()[3] = 0.5f * (t_bmp + t_lm); // temperatura

        // P: confianza inicial (diagonal)
        float *P = ekf.P();
        P[0 * N + 0] = P0_VEL;
        P[1 * N + 1] = P0_ALT;
        P[2 * N + 2] = P0_SESGO_PRES;
        P[3 * N + 3] = P0_TEMP;

        //? estos son los valores de F que no cambian, por eso se cargan una sola vez,
        //? los que si cambian estan en la funcion cargarF()
        float *F = ekf.F();
        F[0 * N + 0] = 1.0f;
        F[1 * N + 1] = 1.0f;
        F[2 * N + 2] = 1.0f;
        F[3 * N + 3] = 1.0f;

        return ESP_OK;
    }

    inline void ponerCeroAltura(float presion)
    {
        p_ref = presion;
        ekf.X()[0] = 0.0f;
        ekf.X()[1] = 0.0f;
        ekf.X()[2] = 0.0f;
    }

    // En cada muestra del IMU.  baro_nueva = el barometro se leyo en esta muestra
    //  acc en g (ejes de la placa), roll y pitch en grados (del filtro de actitud)
    inline esp_err_t paso(const float acc[3], float roll, float pitch,
                          float presion, float t_bmp, float t_lm, bool hay_lm,
                          bool baro_nueva, float dt)
    {
        entrada.u = aceleracionVertical(acc, roll, pitch);
        entrada.dt = dt;

        cargarF();
        cargarQ(&entrada.u);
        esp_err_t err = ekf.predecir();
        if (err != ESP_OK)
            return err;

        if (hay_lm)
        { //? el desfase BMP280 - LM75A se sigue lento (el BMP280 se calienta con los minutos)
            const float a = fminf(1.0f, dt / TAU_OFFSET_TEMP);
            offset_temp += a * ((t_bmp - t_lm) - offset_temp);
        }
        else
            t_lm = t_bmp;

        cargarH();
        cargarR(t_bmp, t_lm,&entrada.u);
        ekf.Z()[0] = presion;
        ekf.Z()[1] = 0.5f * (t_bmp + t_lm);

        // El barometro llega a 25 Hz, el IMU a 200 Hz: solo se corrige con dato nuevo
        ekf.setMedicionActiva(0, baro_nueva);
        ekf.setMedicionActiva(1, baro_nueva);

        err = ekf.actualizar();
        if (err == ESP_OK && baro_nueva)
        { //? ekf.innovacion() queda en cero cuando la medicion no se uso, por eso se guarda la ultima real
            ultima_inn_P = ekf.innovacion()[0];
            ultima_inn_T = ekf.innovacion()[1];
        }
        return err;
    }

    inline float velocidad() { return ekf.X()[0]; }
    inline float altitud() { return ekf.X()[1]; }
    inline float sesgoPresion() { return ekf.X()[2]; } // Pa: deriva del barometro absorbida por el filtro
    inline float temperatura() { return ekf.X()[3]; }
    inline float referenciaG() { return ref_g; }
    inline float desfaseTemp() { return offset_temp; }
    inline float aceleracionU() { return entrada.u; } // aceleracion vertical sin gravedad
    inline float innovacionPresion() { return ultima_inn_P; }
    inline float innovacionTemp() { return ultima_inn_T; }
    inline float presionRef() { return p_ref; }
} // namespace altura