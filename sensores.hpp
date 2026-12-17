#pragma once
// Sensores I2C del proyecto: BMI160 (acel + giro), QMC5883L (magnetometro),
// BMP280 (presion + temperatura) y LM75A (temperatura).
//
// Cada sensor es una clase con la misma forma:
//   - struct ConfigXXX : todo lo ajustable (parametros del chip, calibracion, ejes)
//   - config()         : acceso a esa configuracion (modificar ANTES de begin())
//   - begin(pines)     : configura el chip por I2C (false si no responde; se puede reintentar)
//   - leer(out)        : lee, convierte a unidades fisicas, calibra y entrega en ejes de la PLACA
//   - iniciado(), errores() : estado y diagnostico
//
// Unidades de salida:
//   IMU:  acc en g, gyro en grados/s            (ejes de la placa)
//   MAG:  en las unidades de la calibracion      (por defecto microtesla), ejes de la placa
//   BARO: presion en Pa (filtrada EMA alpha=0.05), temperatura en grados C
//   TEMP: grados C
//
// Pipeline de cada lectura de 3 ejes:
//   dato del driver -> salida = escala*(x - offset) -> reordenar ejes/signos
//
// Requiere los componentes de esp-idf-lib: i2cdev, bmi160, bmp280, qmc5883l, lm75.
// Solo UNA tarea debe usar el bus I2C.

#include <stdint.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/i2c.h"

extern "C" {
#include "i2cdev.h"
#include "bmi160.h"
#include "bmp280.h"
#include "qmc5883l.h"
#include "lm75.h"
}

namespace sensores {

// ======================================================================
//  Tipos comunes
// ======================================================================

struct PinesI2C {
    gpio_num_t sda  = GPIO_NUM_8;
    gpio_num_t scl  = GPIO_NUM_9;
    i2c_port_t port = I2C_NUM_0;
    uint32_t   freq = 400000;
};

// Para sensores de 3 ejes:  salida = escala * (entrada - offset)   (en ejes del SENSOR)
struct Calibracion {
    float offset[3] = {0.0f, 0.0f, 0.0f};
    float escala[3] = {1.0f, 1.0f, 1.0f};
};

// Reordena ejes sensor -> placa:  salida[i] = signo[i] * entrada[idx[i]]
// Identidad: idx = {0,1,2}, signo = {1,1,1}
struct Ejes {
    int   idx[3]   = {0, 1, 2};
    float signo[3] = {1.0f, 1.0f, 1.0f};
};

inline void calibrar(const float in[3], const Calibracion& c, const Ejes& e, float out[3]) {
    float t[3];
    for (int i = 0; i < 3; ++i) t[i] = c.escala[i] * (in[i] - c.offset[i]);
    for (int i = 0; i < 3; ++i) out[i] = e.signo[i] * t[e.idx[i]];
}

// Para sensores de un solo valor (presion, temperatura): salida = escala * (entrada - offset)
struct Calibracion1D {
    float offset = 0.0f;
    float escala = 1.0f;
    float aplicar(float x) const { return escala * (x - offset); }
};

// ---- Lo que entregan los sensores ----
// t_us = instante (esp_timer, microsegundos) en que se pidio la lectura
struct LecturaIMU {
    int64_t t_us    = 0;
    float   gyro[3] = {0, 0, 0};   // grados/s, ejes de la placa
    float   acc[3]  = {0, 0, 0};   // g, ejes de la placa
};

struct LecturaMag {
    int64_t t_us   = 0;
    char    chip   = 'Q';          // siempre QMC5883L
    int32_t raw[3] = {0, 0, 0};    // cuentas crudas del chip
    float   mag[3] = {0, 0, 0};    // calibrado, ejes de la placa
};

struct LecturaBaro {
    int64_t t_us       = 0;
    float   presion_pa = 0;
    float   temp_c     = 0;
};

struct LecturaTemp {
    int64_t t_us   = 0;
    float   temp_c = 0;
};

// ======================================================================
//  BMI160 (acelerometro + giroscopio)
// ======================================================================

// Configuracion por defecto = la de tu LecturaTodosLosSensores (4 g, 500 deg/s, 400 Hz)
inline bmi160_conf_t conf_bmi_defecto() {
    bmi160_conf_t c = {};
    c.accRange = BMI160_ACC_RANGE_4G;
    c.accOdr   = BMI160_ACC_ODR_400HZ;
    c.accMode  = BMI160_PMU_ACC_NORMAL;
    c.accAvg   = BMI160_ACC_LP_AVG_1;
    c.accUs    = BMI160_ACC_US_OFF;
    c.gyrRange = BMI160_GYR_RANGE_500DPS;
    c.gyrOdr   = BMI160_GYR_ODR_400HZ;
    c.gyrMode  = BMI160_PMU_GYR_NORMAL;
    return c;
}

struct ConfigIMU {
    uint8_t       addr = BMI160_I2C_ADDRESS_VDD;
    bmi160_conf_t conf = conf_bmi_defecto();   // rangos y frecuencias del chip

    Calibracion cal_acc;     // offset en g, escala adimensional
    Calibracion cal_gyro;    // offset en deg/s (el EKF ya estima el sesgo)

    // Ejes sensor -> placa: x_p = y_s, y_p = -x_s, z_p = z_s
    Ejes ejes = { {1, 0, 2}, {1.0f, -1.0f, 1.0f} };
};

class SensorIMU {
public:
    explicit SensorIMU(const ConfigIMU& c = ConfigIMU()) : cfg_(c) {}

    ConfigIMU& config() { return cfg_; }   // modificar ANTES de begin()

    bool begin(const PinesI2C& p) {
        if (!desc_ok_) {
            if (bmi160_init(&dev_, cfg_.addr, p.port, p.sda, p.scl) != ESP_OK) return false;
            dev_.i2c_dev.cfg.master.clk_speed = p.freq;
            desc_ok_ = true;
        }
        if (bmi160_start(&dev_, &cfg_.conf) != ESP_OK) return false;
        vTaskDelay(pdMS_TO_TICKS(50));
        iniciado_ = true;
        return true;
    }

    bool leer(LecturaIMU& out) {
        const int64_t t0 = esp_timer_get_time();
        bmi160_result_t r = {};
        if (bmi160_read_data(&dev_, &r) != ESP_OK) { errores_++; return false; }

        // El driver ya entrega g y grados/s en ejes del sensor
        const float g[3] = {r.gyroX, r.gyroY, r.gyroZ};
        const float a[3] = {r.accX,  r.accY,  r.accZ};
        calibrar(g, cfg_.cal_gyro, cfg_.ejes, out.gyro);
        calibrar(a, cfg_.cal_acc,  cfg_.ejes, out.acc);
        out.t_us = t0;
        return true;
    }

    bool     iniciado() const { return iniciado_; }
    uint32_t errores()  const { return errores_; }

private:
    ConfigIMU cfg_;
    bmi160_t  dev_ = {};
    bool      desc_ok_  = false;   // el descriptor I2C se crea una sola vez
    bool      iniciado_ = false;
    uint32_t  errores_  = 0;
};

// ======================================================================
//  QMC5883L (magnetometro del GY-273)
// ======================================================================

// Tipos de la libreria (se obtienen de sus propias constantes)
using QmcODR   = decltype(QMC5883L_DR_200);
using QmcOSR   = decltype(QMC5883L_OSR_512);
using QmcRango = decltype(QMC5883L_RNG_2);

struct ConfigMag {
    uint8_t  addr  = QMC5883L_I2C_ADDR_DEF;
    QmcODR   odr   = QMC5883L_DR_200;
    QmcOSR   osr   = QMC5883L_OSR_512;
    QmcRango rango = QMC5883L_RNG_2;

    // El driver entrega miligauss (mG). Este factor lo lleva a las unidades de tu calibracion:
    //   0.1 = microtesla (1 mG = 0.1 uT)   <- las unidades de OFFSET/ESCALA de abajo
    //   0.001 = gauss,  1.0 = miligauss
    float unidades_por_mG = 0.1f;

    // Hierro duro (offset) y blando (escala), en los ejes del chip y en esas unidades
    Calibracion cal = { {20.490f, -2.924f, -0.300f}, {1.109050f, 0.822894f, 1.132369f} };

    // Eje del chip = eje de la placa (identidad)
    Ejes ejes = { {0, 1, 2}, {1.0f, 1.0f, 1.0f} };
};

class SensorMag {
public:
    explicit SensorMag(const ConfigMag& c = ConfigMag()) : cfg_(c) {}

    ConfigMag& config() { return cfg_; }   // modificar ANTES de begin()

    bool begin(const PinesI2C& p) {
        if (!desc_ok_) {
            if (qmc5883l_init_desc(&dev_, cfg_.addr, p.port, p.sda, p.scl) != ESP_OK) return false;
            dev_.i2c_dev.cfg.master.clk_speed = p.freq;
            desc_ok_ = true;
        }
        if (qmc5883l_set_config(&dev_, cfg_.odr, cfg_.osr, cfg_.rango) != ESP_OK) return false;
        if (qmc5883l_set_mode(&dev_, QMC5883L_MODE_CONTINUOUS) != ESP_OK) return false;
        iniciado_ = true;
        return true;
    }

    bool leer(LecturaMag& out) {
        const int64_t t0 = esp_timer_get_time();
        qmc5883l_raw_data_t raw = {};
        qmc5883l_data_t     mg  = {};
        if (qmc5883l_get_raw_data(&dev_, &raw) != ESP_OK ||
            qmc5883l_raw_to_mg(&dev_, &raw, &mg) != ESP_OK) {
            errores_++;
            return false;
        }
        out.chip   = 'Q';
        out.raw[0] = raw.x; out.raw[1] = raw.y; out.raw[2] = raw.z;

        const float k = cfg_.unidades_por_mG;
        const float u[3] = {mg.x * k, mg.y * k, mg.z * k};
        calibrar(u, cfg_.cal, cfg_.ejes, out.mag);
        out.t_us = t0;
        return true;
    }

    bool        iniciado() const { return iniciado_; }
    uint32_t    errores()  const { return errores_; }
    const char* nombre()   const { return iniciado_ ? "QMC5883L" : "NO DETECTADO"; }

private:
    ConfigMag   cfg_;
    qmc5883l_t  dev_ = {};
    bool        desc_ok_  = false;
    bool        iniciado_ = false;
    uint32_t    errores_  = 0;
};

// ======================================================================
//  BMP280 (barometro: presion + temperatura)
// ======================================================================

// Configuracion por defecto = la de tu LecturaTodosLosSensores:
//   modo normal sin pausa, presion x8, temperatura x2, filtro IIR 2 (~40 Hz internos)
struct ConfigBaro {
    uint8_t         addr = BMP280_I2C_ADDRESS_0;
    bmp280_params_t params;
    Calibracion1D   cal_presion;   // offset en Pa
    Calibracion1D   cal_temp;      // offset en grados C

    ConfigBaro() {
        bmp280_init_default_params(&params);
        params.mode                     = BMP280_MODE_NORMAL;
        params.standby                  = BMP280_STANDBY_05;
        params.oversampling_pressure    = BMP280_HIGH_RES;     // x8
        params.oversampling_temperature = BMP280_LOW_POWER;    // x2
        params.filter                   = BMP280_FILTER_2;
    }
};

class SensorBaro {
public:
    explicit SensorBaro(const ConfigBaro& c = ConfigBaro()) : cfg_(c) {}

    ConfigBaro& config() { return cfg_; }   // modificar ANTES de begin()

    bool begin(const PinesI2C& p) {
        if (!desc_ok_) {
            if (bmp280_init_desc(&dev_, cfg_.addr, p.port, p.sda, p.scl) != ESP_OK) return false;
            dev_.i2c_dev.cfg.master.clk_speed = p.freq;
            desc_ok_ = true;
        }
        if (bmp280_init(&dev_, &cfg_.params) != ESP_OK) return false;
        p_filt_inicializado_ = false;
        iniciado_ = true;
        return true;
    }

    bool leer(LecturaBaro& out) {
        constexpr int filtroSi = 0;  // 1 = usar filtro, 0 = sin filtro

        const int64_t t0 = esp_timer_get_time();
        float t = 0, p = 0;
        if (bmp280_read_float(&dev_, &t, &p, nullptr) != ESP_OK) { errores_++; return false; }

        const float p_cal = cfg_.cal_presion.aplicar(p);

        if constexpr (filtroSi == 1) {
            const float alpha = 0.25f;
            if (!p_filt_inicializado_) {
                p_filt_ = p_cal;
                p_filt_inicializado_ = true;
            } else {
                p_filt_ = alpha * p_cal + (1.0f - alpha) * p_filt_;
            }
            out.presion_pa = p_filt_;
        } else {
            out.presion_pa = p_cal;
        }

        out.temp_c = cfg_.cal_temp.aplicar(t);
        out.t_us   = t0;
        return true;
    }

    bool     iniciado() const { return iniciado_; }
    uint32_t errores()  const { return errores_; }

private:
    ConfigBaro cfg_;
    bmp280_t   dev_ = {};
    bool       desc_ok_             = false;
    bool       iniciado_            = false;
    uint32_t   errores_             = 0;
    float      p_filt_              = 0.0f;
    bool       p_filt_inicializado_ = false;
};

// ======================================================================
//  LM75A (temperatura externa)
// ======================================================================

struct ConfigTemp {
    uint8_t       addr = LM75_I2C_ADDRESS_DEFAULT;
    lm75_config_t conf;
    Calibracion1D cal;             // offset en grados C

    ConfigTemp() {
        conf = {};
        conf.mode           = LM75_MODE_NORMAL;
        conf.os_pol         = LM75_OSP_LOW;
        conf.os_mode        = LM75_OS_MODE_COMP;
        conf.os_fault_queue = LM75_FAULT_QUEUE1;
    }
};

class SensorTemp {
public:
    explicit SensorTemp(const ConfigTemp& c = ConfigTemp()) : cfg_(c) {}

    ConfigTemp& config() { return cfg_; }   // modificar ANTES de begin()

    bool begin(const PinesI2C& p) {
        if (!desc_ok_) {
            if (lm75_init_desc(&dev_, cfg_.addr, p.port, p.sda, p.scl) != ESP_OK) return false;
            dev_.cfg.master.clk_speed = p.freq;
            desc_ok_ = true;
        }
        if (lm75_init(&dev_, cfg_.conf) != ESP_OK) return false;
        iniciado_ = true;
        return true;
    }

    bool leer(LecturaTemp& out) {
        const int64_t t0 = esp_timer_get_time();
        float t = 0;
        if (lm75_read_temperature(&dev_, &t) != ESP_OK) { errores_++; return false; }
        out.temp_c = cfg_.cal.aplicar(t);
        out.t_us   = t0;
        return true;
    }

    bool     iniciado() const { return iniciado_; }
    uint32_t errores()  const { return errores_; }

private:
    ConfigTemp cfg_;
    i2c_dev_t  dev_ = {};
    bool       desc_ok_  = false;
    bool       iniciado_ = false;
    uint32_t   errores_  = 0;
};

}  // namespace sensores