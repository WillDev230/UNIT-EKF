#pragma once

// Filtro de Kalman extendido generico (n estados, m observaciones) con esp-dsp.
//
// Cambios respecto a la version original (marcados con [cambio]):
//   1. Dimensiones corregidas en las llamadas a dspm_mult_f32 (A[m][n] * B[n][k] = C[m][k]).
//   2. Gancho opcional setAjusteInnovacion(): modifica la innovacion antes de usarla
//      (p. ej. envolver angulos a +-180).
//   3. Acceso a la ultima innovacion: innovacion().
//   4. Mascara de mediciones: setMedicionActiva(i, false) pone en cero la fila i de H
//      (y su innovacion) SOLO en esa actualizacion, es decir, esa medicion no corrige nada.
//   5. Covarianza con la FORMA DE JOSEPH: P = (I-KH) P (I-KH)^T + K R K^T, y se simetriza.
//      Es mas robusta en float que P = (I-KH) P.
//   6. Accesores K() (ganancia, en cero si no hubo correccion) y Zpred() (h(x) del estado predicho).
//
// Uso tipico en un paso:
//   cargar F y Q  ->  predecir()  ->  cargar H (en el estado predicho), Z y mascara  ->  actualizar()

#include <cmath>
#include "esp_dsp.h"
#include "esp_err.h"
#include "esp_heap_caps.h"

class ExtendedKalmanFilter {
public:
    using FuncionEstado = void (*)(const float* x, float* x_next, void* ctx);
    using FuncionObservacion = void (*)(const float* x, float* z_pred, void* ctx);
    using FuncionInnovacion = void (*)(float* innov, int m, void* ctx);

    static constexpr int MAX_M = 16;   // maximo de mediciones (tamano de la mascara)

    ExtendedKalmanFilter() = default;

    ExtendedKalmanFilter(int n_estados, int m_observaciones) {
        init(n_estados, m_observaciones);
    }

    ~ExtendedKalmanFilter() {
        liberar();
    }

    ExtendedKalmanFilter(const ExtendedKalmanFilter&) = delete;
    ExtendedKalmanFilter& operator=(const ExtendedKalmanFilter&) = delete;

    esp_err_t init(int n_estados, int m_observaciones) {
        if (n_estados <= 0 || m_observaciones <= 0 || m_observaciones > MAX_M) {
            return ESP_ERR_INVALID_ARG;
        }
        liberar();

        n_ = n_estados;
        m_ = m_observaciones;
        activarTodas();   // por defecto todas las mediciones cuentan

        // Estado y observacion
        X_ = allocAligned(n_);
        Z_ = allocAligned(m_);

        // Covarianzas y Jacobianos principales
        P_ = allocAligned(n_ * n_);
        Q_ = allocAligned(n_ * n_);
        R_ = allocAligned(m_ * m_);
        F_ = allocAligned(n_ * n_);
        H_ = allocAligned(m_ * n_);

        // Buferes temporales preasignados (cero alloc en tiempo real)
        H_eff_  = allocAligned(m_ * n_);   // H con las filas inactivas en cero
        X_pred_ = allocAligned(n_);
        Z_pred_ = allocAligned(m_);
        innov_  = allocAligned(m_);
        P_temp_ = allocAligned(n_ * n_);
        FPFt_   = allocAligned(n_ * n_);
        Ft_     = allocAligned(n_ * n_);
        Ht_     = allocAligned(n_ * m_);
        PHt_    = allocAligned(n_ * m_);
        HP_     = allocAligned(m_ * n_);
        S_      = allocAligned(m_ * m_);
        S_inv_  = allocAligned(m_ * m_);
        K_      = allocAligned(n_ * m_);
        KH_     = allocAligned(n_ * n_);
        IKH_    = allocAligned(n_ * n_);
        P_new_  = allocAligned(n_ * n_);
        dx_     = allocAligned(n_);
        IKHt_   = allocAligned(n_ * n_);   // [cambio] forma de Joseph
        KR_     = allocAligned(n_ * m_);   // [cambio]
        Kt_     = allocAligned(m_ * n_);   // [cambio]
        KRKt_   = allocAligned(n_ * n_);   // [cambio]

        if (!X_ || !Z_ || !P_ || !Q_ || !R_ || !F_ || !H_ || !H_eff_ ||
            !X_pred_ || !Z_pred_ || !innov_ || !P_temp_ || !FPFt_ ||
            !Ft_ || !Ht_ || !PHt_ || !HP_ || !S_ || !S_inv_ ||
            !K_ || !KH_ || !IKH_ || !P_new_ || !dx_ ||
            !IKHt_ || !KR_ || !Kt_ || !KRKt_) {
            liberar();
            return ESP_ERR_NO_MEM;
        }
        return ESP_OK;
    }

    void setFunciones(FuncionEstado f, FuncionObservacion h, void* ctx = nullptr) {
        f_ = f;
        h_ = h;
        ctx_ = ctx;
    }

    // Opcional: se llama con la innovacion (Z - h(X)) antes de calcular la correccion.
    void setAjusteInnovacion(FuncionInnovacion ajuste) {
        ajuste_ = ajuste;
    }

    // ---------------- Mascara de mediciones ----------------
    // Activa/desactiva la medicion i para las SIGUIENTES llamadas a actualizar().
    // Desactivada = fila i de H en cero e innovacion i en cero (no corrige el estado).
    void setMedicionActiva(int i, bool activa) {
        if (i >= 0 && i < m_) activa_[i] = activa;
    }
    void activarTodas() {
        for (int i = 0; i < MAX_M; ++i) activa_[i] = true;
    }
    bool medicionActiva(int i) const { return (i >= 0 && i < m_) ? activa_[i] : false; }

    // 1) Etapa de prediccion: X = f(X), P = F * P * F^T + Q
    //    F_ y Q_ deben estar cargados ANTES de llamar (F evaluada en la estimacion anterior).
    esp_err_t predecir() {
        if (!f_) {
            return ESP_ERR_INVALID_STATE;
        }
        if (n_ <= 0) {
            return ESP_ERR_INVALID_ARG;
        }

        // X_pred_ = f(X_)
        f_(X_, X_pred_, ctx_);

        // Copiar X_pred_ a X_ y calcular F^T (n x n)
        for (int i = 0; i < n_; ++i) {
            X_[i] = X_pred_[i];
            for (int j = 0; j < n_; ++j) {
                Ft_[j * n_ + i] = F_[i * n_ + j];
            }
        }

        // P_temp_ = F_ * P_  (n x n)
        esp_err_t err = dspm_mult_f32(F_, P_, P_temp_, n_, n_, n_);
        if (err != ESP_OK) return err;

        // FPFt_ = P_temp_ * Ft_  (n x n)
        err = dspm_mult_f32(P_temp_, Ft_, FPFt_, n_, n_, n_);
        if (err != ESP_OK) return err;

        // P_ = FPFt_ + Q_
        for (int i = 0; i < n_ * n_; ++i) {
            P_[i] = FPFt_[i] + Q_[i];
        }

        return ESP_OK;
    }

    // 2) Etapa de actualizacion con la observacion actual Z_ (H_ y la mascara cargadas antes).
    //    Si H depende del estado, calcularla DESPUES de predecir() (X() ya es el estado predicho).
    esp_err_t actualizar() {
        if (!h_) {
            return ESP_ERR_INVALID_STATE;
        }
        if (n_ <= 0 || m_ <= 0) {
            return ESP_ERR_INVALID_ARG;
        }

        // H efectiva: copia de H_ con las filas inactivas en cero
        int n_activas = 0;
        for (int i = 0; i < m_; ++i) {
            if (activa_[i]) ++n_activas;
            for (int j = 0; j < n_; ++j) {
                H_eff_[i * n_ + j] = activa_[i] ? H_[i * n_ + j] : 0.0f;
            }
        }

        // Z_pred_ = h(X_) e innovacion innov_ = Z_ - Z_pred_ (m x 1)
        h_(X_, Z_pred_, ctx_);
        for (int i = 0; i < m_; ++i) {
            innov_[i] = Z_[i] - Z_pred_[i];
        }
        if (ajuste_) ajuste_(innov_, m_, ctx_);

        // innovacion en cero para las mediciones que no llegaron
        for (int i = 0; i < m_; ++i) {
            if (!activa_[i]) innov_[i] = 0.0f;
        }

        // sin ninguna medicion no hay nada que corregir: solo queda la prediccion
        if (n_activas == 0)
        {
            for (int i = 0; i < n_ * m_; ++i) K_[i] = 0.0f;   // sin correccion: ganancia cero
            return ESP_OK;
        }

        // H^T (n x m)
        for (int i = 0; i < m_; ++i) {
            for (int j = 0; j < n_; ++j) {
                Ht_[j * m_ + i] = H_eff_[i * n_ + j];
            }
        }

        // HP_ = H_eff_ (m x n) * P_ (n x n) = (m x n)
        esp_err_t err = dspm_mult_f32(H_eff_, P_, HP_, m_, n_, n_);
        if (err != ESP_OK) return err;

        // S_ = HP_ (m x n) * Ht_ (n x m) + R_ = (m x m)
        err = dspm_mult_f32(HP_, Ht_, S_, m_, n_, m_);
        if (err != ESP_OK) return err;

        for (int i = 0; i < m_ * m_; ++i) {
            S_[i] += R_[i];
        }

        // S_inv_ = S_^(-1) (m x m)
        if (!invertirMatriz(S_, S_inv_, m_)) {
            return ESP_FAIL; // Matriz S singular o mal condicionada
        }

        // PHt_ = P_ (n x n) * Ht_ (n x m) = (n x m)
        err = dspm_mult_f32(P_, Ht_, PHt_, n_, n_, m_);
        if (err != ESP_OK) return err;

        // K_ = PHt_ (n x m) * S_inv_ (m x m) = (n x m)
        err = dspm_mult_f32(PHt_, S_inv_, K_, n_, m_, m_);
        if (err != ESP_OK) return err;

        // dx_ = K_ (n x m) * innov_ (m x 1) = (n x 1)
        err = dspm_mult_f32(K_, innov_, dx_, n_, m_, 1);
        if (err != ESP_OK) return err;

        for (int i = 0; i < n_; ++i) {
            X_[i] += dx_[i];
        }

        // ---------- [cambio] Covarianza en forma de Joseph ----------
        // P = (I - K H) P (I - K H)^T + K R K^T

        // KH_ = K_ (n x m) * H_eff_ (m x n) = (n x n)
        err = dspm_mult_f32(K_, H_eff_, KH_, n_, m_, n_);
        if (err != ESP_OK) return err;

        // IKH_ = I - KH_  y su transpuesta IKHt_
        for (int i = 0; i < n_; ++i) {
            for (int j = 0; j < n_; ++j) {
                IKH_[i * n_ + j] = ((i == j) ? 1.0f : 0.0f) - KH_[i * n_ + j];
            }
        }
        for (int i = 0; i < n_; ++i) {
            for (int j = 0; j < n_; ++j) {
                IKHt_[j * n_ + i] = IKH_[i * n_ + j];
            }
        }

        // P_new_ = IKH_ * P_ ;  P_temp_ = P_new_ * IKH_^T      (n x n)
        err = dspm_mult_f32(IKH_, P_, P_new_, n_, n_, n_);
        if (err != ESP_OK) return err;
        err = dspm_mult_f32(P_new_, IKHt_, P_temp_, n_, n_, n_);
        if (err != ESP_OK) return err;

        // KR_ = K_ (n x m) * R_ (m x m) ;  Kt_ = K^T (m x n) ;  KRKt_ = KR_ * Kt_ (n x n)
        err = dspm_mult_f32(K_, R_, KR_, n_, m_, m_);
        if (err != ESP_OK) return err;
        for (int i = 0; i < n_; ++i) {
            for (int j = 0; j < m_; ++j) {
                Kt_[j * n_ + i] = K_[i * m_ + j];
            }
        }
        err = dspm_mult_f32(KR_, Kt_, KRKt_, n_, m_, n_);
        if (err != ESP_OK) return err;

        // P_ = P_temp_ + KRKt_, simetrizada: 0.5 * (A + A^T)
        for (int i = 0; i < n_; ++i) {
            for (int j = 0; j < n_; ++j) {
                const float a = P_temp_[i * n_ + j] + KRKt_[i * n_ + j];
                const float b = P_temp_[j * n_ + i] + KRKt_[j * n_ + i];
                P_[i * n_ + j] = 0.5f * (a + b);
            }
        }

        return ESP_OK;
    }

    // 3) Ciclo completo: predice y luego actualiza con Z_
    esp_err_t paso() {
        esp_err_t err = predecir();
        if (err != ESP_OK) {
            return err;
        }
        return actualizar();
    }

    float* X() { return X_; }
    float* Z() { return Z_; }
    float* P() { return P_; }
    float* Q() { return Q_; }
    float* R() { return R_; }
    float* F() { return F_; }
    float* H() { return H_; }   // H "completa"; la mascara se aplica dentro de actualizar()
    const float* innovacion() const { return innov_; }
    const float* K() const { return K_; }           // ganancia de Kalman (n x m)
    const float* Zpred() const { return Z_pred_; }  // h(X) evaluada en el estado predicho (m x 1)

    int numEstados() const { return n_; }
    int numObservaciones() const { return m_; }

private:
    static float* allocAligned(int count) {
        size_t bytes = ((static_cast<size_t>(count) * sizeof(float) + 15U) / 16U) * 16U;
        float* ptr = static_cast<float*>(
            heap_caps_aligned_alloc(16, bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)
        );
        if (ptr) {
            for (int i = 0; i < count; ++i) {
                ptr[i] = 0.0f;
            }
        }
        return ptr;
    }

    // Gauss-Jordan con pivoteo parcial para matrices pequenas/medianas (m x m)
    static bool invertirMatriz(const float* src, float* dst, int dim) {
        if (dim == 1) {
            if (fabsf(src[0]) < 1e-12f) return false;
            dst[0] = 1.0f / src[0];
            return true;
        }

        // Arreglo auxiliar local en pila para dimensiones pequenas (hasta 16x16)
        constexpr int MAX_DIM = 16;
        if (dim > MAX_DIM) return false;

        float aug[MAX_DIM][2 * MAX_DIM];
        for (int i = 0; i < dim; ++i) {
            for (int j = 0; j < dim; ++j) {
                aug[i][j] = src[i * dim + j];
                aug[i][j + dim] = (i == j) ? 1.0f : 0.0f;
            }
        }

        for (int col = 0; col < dim; ++col) {
            int piv = col;
            float max_val = fabsf(aug[col][col]);
            for (int row = col + 1; row < dim; ++row) {
                float v = fabsf(aug[row][col]);
                if (v > max_val) {
                    max_val = v;
                    piv = row;
                }
            }
            if (max_val < 1e-12f) return false;

            if (piv != col) {
                for (int k = 0; k < 2 * dim; ++k) {
                    float tmp = aug[col][k];
                    aug[col][k] = aug[piv][k];
                    aug[piv][k] = tmp;
                }
            }

            float diag = aug[col][col];
            for (int k = 0; k < 2 * dim; ++k) {
                aug[col][k] /= diag;
            }

            for (int row = 0; row < dim; ++row) {
                if (row != col) {
                    float factor = aug[row][col];
                    for (int k = 0; k < 2 * dim; ++k) {
                        aug[row][k] -= factor * aug[col][k];
                    }
                }
            }
        }

        for (int i = 0; i < dim; ++i) {
            for (int j = 0; j < dim; ++j) {
                dst[i * dim + j] = aug[i][j + dim];
            }
        }
        return true;
    }

    void liberar() {
        heap_caps_free(X_); X_ = nullptr;
        heap_caps_free(Z_); Z_ = nullptr;
        heap_caps_free(P_); P_ = nullptr;
        heap_caps_free(Q_); Q_ = nullptr;
        heap_caps_free(R_); R_ = nullptr;
        heap_caps_free(F_); F_ = nullptr;
        heap_caps_free(H_); H_ = nullptr;

        heap_caps_free(H_eff_);  H_eff_  = nullptr;
        heap_caps_free(X_pred_); X_pred_ = nullptr;
        heap_caps_free(Z_pred_); Z_pred_ = nullptr;
        heap_caps_free(innov_);  innov_  = nullptr;
        heap_caps_free(P_temp_); P_temp_ = nullptr;
        heap_caps_free(FPFt_);   FPFt_   = nullptr;
        heap_caps_free(Ft_);     Ft_     = nullptr;
        heap_caps_free(Ht_);     Ht_     = nullptr;
        heap_caps_free(PHt_);    PHt_    = nullptr;
        heap_caps_free(HP_);     HP_     = nullptr;
        heap_caps_free(S_);      S_      = nullptr;
        heap_caps_free(S_inv_);  S_inv_  = nullptr;
        heap_caps_free(K_);      K_      = nullptr;
        heap_caps_free(KH_);     KH_     = nullptr;
        heap_caps_free(IKH_);    IKH_    = nullptr;
        heap_caps_free(P_new_);  P_new_  = nullptr;
        heap_caps_free(dx_);     dx_     = nullptr;
        heap_caps_free(IKHt_);   IKHt_   = nullptr;
        heap_caps_free(KR_);     KR_     = nullptr;
        heap_caps_free(Kt_);     Kt_     = nullptr;
        heap_caps_free(KRKt_);   KRKt_   = nullptr;

        n_ = 0;
        m_ = 0;
    }

    int n_ = 0;
    int m_ = 0;

    float* X_ = nullptr; // n x 1
    float* Z_ = nullptr; // m x 1
    float* P_ = nullptr; // n x n
    float* Q_ = nullptr; // n x n
    float* R_ = nullptr; // m x m
    float* F_ = nullptr; // n x n
    float* H_ = nullptr; // m x n  (completa)

    float* H_eff_  = nullptr; // m x n  (H con filas inactivas en cero)
    float* X_pred_ = nullptr; // n x 1
    float* Z_pred_ = nullptr; // m x 1
    float* innov_  = nullptr; // m x 1
    float* P_temp_ = nullptr; // n x n
    float* FPFt_   = nullptr; // n x n
    float* Ft_     = nullptr; // n x n
    float* Ht_     = nullptr; // n x m
    float* PHt_    = nullptr; // n x m
    float* HP_     = nullptr; // m x n
    float* S_      = nullptr; // m x m
    float* S_inv_  = nullptr; // m x m
    float* K_      = nullptr; // n x m
    float* KH_     = nullptr; // n x n
    float* IKH_    = nullptr; // n x n
    float* P_new_  = nullptr; // n x n
    float* dx_     = nullptr; // n x 1
    float* IKHt_   = nullptr; // n x n   (Joseph)
    float* KR_     = nullptr; // n x m   (Joseph)
    float* Kt_     = nullptr; // m x n   (Joseph)
    float* KRKt_   = nullptr; // n x n   (Joseph)

    bool activa_[MAX_M];   // mascara: true = la medicion i llego en este paso

    FuncionEstado f_ = nullptr;
    FuncionObservacion h_ = nullptr;
    FuncionInnovacion ajuste_ = nullptr;
    void* ctx_ = nullptr;
};