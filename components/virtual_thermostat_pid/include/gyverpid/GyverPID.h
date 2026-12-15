#ifndef GYVERPID_H_ESPIDF
#define GYVERPID_H_ESPIDF

/* GyverPID — адаптация под ESP-IDF (SensorHub).
   Исходник: https://github.com/GyverLibs/GyverPID/blob/main/src/GyverPID.h
   Изменения: убрана зависимость от Arduino.h, millis() берётся из esp_timer_get_time(),
   constrain заменён на std::clamp. Дефайны PID_INTEGRAL_WINDOW / PID_OPTIMIZED_I не используются. */

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "esp_timer.h"

#if defined(PID_INTEGER)  // расчёты с целыми числами
typedef int16_t pidtype;
#else  // расчёты с float числами
typedef float pidtype;
#endif

#define NORMAL 0
#define REVERSE 1
#define ON_ERROR 0
#define ON_RATE 1

static inline unsigned long gyverpid_millis() {
    return static_cast<unsigned long>(esp_timer_get_time() / 1000ULL);
}

class GyverPID {
   public:
    GyverPID() {}

    GyverPID(float new_kp, float new_ki, float new_kd, uint32_t new_dt = 1000) {
        setDt(new_dt);
        Kp = new_kp;
        Ki = new_ki;
        Kd = new_kd;
        prevInput = 0;
        integral = 0;
        output = 0;
    }

    void setDirection(bool direction) {
        _direction = direction;
    }

    void setMode(bool mode) {
        _mode = mode;
    }

    void setLimits(int16_t min_output, int16_t max_output) {
        _minOut = min_output;
        _maxOut = max_output;
    }

    void setDt(uint32_t new_dt) {
        _dt_s = static_cast<float>(new_dt) / 1000.0f;
        _dt = new_dt;
    }

    pidtype setpoint = 0;
    pidtype input = 0;
    pidtype output = 0;
    float Kp = 0.0f;
    float Ki = 0.0f;
    float Kd = 0.0f;
    float integral = 0.0f;

    pidtype getResult() {
        pidtype error = setpoint - input;
        pidtype delta_input = prevInput - input;
        prevInput = input;
        if (_direction) {
            error = -error;
            delta_input = -delta_input;
        }
        output = _mode ? 0 : static_cast<pidtype>(error * Kp);
        output += static_cast<pidtype>(delta_input * Kd / _dt_s);

        integral += error * Ki * _dt_s;

        if (_mode) integral += delta_input * Kp;
        integral = std::clamp(integral, static_cast<float>(_minOut), static_cast<float>(_maxOut));
        output += integral;
        output = std::clamp(output, static_cast<pidtype>(_minOut), static_cast<pidtype>(_maxOut));
        return output;
    }

    pidtype getResultTimer() {
        if (gyverpid_millis() - pidTimer >= _dt) {
            pidTimer = gyverpid_millis();
            getResult();
        }
        return output;
    }

    pidtype getResultNow() {
        setDt(gyverpid_millis() - pidTimer);
        pidTimer = gyverpid_millis();
        return getResult();
    }

   private:
    uint32_t _dt = 1000;
    float _dt_s = 1.0f;
    bool _mode = false, _direction = false;
    int16_t _minOut = 0, _maxOut = 100;
    pidtype prevInput = 0;
    uint32_t pidTimer = 0;
};

#endif
