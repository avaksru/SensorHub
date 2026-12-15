#ifndef _PIDtuner2_h
#define _PIDtuner2_h
/*
    Автоматический калибровщик коэффициентов ПИД регулятора, метод Cohen-Coon https://pages.mtu.edu/~tbco/cm416/cctune.html
    Данный тюнер лучше настраивает коэффициенты для переходного процесса, например разогрев с одной температуры до другой
    Версия 1.0

    === Как это работает? ===
    1. Тюнер подаёт стартовый управляющий сигнал и ждёт стабилизации значения с датчика
    2. Тюнер запоминает минимальное значение и подаёт конечный сигнал, ждёт стабилизации
    3. Тюнер запоминает максимальное значение, снова подаёт начальный сигнал и ждёт стабилизации
    4. Тюнер снова подаёт конечный сигнал
    5. Зная полное время процесса, тюнер измеряет сигнал в определённых точках и по специальным формулам считает коэффициенты

    === Как пользоваться библиотекой? ===
    1. Инициализация и настройка
    PIDtuner2 tuner;
    tuner.setParameters(направление, начальный сигнал, конечный сигнал, период, точность, период итерации)

    1.1 Направление:
        - NORMAL: увеличение выходного сигнала увеличивает сигнал с датчика (например обогреватель, мотор)
        - REVERSE: увеличение выходного сигнала уменьшает сигнал с датчика (например холодильник, тормоз)
    1.2 Начальный сигнал: стартовый сигнал на управляющее устройство
    1.3 Конечный сигнал: конечный сигнал на управляющее устройство
    1.4 Период: период опроса в ожидании стабилизации
    1.5 Точность стабилизации: скорость изменения значения с датчика, ниже которой система будет считаться стабильной
    1.6 Период итерации: dt системы в мс, желательно должно совпадать с периодом ПИД регулятора

    2. Структура цикла
    Библиотека сделана универсальной для любого датчика и управляющего устройства, цикл тюнинга организуется вот так:
    // цикл
    tuner.setInput(значение с датчика);		// передаём текущее значение с датчика. ЖЕЛАТЕЛЬНО ФИЛЬТРОВАННОЕ
    tuner.compute();						// тут производятся вычисления по своему таймеру
    // tuner.getOutput(); // тут можно забрать новый управляющий сигнал
    analogWrite(pin, tuner.getOutput());	// например для ШИМ

    3. Отладка и получение значений
    3.1 Во время работы тюнера можно вызвать tuner.getState() - вернёт номер текущего этапа работы. На 7-ом этапе можно забирать коэффициенты
    3.2 Для наблюдения за тюнером через port->есть готовые методы:
        - tuner.debugText() выводит текстовые данные (смотри скриншот в папке docs библиотеки)
        - tuner.debugPlot() выводит данные для построения графика через плоттер Arduino IDE (смотри скриншот в папке docs библиотеки)
    3.3 Чтобы получить коэффициенты внутри программы (без port-> желательно задать условие
    if (tuner.getState() == 7) и при наступлении этого условия получить коэффициенты:

    tuner.getPI_p() - p для ПИ регулятора
    tuner.getPI_i() - i для ПИ регулятора

    tuner.getPID_p() - p для ПИД регулятора
    tuner.getPID_i() - i для ПИД регулятора
    tuner.getPID_d() - d для ПИД регулятора
*/

// ===========================================================================
#include "esp_timer.h"
#include <cmath>
#include <cstdint>
#include <algorithm>

#define NORMAL 0
#define REVERSE 1
namespace gyverpid {


static inline unsigned long tuner2_millis() {
    return static_cast<unsigned long>(esp_timer_get_time() / 1000ULL);
}

class PIDtuner2 {
public:
    void setParameters(bool newDirection, int newStart, int newEnd, unsigned long newWait, float newWindow, unsigned long newPeriod) {
        direction = newDirection;
        start = newStart;
        end = newEnd;
        wait = newWait;
        window = newWindow;
        period = newPeriod;
    }

    void setInput(float input) {
        thisValue = input;
    }

    void compute() {
        if (tuner2_millis() - tmr >= period) {
            tmr = tuner2_millis();
            switch (state) {
            case 0:		// старт
                output = (start);
                startTime = tuner2_millis();
                state = 1;
                debFlag = true;
                break;
            case 1:		// ловим плато
                if (tuner2_millis() - startTime > wait) {
                    startTime = tuner2_millis();
                    if (std::abs(thisValue - lastValue) < window) {
                        state = 2;
                        startValue = thisValue;
                        output = (end);
                    }
                    lastValue = thisValue;
                    debFlag = true;
                }
                break;
            case 2:		// ловим второе плато
                if (tuner2_millis() - startTime > wait) {
                    startTime = tuner2_millis();
                    if (std::abs(thisValue - lastValue) < window) {
                        state = 3;
                        endValue = thisValue;
                        B = std::abs(endValue - startValue);
                        output = (start);
                    }
                    lastValue = thisValue;
                    debFlag = true;
                }
                break;
            case 3:		// ждём остывания именно до начальной стартовой стабильной точки (startValue)
                if (std::abs(thisValue - startValue) < window) {
                  startTime = tuner2_millis(); // t0
                  state = 4;
                  output = (end);
                }

                lastValue = thisValue;
                debFlag = true;

                break;
            case 4:		// ловим t2
                if ( (!direction && thisValue >= (startValue + B / 2.0f)) ||
                        (direction && thisValue <= (startValue + B / 2.0f)) ) {
                    t2 = (tuner2_millis() - startTime) / 1000.0f;
                    state = 5;
                    debFlag = true;
                }
                break;
            case 5:		// ловим t3
                if ( (!direction && thisValue >= (startValue + B * 0.632f)) ||
                        (direction && thisValue <= (startValue + B * 0.632f)) ) {
                    state = 6;
                    debFlag = true;
                    t3 = (tuner2_millis() - startTime) / 1000.0f;
                }
                break;
            case 6:		// считаем
                float Kc, Ki, Kd, tauI, tauD;
                float t1 = (t2 - 0.693f * t3) / 0.307f;

                float tau = t3 - t1;
                float tauDEL = t1 - startTime/*(t0)*/ / 1000.0f;

                float K = B / std::abs(end - start);
                float r = tauDEL / tau;

                // PI рег
                Kc = (1 / (r * K)) * (0.9 + r / 12.0);
                tauI = tauDEL * ((30.0 + 3.0 * r) / (9.0 + 20.0 * r));
                Ki = Kc / tauI;
                PI_k[0] = Kc;
                PI_k[1] = Ki;

                // PID рег
                Kc = (1 / (r * K)) * (1.33 + r / 4.0);
                tauI = tauDEL * ((32.0 + 6.0 * r) / (13.0 + 8.0 * r));
                tauD = tauDEL * (4.0 / (11.0 + 2.0 * r));
                Ki = Kc / tauI;
                Kd = Kc * tauD;
                PID_k[0] = Kc;
                PID_k[1] = Ki;
                PID_k[2] = Kd;
                state = 7;		// конец
                debFlag = true;

                break;
            }
        }
    }

    float getPI_p() {return PI_k[0];}
    float getPI_i() {return PI_k[1];}
    float getPID_p() {return PID_k[0];}
    float getPID_i() {return PID_k[1];}
    float getPID_d() {return PID_k[2];}

    int getOutput() {
        return output;
    }

    uint8_t getState() {
        return state;
    }

    void reset() {
        state = 0;
    }

private:
    bool debFlag = false, direction = false;
    uint8_t state = 0;
    int start = 0, end = 0, output = 0;
    unsigned long wait = 0, period = 0;
    float window = 0.0f;
    uint32_t startTime = 0, tmr = 0, debTmr = 0;
    float thisValue = 0.0f, lastValue = 0.0f;
    float endValue = 0.0f;
    float startValue = 0.0f;
    float B = 0.0f;
    float t2 = 0.0f, t3 = 0.0f;
    float PI_k[2] = {0};
    float PID_k[3] = {0};
};

} // namespace gyverpid

#endif




