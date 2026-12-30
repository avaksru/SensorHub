#ifndef LOCAL_AUTOMATION_H
#define LOCAL_AUTOMATION_H

#include "app_config.h"
#include "esp_err.h"
#include <cJSON.h>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

struct AutomationValue {
    enum Type { Null, Bool, Number, String } type = Null;
    bool b = false; double n = 0.0; std::string s;
    AutomationValue() = default;
    AutomationValue(bool v) : type(Bool), b(v) {}
    AutomationValue(double v) : type(Number), n(v) {}
    AutomationValue(int v) : type(Number), n(v) {}
    AutomationValue(const char *v) : type(String), s(v ? v : "") {}
    AutomationValue(const std::string &v) : type(String), s(v) {}
    bool isNull() const { return type == Null; }
    bool asBool() const { return type == Bool ? b : !s.empty(); }
    double asNumber() const;
    std::string asString() const;
    bool operator==(const AutomationValue &other) const;
    bool operator!=(const AutomationValue &other) const { return !(*this == other); }
};

struct AutomationStatement {
    enum Kind { Equals, Differs, Above, Below, Between, Outside, Changes, Updates, Value, Increase, Decrease } kind;
    AutomationValue value; bool hasValue = false;
};

struct AutomationTrigger {
    enum Type { Property, Mqtt, State, Time, Interval, Startup } type;
    std::string endpoint, topic, property, stateName, time;
    int interval = 0, offset = 0;
    bool intervalSeconds = false;
    AutomationStatement statement;
    std::string name;
    int hold = 0;
    bool force = false, startup = true, active = true;
    int64_t holdStartUs = 0;
    bool pending = false;
    AutomationValue lastValue;
};

struct AutomationCondition {
    enum Type { Property, Mqtt, State, Date, Time, Week, Pattern, AND, OR, NOT } type;
    std::string endpoint, topic, property, stateName, date, time, pattern;
    std::vector<int> days;
    AutomationStatement statement;
    bool active = true;
    std::vector<std::shared_ptr<AutomationCondition>> conditions;
};

struct AutomationAction {
    enum Type { Property, Mqtt, State, Delay, Lua, Thermostat, PID } type;
    std::string endpoint, property, topic, message, stateName, script;
    AutomationStatement statement;
    bool retain = false;
    std::string triggerName;
    bool active = true;
    /* Поля только для действия thermostat */
    bool thermostat_running_set = false;
    bool thermostat_running = false;
    bool thermostat_target_set = false;
    double thermostat_target = 0;
    bool thermostat_hysteresis_set = false;
    double thermostat_hysteresis = 0;
    bool thermostat_curve_set = false;
    double thermostat_curve = 0;
    bool thermostat_factor_set = false;
    double thermostat_factor = 0;

    /* Поля только для действия pid */
    bool pid_running_set = false;
    bool pid_running = false;
    bool pid_setpoint_set = false;
    double pid_setpoint = 0;
    bool pid_kp_set = false;
    double pid_kp = 0;
    bool pid_ki_set = false;
    double pid_ki = 0;
    bool pid_kd_set = false;
    double pid_kd = 0;
    bool pid_tuner_set = false;
    bool pid_tuner = false;
    bool pid_tuner_type_set = false;
    int pid_tuner_type = 0;
};

struct Automation {
    std::string uuid, name, note;
    enum Mode { Single, Restart, Queued, Parallel } mode = Single;
    bool active = true, log = false;
    int debounce = 0;
    int64_t lastTriggeredUs = 0;
    std::vector<std::shared_ptr<AutomationTrigger>> triggers;
    std::vector<std::shared_ptr<AutomationCondition>> conditions;
    std::vector<std::shared_ptr<AutomationAction>> actions;
};

class LocalAutomation {
public:
    using MqttPublishCb = std::function<void(const std::string &topic, const std::string &payload, bool retain)>;
    using MqttSubscribeCb = std::function<esp_err_t(const std::string &topic)>;
    using ControlCb = std::function<bool(const std::string &id, const std::string &property,
                                         const AutomationValue &value)>;
    using GetSensorCb = std::function<AutomationValue(const std::string &id)>;
    using ThermostatCb = std::function<bool(const std::string &id,
                                            bool running_set, bool running,
                                            bool target_set, float target,
                                            bool hysteresis_set, float hysteresis,
                                            bool curve_set, float curve,
                                            bool factor_set, float factor,
                                            bool pid_running_set, bool pid_running,
                                            bool pid_setpoint_set, float pid_setpoint,
                                            bool pid_kp_set, float pid_kp,
                                            bool pid_ki_set, float pid_ki,
                                            bool pid_kd_set, float pid_kd,
                                            bool pid_tuner_set, bool pid_tuner,
                                            bool pid_tuner_type_set, int pid_tuner_type)>;

    LocalAutomation();
    ~LocalAutomation();

    esp_err_t init(const std::string &hostname, const std::string &topicPrefix,
                   MqttPublishCb publish, MqttSubscribeCb subscribe,
                   ControlCb control, GetSensorCb getSensor,
                   ThermostatCb thermostat = nullptr);
    void setThermostatCb(ThermostatCb thermostat) { thermostat_ = thermostat; }
    esp_err_t load();
    esp_err_t save();
    esp_err_t clear();

    std::string getDatabaseJson() const;
    esp_err_t setDatabaseJson(const std::string &json);
    esp_err_t updateAutomation(const std::string &json);
    esp_err_t removeAutomation(const std::string &uuid);
    esp_err_t updateState(const std::string &name, const AutomationValue &value);
    esp_err_t removeState(const std::string &name);

    void onMqttMessage(const std::string &topic, const std::string &payload);
    void onMqttConnected();
    void onSensorUpdate(const std::string &sensorId, const std::string &property, const AutomationValue &value);
    void onMinuteTick(int hour, int minute);
    void onSecondTick(int hour, int minute, int second);
    void onStartup();

    // internal trigger dispatch
    void handleTriggerState(const std::string &name, const AutomationValue &value);
    void handleTriggerProperty(const std::string &endpoint, const std::string &property,
                               const AutomationValue &oldValue, const AutomationValue &newValue,
                               bool startup);
    void handleTriggerMqtt(const std::string &topic, const std::string &payload, bool startup,
                           const std::string &oldPayload = std::string());
    void handleTriggerTime(int hour, int minute);
    void handleTriggerInterval(int secondsSinceMidnight);

private:
    mutable std::recursive_mutex mtx_;
    std::vector<std::shared_ptr<Automation>> automations_;
    std::map<std::string, AutomationValue> states_;
    std::map<std::string, std::string> mqttCache_;
    std::map<std::string, AutomationValue> sensorCache_;

    std::string hostname_, topicPrefix_;
    MqttPublishCb publish_;
    MqttSubscribeCb subscribe_;
    ControlCb control_;
    GetSensorCb getSensor_;
    ThermostatCb thermostat_;
    bool initialized_ = false;

    std::shared_ptr<Automation> parseAutomation(cJSON *json) const;
    std::shared_ptr<AutomationTrigger> parseTrigger(cJSON *json) const;
    std::shared_ptr<AutomationCondition> parseCondition(cJSON *json) const;
    std::shared_ptr<AutomationAction> parseAction(cJSON *json) const;

    cJSON *serializeAutomation(const Automation &a) const;
    cJSON *serializeTrigger(const AutomationTrigger &t) const;
    cJSON *serializeCondition(const AutomationCondition &c) const;
    cJSON *serializeAction(const AutomationAction &a) const;

    bool evalStatement(const AutomationValue &value, const AutomationStatement &stmt,
                       const AutomationValue &oldValue = AutomationValue()) const;
    bool evalCondition(const AutomationCondition &cond) const;
    bool evalConditions(const std::vector<std::shared_ptr<AutomationCondition>> &list,
                        AutomationCondition::Type type) const;

    void runAutomation(const Automation &a, const AutomationTrigger *trigger,
                       const std::map<std::string, AutomationValue> &meta);
    void runActions(const std::vector<std::shared_ptr<AutomationAction>> &actions,
                    const std::map<std::string, AutomationValue> &meta,
                    const std::string &triggerName);
    AutomationValue parsePattern(const std::string &str,
                                 const std::map<std::string, AutomationValue> &meta) const;

    void publishStatus();
    void publishEvent(const std::string &name, const std::string &event);
    void subscribeMqttTriggers();

    std::string serviceTopic() const { return "automation/" + hostname_; }
    std::string mqttTopic(const std::string &sub) const { return topicPrefix_ + "/" + sub; }
};

AutomationValue cjsonToValue(cJSON *v);

#endif
