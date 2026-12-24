#pragma once

#include <IRule.h>
#include <vector>
#include "RuleSetup.h"

class ParameterRegistry;
class BoilerController;
class ICommandDispatcher;

class BoilerControlRule final : public IRule {
    private:
        static constexpr float IDLE_TEMP = static_cast<float>(InternalCommandID::CMD_BOILER_OFF);

        // Re-issue the MCP41010 setting at least this often even when the emulated
        // temperature has not changed.  The digital pot keeps its wiper position in a
        // volatile register: a supply glitch can reset it to mid-scale (~5 kΩ ≈ 45 °C),
        // which the boiler reads as a real heat demand and fires on.  A periodic
        // unconditional write bounds how long such a stale setting can survive.
        static constexpr uint32_t MCP_REFRESH_INTERVAL_MS = 5000;

        // While a heat demand is active the boiler's emulated NTC sensor is driven to
        // (top-probe reading - heat offset), so the boiler always sees a deficit and keeps
        // firing (modulating with the tank temperature). The offset is the configurable
        // BoilerControl parameter (register 250, default 10 °C). With no demand the sensor
        // is driven to IDLE_TEMP (off).

        BoilerController& _boilerController;
        const ParameterRegistry& _registry;

        struct BoilerTempRequest {
            uint16_t ruleId;
            uint8_t temperature;
            bool operator==(uint16_t id) const { return ruleId == id; }
        };

        std::vector<BoilerTempRequest> _activeRequests;
        float _targetTemperature;
        float _currentOutputTemperature;

        uint32_t _lastSensorUpdate;
        uint32_t _heatingStartTime;
        uint32_t _lastMcpWrite;

        float _lastMeasuredTemp;
        float _tempAtStartOfHeating;

        // Progress value published together with the idle snapshot when the rule stops:
        // 0 = normal stop (cancel / disable / completed), negative = safety stop, which the
        // engine turns into the 0xFFFF "safety" code (CMD_BOILER_PROGRESS).
        int _stopProgressCode;

        // True once a valid top-probe reading has arrived.  Until then the emulated boiler sensor
        // is held at the idle sentinel instead of `0 °C − heat offset`, which would otherwise ask
        // the boiler for maximum heat for the first seconds after a boot or a re-trigger.
        bool _hasSensorData;

        void calculateTarget();
        void stop(ICommandDispatcher& dispatcher, const char* reason);

        bool hasHeatDemand() const { return !_activeRequests.empty(); }

    public:
        explicit BoilerControlRule(BoilerController& boilerController, const ParameterRegistry& registry) noexcept;

        BoilerControlRule(const BoilerControlRule&) = delete;
        BoilerControlRule(BoilerControlRule&&) = delete;
        BoilerControlRule& operator=(const BoilerControlRule&) = delete;
        BoilerControlRule& operator=(BoilerControlRule&&) = delete;

        const char* getName() const override { return "BoilerControl"; }
        uint16_t getId() const override { return 1 << 6; }

        void onInit (ICommandDispatcher& dispatcher) override;
        void processCommand(const Command& cmd, ICommandDispatcher& dispatcher) override;
        void onTimer(ICommandDispatcher& dispatcher) override;
        void onStop(ICommandDispatcher& dispatcher) override;
};
