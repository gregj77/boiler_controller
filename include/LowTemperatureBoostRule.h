#pragma once    


#pragma once

#include <IRule.h>

class ParameterRegistry;

class LowTemperatureBoostRule final : public IRule {
    private:
        const ParameterRegistry& _registry;

        bool _isActive;
        float _currentTemperature;

    public:
        explicit LowTemperatureBoostRule(const ParameterRegistry& registry) noexcept;

        LowTemperatureBoostRule(const LowTemperatureBoostRule&) = delete;
        LowTemperatureBoostRule(LowTemperatureBoostRule&&) = delete;
        LowTemperatureBoostRule& operator=(const LowTemperatureBoostRule&) = delete;
        LowTemperatureBoostRule& operator=(LowTemperatureBoostRule&&) = delete;

        const char* getName() const override { return "LowTemperatureBoost"; }
        uint16_t getId() const override { return 16; }

        void processCommand(const Command& cmd, ICommandDispatcher& dispatcher) override;
        void onStop(ICommandDispatcher& dispatcher) override;
};