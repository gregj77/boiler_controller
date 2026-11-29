#pragma once

#include <IRule.h>

class ParameterRegistry;

class MinTemperatureRule final : public IRule {
    private:
        const ParameterRegistry& _registry;

        bool _isActive;
        float _currentTemperature;

    public:
        explicit MinTemperatureRule(const ParameterRegistry& registry) noexcept;

        MinTemperatureRule(const MinTemperatureRule&) = delete;
        MinTemperatureRule(MinTemperatureRule&&) = delete;
        MinTemperatureRule& operator=(const MinTemperatureRule&) = delete;
        MinTemperatureRule& operator=(MinTemperatureRule&&) = delete;

        const char* getName() const override { return "MinTemperature"; }
        uint16_t getId() const override { return 1; }

        void processCommand(const Command& cmd, ICommandDispatcher& dispatcher) override;
        void onStop(ICommandDispatcher& dispatcher) override;
};