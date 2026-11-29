#pragma once

#include <IRule.h>

class ParameterRegistry;

class HighProductionYieldRule final : public IRule {
    private:
        const ParameterRegistry& _registry;

        float _lastTemp = 0.0f;
        int32_t _currentBalance = 0;
        bool _isRequested = false;
        uint32_t _activationTimestamp = 0;
        uint32_t _productionStartTime = 0;

        uint32_t _lastBalanceUpdate = 0;
        bool _isCommunicationOk = false;

        void checkActivationConditions(ICommandDispatcher& dispatcher);

        void activate(ICommandDispatcher& dispatcher);
        void deactivate(ICommandDispatcher& dispatcher, bool dueToTemp, bool dueToImport);

    public:
        explicit HighProductionYieldRule(const ParameterRegistry& registry) noexcept;

        HighProductionYieldRule(const HighProductionYieldRule&) = delete;
        HighProductionYieldRule(HighProductionYieldRule&&) = delete;
        HighProductionYieldRule& operator=(const HighProductionYieldRule&) = delete;
        HighProductionYieldRule& operator=(HighProductionYieldRule&&) = delete;

        const char* getName() const override { return "HighProductionYield"; }
        uint16_t getId() const override { return 2; }

        void onInit (ICommandDispatcher& dispatcher) override;
        void onStop(ICommandDispatcher& dispatcher) override;
        void processCommand(const Command& cmd, ICommandDispatcher& dispatcher) override;
        void onTimer(ICommandDispatcher& dispatcher) override;
};